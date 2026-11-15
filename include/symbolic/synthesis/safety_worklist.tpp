#pragma once

#include <algorithm>
#include <functional>
#include <memory_resource>
#include <new>
#include <span>
#include <string>
#include <utility>
#include <vector>

#include <symbolic/synthesis/explicit_predecessor.hpp>
#include <symbolic/synthesis/safety_controller.hpp>
#include <symbolic/transitions/reverse_transition_index.hpp>

namespace symbolic {

template<SuccessorProvider Transitions, PolicyBuilder Builder>
    requires std::same_as<typename Builder::Set, PackedStateSet>
          && std::move_constructible<Builder>
Result<typename Builder::Policy> synthesize_safety_controller_worklist(
    const Transitions& transitions,
    const PackedStateSet& safe,
    Builder builder,
    std::size_t max_worklist_bytes)
{
    using Return = Result<typename Builder::Policy>;
    using Id = detail::ReverseTransitionIndex::Id;

    auto predecessor_result = ExplicitPredecessor<Transitions>::create(
        std::cref(transitions), std::cref(safe));
    if (!predecessor_result) {
        return Return::failure(std::move(predecessor_result).error());
    }
    const auto& predecessor = predecessor_result.value();
    if (max_worklist_bytes == 0) {
        return synthesize_safety_controller(predecessor, safe, std::move(builder));
    }
    auto validated = detail::validate_safety_synthesis(predecessor, safe, builder);
    if (!validated) {
        return Return::failure(std::move(validated).error());
    }

    auto empty = safe.is_empty();
    if (!empty) {
        return Return::failure(std::move(empty).error());
    }
    if (empty.value()) {
        return std::move(builder).finish(safe);
    }

    try {
        detail::WorklistMemory memory(max_worklist_bytes);
        auto index_result = detail::make_reverse_transition_index(
            transitions, safe, {}, memory);
        if (!index_result) {
            return Return::failure(std::move(index_result).error());
        }
        auto& index = index_result.value();
        const auto state_count = index.offsets.size() - 1;
        const auto command_count = static_cast<std::size_t>(transitions.command_count());

        std::pmr::vector<Id> viable_commands(state_count, 0, &memory);
        {
            std::pmr::vector<Id> removed(&memory);
            const auto safe_words = safe.words();
            for (std::size_t state = 1; state <= state_count; ++state) {
                if (!detail::contains_packed_state(safe_words, state)) {
                    continue;
                }

                const auto row = std::span<const Id>{index.remaining}.subspan(
                    (state - 1) * command_count, command_count);
                const auto count = static_cast<Id>(std::ranges::count_if(
                    row, [](Id successors) { return successors != 0; }));
                viable_commands[state - 1] = count;
                if (count == 0) {
                    removed.push_back(static_cast<Id>(state));
                }
            }

            for (std::size_t current = 0; current < removed.size(); ++current) {
                for (const auto pair : index.incoming(removed[current])) {
                    auto& live = index.remaining[pair];
                    if (live == 0) {
                        continue;
                    }
                    live = 0;
                    const auto source = pair / command_count;
                    if (--viable_commands[source] == 0) {
                        removed.push_back(static_cast<Id>(source + 1));
                    }
                }
            }
        }

        // All remaining live commands have successors in the stable domain.
        auto domain_result = safe.make_empty();
        if (!domain_result) {
            return Return::failure(std::move(domain_result).error());
        }
        auto domain = std::move(domain_result).value();
        for (std::size_t source = 0; source < state_count; ++source) {
            if (viable_commands[source] == 0) {
                continue;
            }

            const auto row = std::span<const Id>{index.remaining}.subspan(
                source * command_count, command_count);
            const auto chosen = std::ranges::find_if(
                row, [](Id successors) { return successors != 0; });
            if (chosen == row.end()) {
                return Return::failure(Error{
                    ErrorCode::internal_invariant_violation,
                    "synthesize_safety_controller_worklist",
                    "A surviving state has no live command."
                });
            }
            const StateId state{source + 1};
            const CommandId command{static_cast<std::uint64_t>(chosen - row.begin()) + 1};
            auto included = domain.set(state);
            if (!included) {
                return Return::failure(std::move(included).error());
            }
            auto recorded = builder.record_command(state, command);
            if (!recorded) {
                auto error = std::move(recorded).error();
                error.message += " [synthesize_safety_controller_worklist: state "
                    + std::to_string(state.value) + ", command "
                    + std::to_string(command.value) + "]";
                return Return::failure(std::move(error));
            }
        }
        return std::move(builder).finish(domain);
    } catch (const detail::WorklistDoesNotFit&) {
        return synthesize_safety_controller(predecessor, safe, std::move(builder));
    } catch (const std::bad_alloc&) {
        return Return::failure(Error{
            ErrorCode::resource_exhausted,
            "synthesize_safety_controller_worklist",
            "Cannot allocate storage for indexed safety synthesis."
        });
    }
}

} // namespace symbolic
