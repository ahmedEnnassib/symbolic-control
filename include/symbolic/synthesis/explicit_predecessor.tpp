#pragma once

#include <bit>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <type_traits>
#include <utility>

#include <symbolic/synthesis/explicit_predecessor.hpp>
#include <symbolic/core/error.hpp>
#include <symbolic/core/ids.hpp>
#include <symbolic/core/result.hpp>

namespace symbolic {

namespace detail {

struct PackedStateSetWordWriter {
    // The caller validates the index and constructs bits from valid states.
    static void write(
        PackedStateSet& set,
        std::size_t index,
        PackedStateSet::Word bits) noexcept
    {
        set.words_[index] = bits;
    }
};

} // namespace detail

template<SuccessorProvider Transitions>
ExplicitPredecessor<Transitions>::Workspace::Workspace(
    const Transitions* transitions,
    typename Transitions::Workspace transition_workspace)
    : transitions_(transitions),
      transition_workspace_(std::move(transition_workspace))
{
}

template<SuccessorProvider Transitions>
Result<ExplicitPredecessor<Transitions>>
ExplicitPredecessor<Transitions>::create(
    std::reference_wrapper<const Transitions> transitions,
    std::reference_wrapper<const Set> universe_reference)
{
    const auto& provider = transitions.get();
    const auto& universe = universe_reference.get();

    if (provider.ordinary_state_count()
        != universe.ordinary_state_count()) {
        return Result<ExplicitPredecessor>::failure(Error{
            ErrorCode::dimension_mismatch,
            "ExplicitPredecessor::create",
            "The transition provider and universe have different state counts."
        });
    }

    if (provider.command_count() == 0) {
        return Result<ExplicitPredecessor>::failure(Error{
            ErrorCode::invalid_argument,
            "ExplicitPredecessor::create",
            "The transition provider must have at least one command."
        });
    }

    return Result<ExplicitPredecessor>::success(
        ExplicitPredecessor(provider, universe));
}

template<SuccessorProvider Transitions>
Result<typename ExplicitPredecessor<Transitions>::Workspace>
ExplicitPredecessor<Transitions>::make_workspace() const
{
    auto result = transitions_->make_workspace();

    if (!result) {
        auto error = std::move(result).error();
        error.message += " [ExplicitPredecessor::make_workspace]";

        return Result<Workspace>::failure(std::move(error));
    }

    return Result<Workspace>::success(
        Workspace(transitions_, std::move(result).value()));
}

template<SuccessorProvider Transitions>
Result<CommandWitness> ExplicitPredecessor<Transitions>::find(
    StateId state,
    const Set& target,
    Workspace& workspace) const
{
    const auto state_count = ordinary_state_count();
    if (state.value > state_count) {
        return Result<CommandWitness>::failure(Error{
            ErrorCode::invalid_identifier,
            "ExplicitPredecessor::find",
            "State identifier exceeds ordinary_state_count()."
        });
    }

    if (!compatible_with(target)) {
        return Result<CommandWitness>::failure(Error{
            ErrorCode::incompatible_configuration,
            "ExplicitPredecessor::find",
            "The target set is incompatible with the predecessor universe."
        });
    }

    if (workspace.transitions_ != transitions_) {
        return Result<CommandWitness>::failure(Error{
            ErrorCode::incompatible_configuration,
            "ExplicitPredecessor::find",
            "The workspace belongs to a different transition-provider instance."
        });
    }

    return find_validated(
        state, target.words(), state_count, command_count(), workspace);
}

template<SuccessorProvider Transitions>
Result<CommandWitness> ExplicitPredecessor<Transitions>::find_validated(
    StateId state,
    std::span<const Set::Word> target_words,
    std::uint64_t state_count,
    std::uint64_t count,
    Workspace& workspace) const
{
    const auto failure = [state](Error error, CommandId command) {
        error.message += " [ExplicitPredecessor::find: state "
            + std::to_string(state.value)
            + ", command "
            + std::to_string(command.value)
            + "]";

        return Result<CommandWitness>::failure(std::move(error));
    };

    // create() establishes a positive count.
    // Break before incrementing the final command to avoid overflow.
    for (std::uint64_t id = 1; ; ++id) {
        const CommandId command{id};

        auto started = transitions_->start(
            state,
            command,
            workspace.transition_workspace_);

        if (!started) {
            return failure(std::move(started).error(), command);
        }

        bool saw_successor = false;
        bool all_in_target = true;

        while (true) {
            auto next = transitions_->next(
                workspace.transition_workspace_);

            if (!next) {
                return failure(std::move(next).error(), command);
            }

            if (!next.value().has_value()) {
                break;
            }

            const StateId successor = *next.value();

            if (successor.value > state_count) {
                return failure(Error{
                    ErrorCode::internal_invariant_violation,
                    "ExplicitPredecessor::find",
                    "The transition provider returned out-of-range successor "
                        + std::to_string(successor.value) + "."
                }, command);
            }

            saw_successor = true;

            const auto index = static_cast<std::size_t>(successor.value / 64u);
            const auto mask = Set::Word{1} << (successor.value % 64u);
            if ((target_words[index] & mask) == 0) {
                all_in_target = false;
                break;
            }
        }

        // Accept only after successful exhaustion of a nonempty traversal.
        if (saw_successor && all_in_target) {
            return Result<CommandWitness>::success(
                CommandWitness{command});
        }

        if (id == count) {
            break;
        }
    }

    // Successful negative result: no command satisfies the condition.
    return Result<CommandWitness>::success(CommandWitness{});
}

template<SuccessorProvider Transitions>
Result<void> ExplicitPredecessor<Transitions>::compute(
    const Set& target,
    const Set& candidates,
    Set& output,
    Workspace& workspace) const
{
    return compute_with_witnesses(
        target, candidates, output, workspace,
        detail::WitnessWithoutOutputAccess{
            [](StateId, CommandId) { return Result<void>::success(); }
        });
}

template<SuccessorProvider Transitions>
template<class OnWitness>
    requires requires(OnWitness& callback,
                      const StateId& state,
                      const CommandId& command) {
        { callback(state, command) } -> std::same_as<Result<void>>;
    }
Result<void> ExplicitPredecessor<Transitions>::compute_with_witnesses(
    const Set& target,
    const Set& candidates,
    Set& output,
    Workspace& workspace,
    OnWitness&& on_witness) const
{
    if (!compatible_with(target)
        || !compatible_with(candidates)
        || !compatible_with(output)) {
        return Result<void>::failure(Error{
            ErrorCode::incompatible_configuration,
            "ExplicitPredecessor::compute",
            "All sets must be compatible with the predecessor universe."
        });
    }

    if (std::addressof(output) == std::addressof(target)
        || std::addressof(output) == std::addressof(candidates)) {
        return Result<void>::failure(Error{
            ErrorCode::invalid_argument,
            "ExplicitPredecessor::compute",
            "Output must be distinct from target and candidates."
        });
    }

    if (workspace.transitions_ != transitions_) {
        return Result<void>::failure(Error{
            ErrorCode::incompatible_configuration,
            "ExplicitPredecessor::compute",
            "The workspace belongs to a different transition-provider instance."
        });
    }

    const auto failure = [](Error error, StateId state) {
        error.message += " [ExplicitPredecessor::compute: candidate "
            + std::to_string(state.value)
            + "]";

        return Result<void>::failure(std::move(error));
    };

    const auto state_count = ordinary_state_count();
    const auto count = command_count();
    const auto target_words = target.words();
    const auto candidate_words = candidates.words();

    constexpr bool batch_output =
        detail::witness_ignores_output<std::remove_cvref_t<OnWitness>>;
    if constexpr (!batch_output) {
        output.clear();
    }

    for (std::size_t word_index = 0;
         word_index < candidate_words.size();
         ++word_index) {
        auto remaining = candidate_words[word_index];
        Set::Word accepted = 0;

        while (remaining != 0) {
            const auto bit = static_cast<std::uint64_t>(
                std::countr_zero(remaining));

            const StateId state{
                static_cast<std::uint64_t>(word_index) * 64u + bit
            };

            auto witness = find_validated(
                state, target_words, state_count, count, workspace);

            if (!witness) {
                return failure(std::move(witness).error(), state);
            }

            if (const auto& command = witness.value(); command) {
                accepted |= Set::Word{1} << bit;
                if constexpr (!batch_output) {
                    detail::PackedStateSetWordWriter::write(output, word_index, accepted);
                }

                auto reported = on_witness(state, *command);
                if (!reported) {
                    return failure(std::move(reported).error(), state);
                }
            }

            // Remove the lowest remaining set bit.
            remaining &= remaining - Set::Word{1};
        }
        if constexpr (batch_output) {
            // Also overwrite zero candidate words to clear stale output bits.
            detail::PackedStateSetWordWriter::write(output, word_index, accepted);
        }
    }

    return Result<void>::success();
}

} // namespace symbolic