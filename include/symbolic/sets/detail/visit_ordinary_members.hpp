#pragma once

#include <bit>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <string>
#include <utility>

#include <symbolic/core/ids.hpp>
#include <symbolic/core/result.hpp>
#include <symbolic/sets/packed_state_set.hpp>
#include <symbolic/sets/state_set.hpp>

namespace symbolic::detail {

// The visitor returns Result<void> and leaves the input set unchanged.
template<StateSet Set, class Visit>
[[nodiscard]]
Result<void> visit_ordinary_members(const Set& set, Visit&& visit)
{
    if constexpr (std::same_as<Set, PackedStateSet>) {
        const auto words = set.words();
        for (std::size_t index = 0; index < words.size(); ++index) {
            auto remaining = words[index];
            if (index == 0) {
                remaining &= ~PackedStateSet::Word{1};
            }

            const auto base = static_cast<std::uint64_t>(index) * 64u;
            while (remaining != 0) {
                const auto bit = static_cast<std::uint64_t>(
                    std::countr_zero(remaining));
                auto visited = visit(StateId{base + bit});
                if (!visited) {
                    return visited;
                }
                remaining &= remaining - PackedStateSet::Word{1};
            }
        }
    } else {
        const auto count = set.ordinary_state_count();
        std::uint64_t id = 0;
        while (id < count) {
            const StateId state{++id};
            auto present = set.contains(state);
            if (!present) {
                present.error().message +=
                    " [checking membership at state " + std::to_string(id) + "]";
                return Result<void>::failure(std::move(present).error());
            }
            if (present.value()) {
                auto visited = visit(state);
                if (!visited) {
                    return visited;
                }
            }
        }
    }
    return Result<void>::success();
}

} // namespace symbolic::detail
