/**
 * @file reverse_transition_index.hpp
 * @brief Shared reverse transition storage for indexed synthesis.
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory_resource>
#include <new>
#include <span>
#include <vector>

#include <symbolic/core/result.hpp>
#include <symbolic/sets/packed_state_set.hpp>
#include <symbolic/transitions/successor_provider.hpp>

namespace symbolic::detail {

struct WorklistDoesNotFit : std::bad_alloc {};

// Counts live allocation requests, including both buffers during growth.
class WorklistMemory final : public std::pmr::memory_resource {
public:
    explicit WorklistMemory(std::size_t bytes) noexcept : available_(bytes) {}

private:
    void* do_allocate(std::size_t bytes, std::size_t alignment) override {
        if (bytes > available_) {
            throw WorklistDoesNotFit{};
        }
        void* pointer = std::pmr::new_delete_resource()->allocate(bytes, alignment);
        available_ -= bytes;
        return pointer;
    }

    void do_deallocate(
        void* pointer, std::size_t bytes, std::size_t alignment) override
    {
        std::pmr::new_delete_resource()->deallocate(pointer, bytes, alignment);
        available_ += bytes;
    }

    bool do_is_equal(const std::pmr::memory_resource& other) const noexcept override {
        return this == &other;
    }

    std::size_t available_;
};

struct ReverseTransitionIndex {
    using Id = std::uint32_t;

    explicit ReverseTransitionIndex(WorklistMemory& memory)
        : offsets(&memory), pairs(&memory), remaining(&memory) {}

    [[nodiscard]]
    std::span<const Id> incoming(std::size_t state) const noexcept {
        const auto begin = offsets[state - 1];
        return std::span<const Id>{pairs}.subspan(begin, offsets[state] - begin);
    }

    std::pmr::vector<std::size_t> offsets;
    std::pmr::vector<Id> pairs;
    // Pair ID is (state - 1) * command_count + (command - 1).
    // Zero also denotes an empty or rejected pair, which has no indexed edges.
    std::pmr::vector<Id> remaining;
};

// The caller has checked the universe and the identifier range.
inline bool contains_packed_state(
    std::span<const PackedStateSet::Word> words, std::size_t state) noexcept
{
    constexpr auto bits = std::numeric_limits<PackedStateSet::Word>::digits;
    return (words[state / bits] & (PackedStateSet::Word{1} << (state % bits))) != 0;
}

// Preconditions: matching universes, positive command count, and no state zero
// in admissible. An empty terminal view includes every admissible source.
// Throws WorklistDoesNotFit for the configured budget or index-width limit.
template<SuccessorProvider Transitions>
[[nodiscard]]
Result<ReverseTransitionIndex> make_reverse_transition_index(
    const Transitions& transitions,
    const PackedStateSet& admissible,
    std::span<const PackedStateSet::Word> terminal,
    WorklistMemory& memory);

} // namespace symbolic::detail

#include <symbolic/transitions/reverse_transition_index.tpp>
