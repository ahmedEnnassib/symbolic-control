#pragma once

#include <cstdint>

namespace symbolic {

struct StateId {
    std::uint64_t value;
    bool operator==(const StateId&) const = default;
};

struct CommandId {
    std::uint64_t value;
    bool operator==(const CommandId&) const = default;
};

struct AutomatonStateId {
    std::uint32_t value;
    bool operator==(const AutomatonStateId&) const = default;
};

inline constexpr StateId outside_state{0};

}