#pragma once

#include <string>

namespace symbolic {

enum class ErrorCode {
    invalid_argument,
    dimension_mismatch,
    invalid_bounds,
    invalid_identifier,
    arithmetic_overflow,
    unsupported_configuration,
    numerical_failure,
    resource_exhausted,
    incompatible_configuration,
    backend_failure,
    io_failure,
    internal_invariant_violation
};

struct Error {
    ErrorCode code;
    std::string operation;
    std::string message;
};

}