#include <symbolic/reachability/sparse_derivative_bounds.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <new>
#include <stdexcept>

#include <symbolic/core/certified_numerics.hpp>

namespace symbolic {

SparseDerivativeBounds::SparseDerivativeBounds(
    std::size_t command_dimension,
    std::size_t disturbance_dimension,
    std::span<const std::size_t> row_offsets,
    std::span<const std::size_t> columns,
    ConstVectorView magnitudes)
    : command_dimension_(command_dimension),
      disturbance_dimension_(disturbance_dimension),
      row_offsets_(row_offsets.begin(), row_offsets.end()),
      columns_(columns.begin(), columns.end()),
      magnitudes_(magnitudes.begin(), magnitudes.end()) {}

Result<SparseDerivativeBounds> SparseDerivativeBounds::create(
    std::size_t state_dimension,
    std::size_t command_dimension,
    std::size_t disturbance_dimension,
    std::span<const std::size_t> row_offsets,
    std::span<const std::size_t> columns,
    ConstVectorView magnitudes)
{
    using Output = Result<SparseDerivativeBounds>;
    constexpr auto operation = "SparseDerivativeBounds::create";
    constexpr auto maximum = std::numeric_limits<std::size_t>::max();

    if (state_dimension == 0) {
        return Output::failure({
            ErrorCode::invalid_argument, operation,
            "The state dimension must be positive."
        });
    }
    if (state_dimension == maximum ||
        disturbance_dimension > maximum - state_dimension) {
        return Output::failure({
            ErrorCode::arithmetic_overflow, operation,
            "The row offset count or column dimension exceeds size_t."
        });
    }
    if (row_offsets.size() != state_dimension + 1 ||
        columns.size() != magnitudes.size()) {
        return Output::failure({
            ErrorCode::dimension_mismatch, operation,
            "Provide one offset per row plus a final offset and one value per column entry."
        });
    }
    if (row_offsets.front() != 0 || row_offsets.back() != columns.size() ||
        !std::ranges::is_sorted(row_offsets)) {
        return Output::failure({
            ErrorCode::invalid_argument, operation,
            "Row offsets must be nondecreasing, from zero to the entry count."
        });
    }
    if (!has_gradual_underflow()) {
        return Output::failure({
            ErrorCode::numerical_failure, operation,
            "Certified arithmetic requires gradual underflow."
        });
    }

    const auto column_count = state_dimension + disturbance_dimension;
    for (std::size_t row = 0; row < state_dimension; ++row) {
        const auto begin = row_offsets[row];
        for (std::size_t i = begin; i < row_offsets[row + 1]; ++i) {
            if (columns[i] >= column_count ||
                (i != begin && columns[i - 1] >= columns[i])) {
                return Output::failure({
                    ErrorCode::invalid_argument, operation,
                    "Column indices in each row must be in range and strictly increasing."
                });
            }
            if (!std::isfinite(magnitudes[i]) || magnitudes[i] <= 0) {
                return Output::failure({
                    ErrorCode::invalid_bounds, operation,
                    "Stored bounds must be finite and positive. Omit zero entries."
                });
            }
        }
    }

    try {
        return Output::success(SparseDerivativeBounds{
            command_dimension, disturbance_dimension, row_offsets, columns, magnitudes
        });
    } catch (const std::bad_alloc&) {
        return Output::failure({
            ErrorCode::resource_exhausted, operation,
            "Unable to allocate sparse derivative bounds."
        });
    } catch (const std::length_error&) {
        return Output::failure({
            ErrorCode::resource_exhausted, operation,
            "Sparse derivative bounds exceed container capacity."
        });
    }
}

} // namespace symbolic
