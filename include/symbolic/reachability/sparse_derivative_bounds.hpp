/**
 * @file sparse_derivative_bounds.hpp
 * @brief Immutable uniform Jacobian bounds in compressed sparse row form.
 */

#pragma once

#include <cstddef>
#include <span>
#include <vector>

#include <symbolic/core/result.hpp>
#include <symbolic/core/views.hpp>

namespace symbolic {

/**
 * @brief Stores fixed absolute derivative bounds for an enclosure.
 *
 * Row i bounds the derivatives of output i. Column j < state_dimension()
 * bounds |df_i/dx_j|. The remaining columns bound |df_i/dw_k| in disturbance
 * coordinate order. Omitted entries certify zero derivatives.
 *
 * @pre The user supplies bounds valid over every state and disturbance
 *      box and every command for which this provider will be used.
 * @note Storage is proportional to the number of rows and nonzero entries.
 */
class SparseDerivativeBounds {
public:
    struct Row {
        std::span<const std::size_t> columns;
        ConstVectorView magnitudes;
    };

    /**
     * @brief Copies and validates compressed sparse row data.
     *
     * Provide state_dimension + 1 nondecreasing offsets, beginning at
     * zero and ending at the entry count. Columns in each row must be
     * strictly increasing and every stored magnitude finite and positive.
     */
    [[nodiscard]]
    static Result<SparseDerivativeBounds> create(
        std::size_t state_dimension,
        std::size_t command_dimension,
        std::size_t disturbance_dimension,
        std::span<const std::size_t> row_offsets,
        std::span<const std::size_t> columns,
        ConstVectorView magnitudes);

    SparseDerivativeBounds(const SparseDerivativeBounds&) = default;
    SparseDerivativeBounds(SparseDerivativeBounds&&) noexcept = default;
    SparseDerivativeBounds& operator=(const SparseDerivativeBounds&) = delete;
    SparseDerivativeBounds& operator=(SparseDerivativeBounds&&) = delete;

    [[nodiscard]]
    std::size_t state_dimension() const noexcept {
        return row_offsets_.empty() ? 0 : row_offsets_.size() - 1;
    }
    [[nodiscard]]
    std::size_t command_dimension() const noexcept { return command_dimension_; }
    [[nodiscard]]
    std::size_t disturbance_dimension() const noexcept { return disturbance_dimension_; }

    /**
     * @brief Returns the sorted nonzero entries of one output row.
     *
     * @pre index is less than state_dimension() and the object is not moved-from.
     * @note Views borrow the provider's storage.
     */
    [[nodiscard]]
    Row row(std::size_t index) const noexcept {
        const std::size_t offset = row_offsets_[index];
        const std::size_t size = row_offsets_[index + 1] - offset;
        return {
            std::span{columns_}.subspan(offset, size),
            ConstVectorView{magnitudes_}.subspan(offset, size)
        };
    }

    /** @brief Fixed bounds need no scratch storage for a query. */
    struct Workspace {};
    [[nodiscard]]
    Result<Workspace> make_workspace() const {
        return Result<Workspace>::success({});
    }

private:
    SparseDerivativeBounds(
        std::size_t command_dimension,
        std::size_t disturbance_dimension,
        std::span<const std::size_t> row_offsets,
        std::span<const std::size_t> columns,
        ConstVectorView magnitudes);

    std::size_t command_dimension_;
    std::size_t disturbance_dimension_;
    std::vector<std::size_t> row_offsets_;
    std::vector<std::size_t> columns_;
    std::vector<Real> magnitudes_;
};

} // namespace symbolic
