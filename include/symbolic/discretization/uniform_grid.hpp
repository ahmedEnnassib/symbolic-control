#pragma once

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include <symbolic/core/ids.hpp>
#include <symbolic/core/result.hpp>
#include <symbolic/core/views.hpp>
#include <symbolic/discretization/box.hpp>

namespace symbolic {

using CellIndex = std::uint32_t;

struct GridAxis {
    Real lower;
    Real upper;
    std::uint32_t subdivisions;
    bool periodic = false;
};

class UniformGrid {
public:
    // Copies and validates the axis configuration.
    //
    // Requires:
    // - At least one axis.
    // - Finite bounds with lower < upper.
    // - Positive subdivision counts.
    // - Representable strides and total cell count.
    //
    // No per-cell storage is allocated.
    [[nodiscard]]
    static Result<UniformGrid> create(
        std::span<const GridAxis> axes);

    UniformGrid(const UniformGrid&) = default;
    UniformGrid(UniformGrid&&) noexcept = default;

    UniformGrid& operator=(const UniformGrid&) = delete;
    UniformGrid& operator=(UniformGrid&&) = delete;

    [[nodiscard]]
    std::size_t dimension() const noexcept {
        return axes_.size();
    }

    [[nodiscard]]
    std::uint64_t cell_count() const noexcept {
        return cell_count_;
    }

    [[nodiscard]]
    std::span<const GridAxis> axes() const noexcept {
        return {axes_.data(), axes_.size()};
    }

    [[nodiscard]]
    Result<StateId> encode(
        std::span<const CellIndex> coordinates) const;

    [[nodiscard]]
    Result<void> decode(
        StateId state,
        std::span<CellIndex> coordinates) const;

    // Writes conservative bounds enclosing the exact closed cell.
    //
    // Requires:
    // - A valid ordinary state identifier.
    // - Both output vectors have dimension() elements.
    // - Lower and upper output buffers do not overlap.
    //
    // Periodic bounds are expressed before wrapping.
    // Boundary ownership is handled separately by the quantizer.
    //
    // Output is certified only on success; on failure its contents
    // are unspecified. This operation does not allocate on success.
    [[nodiscard]]
    Result<void> cell_bounds(
        StateId state,
        MutableBoxView output) const;

private:
    UniformGrid(
        std::vector<GridAxis> axes,
        std::vector<std::uint64_t> strides,
        std::uint64_t cell_count) noexcept;

    std::vector<GridAxis> axes_;
    std::vector<std::uint64_t> strides_;
    std::uint64_t cell_count_;
};

}