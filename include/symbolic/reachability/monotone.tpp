/**
 * @file monotone.tpp
 * @brief Definitions of the MonotoneEnclosure operations.
 *
 * Included at the end of monotone.hpp. Do not compile this file
 * as a separate translation unit.
 */

#pragma once

#include <symbolic/reachability/monotone.hpp>

#include <cstddef>
#include <new>
#include <stdexcept>
#include <utility>
#include <vector>

#include <symbolic/core/certified_numerics.hpp>
#include <symbolic/reachability/enclosure_checks.hpp>

namespace symbolic {

template<CertifiedDynamicsEvaluator Evaluator>
    requires std::move_constructible<typename Evaluator::Workspace>
Result<typename MonotoneEnclosure<Evaluator>::Workspace>
MonotoneEnclosure<Evaluator>::make_workspace() const
{
    using Output = Result<Workspace>;

    try {
        auto evaluator_workspace = evaluator_->make_workspace();

        if (!evaluator_workspace) {
            return Output::failure(
                std::move(evaluator_workspace).error());
        }

        return Output::success(Workspace{
            evaluator_,
            std::move(evaluator_workspace).value(),
            std::vector<Real>(state_dimension())
        });
    } catch (const std::bad_alloc&) {
        return Output::failure({
            ErrorCode::resource_exhausted,
            "MonotoneEnclosure::make_workspace",
            "Unable to allocate corner-evaluation storage."
        });
    } catch (const std::length_error&) {
        return Output::failure({
            ErrorCode::resource_exhausted,
            "MonotoneEnclosure::make_workspace",
            "Corner-evaluation storage exceeds container capacity."
        });
    }
}

template<CertifiedDynamicsEvaluator Evaluator>
    requires std::move_constructible<typename Evaluator::Workspace>
Result<void> MonotoneEnclosure<Evaluator>::enclose(
    BoxView state_box,
    ConstVectorView command,
    BoxView disturbance_box,
    MutableBoxView output,
    Workspace& workspace) const
{
    const std::size_t state_size = state_dimension();

    Result<void> request = detail::validate_enclosure_request(
        "MonotoneEnclosure::enclose",
        {state_size, command_dimension(), disturbance_dimension()},
        state_box,
        command,
        disturbance_box,
        output);

    if (!request) {
        return request;
    }

    // A moved-from workspace keeps its evaluator pointer but loses its
    // buffers, so the pointer comparison alone would not detect it.
    if (workspace.evaluator_ != evaluator_ ||
        workspace.scratch_.size() != state_size) {
        return Result<void>::failure({
            ErrorCode::incompatible_configuration,
            "MonotoneEnclosure::enclose",
            "The workspace is moved-from or belongs to another evaluator."
        });
    }

    const auto malformed_corner = [] {
        return Result<void>::failure({
            ErrorCode::numerical_failure,
            "MonotoneEnclosure::enclose",
            "An evaluator corner result is not a finite, ordered enclosure."
        });
    };

    const MutableBoxView lowest_corner{output.lower, workspace.scratch_};
    Result<void> lowest = evaluator_->evaluate_enclosed(
        state_box.lower,
        command,
        disturbance_box.lower,
        lowest_corner,
        workspace.evaluator_workspace_);

    if (!lowest) {
        return lowest;
    }
    if (!detail::valid_enclosed_box(lowest_corner.as_const())) {
        return malformed_corner();
    }

    const MutableBoxView highest_corner{workspace.scratch_, output.upper};
    Result<void> highest = evaluator_->evaluate_enclosed(
        state_box.upper,
        command,
        disturbance_box.upper,
        highest_corner,
        workspace.evaluator_workspace_);

    if (!highest) {
        return highest;
    }
    if (!detail::valid_enclosed_box(highest_corner.as_const())) {
        return malformed_corner();
    }

    // Reversed bounds here mean the dynamics are not monotone as declared
    // or the evaluator is faulty. Ordered bounds do not prove monotonicity.
    if (!bounds_ordered(output.lower, output.upper)) {
        return malformed_corner();
    }

    return Result<void>::success();
}

} // namespace symbolic
