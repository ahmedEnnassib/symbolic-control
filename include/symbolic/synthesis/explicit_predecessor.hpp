/**
 * @file explicit_predecessor.hpp
 * @brief Controllable predecessor using explicit state-command queries.
 */

#pragma once

#include <concepts>
#include <cstdint>
#include <functional>
#include <vector>

#include <symbolic/core/result.hpp>
#include <symbolic/discretization/uniform_grid.hpp>
#include <symbolic/reachability/enclosure.hpp>
#include <symbolic/sets/packed_state_set.hpp>
#include <symbolic/synthesis/command_witness.hpp>
#include <symbolic/synthesis/predecessor.hpp>
#include <symbolic/transitions/on_demand.hpp>

namespace symbolic {

/**
 * @brief Computes predecessors using on-demand symbolic transitions.
 *
 * For target A and candidates C, computes exactly:
 *
 *     output = C intersection Pre(A).
 *
 * A candidate state is included when at least one command has a
 * nonempty successor set entirely contained in A.
 *
 * Uses PackedStateSet for state sets and OnDemandTransitions for
 * transition queries.
 *
 * @note Borrows transitions and a universe reference set.
 *       Both must outlive this provider and must not be moved
 *       while borrowed.
 * @note Reference-set membership is ignored; only its universe
 *       identity and state count are used.
 * @note This provider does not cache transitions or produce a policy.
 */
template<BoxEnclosureProvider EnclosureProvider>
    requires std::move_constructible<
        typename EnclosureProvider::Workspace>
class ExplicitPredecessor {
public:
    using Set = PackedStateSet;
    using Transitions = OnDemandTransitions<EnclosureProvider>;

    /**
     * @brief Reusable transition and successor-traversal storage.
     *
     * Compatible with providers borrowing the same transition
     * provider instance.
     *
     * No target-dependent answers are retained between calls.
     *
     * @note Each concurrent computation needs separate workspace.
     */
    class Workspace {
    public:
        Workspace(const Workspace&) = delete;
        Workspace& operator=(const Workspace&) = delete;

        Workspace(Workspace&&) = default;
        Workspace& operator=(Workspace&&) = delete;

    private:
        friend class ExplicitPredecessor;

        /**
         * @brief Initializes transition identity and nested workspace.
         *
         * make_workspace() allocates the traversal buffers.
         */
        Workspace(
            const Transitions* transitions,
            typename Transitions::Workspace transition_workspace);

        const Transitions* transitions_;
        typename Transitions::Workspace transition_workspace_;

        // Current zero-based coordinate on each grid axis.
        std::vector<CellIndex> coordinates_;

        // Active interval (zero or one) on each grid axis.
        std::vector<std::uint8_t> interval_indices_;
    };

    /**
     * @brief Binds transitions to a packed state-set universe.
     *
     * @param transitions Fixed on-demand transition provider.
     * @param universe_reference Set identifying the state universe.
     * @return Configured provider or an Error.
     *
     * Checks that the reference set's ordinary state count equals
     * transitions.cell_count().
     *
     * @pre The reference set's state interpretation matches the
     *      transition provider's grid encoding.
     * @pre Dependencies have not been moved from.
     *
     * @note Matching counts cannot verify semantic compatibility;
     *       associating the correct universe is the caller's obligation.
     * @note Does not copy the reference set's membership storage.
     * @note Reports ErrorCode::dimension_mismatch for differing counts.
     */
    [[nodiscard]]
    static Result<ExplicitPredecessor> create(
        std::reference_wrapper<const Transitions> transitions,
        std::reference_wrapper<const Set> universe_reference);

    ExplicitPredecessor(const ExplicitPredecessor&) = default;
    ExplicitPredecessor(ExplicitPredecessor&&) noexcept = default;

    ExplicitPredecessor& operator=(
        const ExplicitPredecessor&) = delete;

    ExplicitPredecessor& operator=(
        ExplicitPredecessor&&) = delete;

    /** @brief Returns the maximum ordinary state identifier. */
    [[nodiscard]]
    std::uint64_t ordinary_state_count() const noexcept {
        return transitions_->cell_count();
    }

    /** @brief Returns the number of admissible commands. */
    [[nodiscard]]
    std::uint64_t command_count() const noexcept {
        return transitions_->command_count();
    }

    /** @brief Tests compatibility with the bound state-set universe. */
    [[nodiscard]]
    bool compatible_with(const Set& set) const noexcept {
        return universe_reference_->compatible_with(set);
    }

    /**
     * @brief Creates an empty set in the bound universe.
     *
     * @note Allocates membership storage.
     */
    [[nodiscard]]
    Result<Set> make_empty_set() const {
        return universe_reference_->make_empty();
    }

    /**
     * @brief Allocates storage for repeated predecessor computations.
     *
     * Creates the transition workspace and grid-dimension-sized
     * traversal buffers.
     *
     * Dependency errors are propagated. Allocation failures are
     * reported as ErrorCode::resource_exhausted where possible.
     *
     * @note Error construction may itself allocate and throw.
     */
    [[nodiscard]]
    Result<Workspace> make_workspace() const;

    /**
     * @brief Finds a command whose nonempty successor set lies in target.
     *
     * Returns the smallest satisfying CommandId, or an empty witness
     * only after establishing that no command satisfies the condition.
     * Unknown transitions and computation failures return Error.
     *
     * Validates the state identifier, target compatibility, and workspace.
     * State zero is valid and follows absorbing outside-state semantics.
     * Inputs are unchanged; workspace contents are unspecified on failure.
     * Successful queries do not allocate. No views are retained.
     *
     * @note Does not interpret target membership as task completion.
     * @note Uses the same fixed relation as compute().
     */
    [[nodiscard]]
    Result<CommandWitness> find(
        StateId state,
        const Set& target,
        Workspace& workspace) const;

    /**
     * @brief Computes candidates intersection Pre(target).
     *
     * @param target Set that every successor must belong to.
     * @param candidates States to examine for winning commands.
     * @param output Destination for the complete result.
     * @param workspace Compatible reusable storage.
     * @return Success or an Error.
     *
     * Algorithm:
     * - Visit only states represented by set bits in candidates.
     * - For each candidate, examine commands until a winning one
     *   is found or every command has been rejected.
     * - A command wins only if its successor set is nonempty and
     *   every successor belongs to target.
     * - Include a candidate exactly when a winning command exists.
     *
     * Successor inspection:
     * - Check outside_state membership when it is a successor.
     * - Traverse compact ordinary successor ranges without
     *   materializing a list of StateIds.
     * - Stop inspecting a command upon finding a successor
     *   outside target.
     * - Consume borrowed successor views before reusing the
     *   transition workspace.
     *
     * Output and validation:
     * - All sets must be compatible with this provider.
     * - output must be distinct from target and candidates.
     * - target and candidates may be the same object.
     * - Validate compatibility, aliasing, and workspace before
     *   clearing or modifying output.
     * - On success, output contains the exact complete result.
     * - No allocation occurs on success.
     *
     * Failure:
     * - Validation failure leaves output unchanged.
     * - Failure after computation begins may leave partial output.
     * - Partial output must not be consumed as a completed result.
     * - Unknown transitions or computation errors must never be
     *   silently treated as losing commands.
     *
     * Reported errors include:
     * - ErrorCode::incompatible_configuration for incompatible
     *   sets or workspace.
     * - ErrorCode::invalid_argument for prohibited output aliasing.
     * - ErrorCode::internal_invariant_violation for malformed
     *   transition results.
     *
     * Errors from transition queries and set operations are propagated.
     *
     * @note Candidate membership restricts source states only;
     *       every successor is checked against target.
     * @note State zero follows the absorbing transition semantics.
     * @note Inputs are not modified or retained by this operation.
     * @note Concurrent calls require independent output/workspace
     *       storage, stable input sets, and thread-safe dependencies.
     * @note Error construction may allocate and throw.
     */
    [[nodiscard]]
    Result<void> compute(
        const Set& target,
        const Set& candidates,
        Set& output,
        Workspace& workspace) const;

private:
    ExplicitPredecessor(
        const Transitions& transitions,
        const Set& universe_reference) noexcept
        : transitions_(&transitions),
          universe_reference_(&universe_reference) {}

    const Transitions* transitions_;
    const Set* universe_reference_;
};

} // namespace symbolic