/**
 * @file product_provider.hpp
 * @brief On-demand traversal of physical/automaton product transitions.
 */

#pragma once

#include <concepts>
#include <cstdint>
#include <functional>
#include <optional>
#include <vector>

#include <symbolic/abstraction/box_successors.hpp>
#include <symbolic/core/ids.hpp>
#include <symbolic/core/result.hpp>
#include <symbolic/reachability/enclosure.hpp>
#include <symbolic/specifications/automaton.hpp>
#include <symbolic/specifications/labeling.hpp>
#include <symbolic/transitions/on_demand.hpp>
#include <symbolic/transitions/product_state.hpp>

namespace symbolic {

/**
 * @brief Enumerates product successors without materializing their list.
 *
 * An ordinary source represents (xi, psi), where psi already includes
 * the label of xi.
 *
 * For every ordinary physical successor eta:
 *
 *     next_memory = automaton.next(psi, label(eta))
 *     successor   = encoding.encode({eta, next_memory}).
 *
 * Physical outside_state maps directly to product outside_state.
 * No label lookup or automaton update is performed for that successor.
 *
 * Product outside_state is absorbing for every valid command.
 *
 * @note Borrowed dependencies must outlive this provider and its
 *       workspaces and remain unchanged while used.
 * @note This provider does not filter successors by winning-domain
 *       membership, physical admissibility, or DFA acceptance.
 * @note Accepting and rejecting automaton states retain their declared
 *       transition rows. Task termination belongs to synthesis/runtime.
 */
template<
    BoxEnclosureProvider EnclosureProvider,
    CellLabeler Labeler,
    DeterministicTaskAutomaton Automaton>
    requires std::move_constructible<
        typename EnclosureProvider::Workspace>
class ProductTransitionProvider {
public:
    using PhysicalTransitions = OnDemandTransitions<EnclosureProvider>;
    using PhysicalSet = typename Labeler::Set;

    /**
     * @brief Storage and cursor state for one successor traversal.
     *
     * A workspace supports one active query at a time.
     * Calling start() replaces any previous traversal.
     *
     * Compatible with the provider instance that created it.
     *
     * @note Do not move the provider while its workspace is in use.
     * @note Each concurrent traversal requires separate workspace.
     * @note Moved-from workspaces may only be destroyed.
     */
    class Workspace {
    public:
        Workspace(const Workspace&) = delete;
        Workspace& operator=(const Workspace&) = delete;

        Workspace(Workspace&&) = default;
        Workspace& operator=(Workspace&&) = delete;

    private:
        friend class ProductTransitionProvider;

        Workspace(
            const ProductTransitionProvider* owner,
            typename PhysicalTransitions::Workspace physical_workspace,
            typename Labeler::Workspace labeling_workspace);

        const ProductTransitionProvider* owner_;

        typename PhysicalTransitions::Workspace physical_workspace_;
        typename Labeler::Workspace labeling_workspace_;

        // Owned copy of the compact physical successor ranges.
        std::vector<AxisSuccessors> axes_;

        // Current physical successor coordinates and active intervals.
        std::vector<CellIndex> coordinates_;
        std::vector<std::uint8_t> interval_indices_;

        AutomatonStateId source_memory_{0};

        bool query_valid_ = false;
        bool outside_pending_ = false;
        bool ordinary_pending_ = false;
    };

    /**
     * @brief Validates dependencies and constructs the product provider.
     *
     * @param physical Physical symbolic transition provider.
     * @param labeler Certified labeling of owned physical cells.
     * @param automaton Deterministic task automaton.
     * @param physical_universe Reference for physical-set compatibility.
     * @return A configured provider or an Error.
     *
     * Checks:
     * - Physical, labeler, and reference-set state counts agree.
     * - labeler is compatible with physical_universe.
     * - Labeler and automaton alphabet sizes agree and are positive.
     * - Automaton state count is valid.
     * - The product-state count is representable.
     *
     * Constructs ProductStateSpace from the validated component counts.
     *
     * @pre Physical universe, partition, and labeler boundary ownership
     *      describe the same physical states.
     * @pre Label meanings and encodings agree with the automaton.
     * @pre Dependencies satisfy their semantic contracts.
     *
     * Matching counts cannot establish these semantic associations.
     *
     * @note The reference set is inspected but not retained.
     * @note Does not classify every physical cell during construction.
     *       Encountered cells must receive certified uniform labels.
     * @note Reports incompatible_configuration for mismatched
     *       dependencies and propagates encoding-construction errors.
     */
    [[nodiscard]]
    static Result<ProductTransitionProvider> create(
        std::reference_wrapper<const PhysicalTransitions> physical,
        std::reference_wrapper<const Labeler> labeler,
        std::reference_wrapper<const Automaton> automaton,
        const PhysicalSet& physical_universe);

    ProductTransitionProvider(const ProductTransitionProvider&) = default;
    ProductTransitionProvider(ProductTransitionProvider&&) noexcept = default;

    ProductTransitionProvider& operator=(
        const ProductTransitionProvider&) = delete;

    ProductTransitionProvider& operator=(
        ProductTransitionProvider&&) = delete;

    /** @brief Returns the number of ordinary product states. */
    [[nodiscard]]
    std::uint64_t ordinary_state_count() const noexcept {
        return encoding_.ordinary_state_count();
    }

    /** @brief Returns the unchanged physical command count. */
    [[nodiscard]]
    std::uint64_t command_count() const noexcept {
        return physical_->command_count();
    }

    /** @brief Returns the product-state encoding. */
    [[nodiscard]]
    const ProductStateSpace& encoding() const noexcept {
        return encoding_;
    }

    /**
     * @brief Allocates dependency workspaces and traversal buffers.
     *
     * Compact traversal storage is proportional to grid dimension,
     * in addition to the dependency workspace requirements.
     *
     * @note Does not allocate a buffer per product successor.
     * @note Dependency errors are propagated.
     */
    [[nodiscard]]
    Result<Workspace> make_workspace() const;

    /**
     * @brief Starts traversal of one product state-command transition.
     *
     * @param state Product identifier in [0, ordinary_state_count()].
     * @param command Identifier in [1, command_count()].
     * @param workspace Workspace created by this provider.
     * @return Success or an Error.
     *
     * Validates identifiers and workspace compatibility.
     *
     * For ordinary sources:
     * - Decode the physical state and post-label automaton memory.
     * - Obtain physical successors.
     * - Copy their compact ranges into workspace-owned storage.
     * - Initialize traversal.
     *
     * For outside_state, initialize a traversal yielding only zero.
     *
     * @note Does not consume the source label again.
     * @note Success does not guarantee that every later label query
     *       will succeed; next() may still report an error.
     * @note On failure, the cursor is invalid and must be restarted.
     * @note Provider-owned traversal buffers do not grow during queries.
     *       Dependency allocation guarantees apply separately.
     */
    [[nodiscard]]
    Result<void> start(
        StateId state,
        CommandId command,
        Workspace& workspace) const;

    /**
     * @brief Produces the next encoded successor.
     *
     * @return An engaged optional containing a successor, an empty
     *         optional at successful exhaustion, or an Error.
     *
     * Traversal order:
     * - Yield outside_state first when present.
     * - Then traverse ordinary physical successors in increasing
     *   physical identifier order.
     *
     * For each ordinary successor:
     * - Obtain its certified uniform label.
     * - Apply the DFA transition to the source automaton memory.
     * - Encode and return the resulting product pair.
     *
     * Each successor is returned once. Product identifiers need not
     * be increasing, because automaton memory can vary by successor.
     *
     * Label failures:
     * - NonuniformCellLabel produces unsupported_configuration.
     * - UnresolvedCellLabel produces numerical_failure.
     * - Invalid successful label data produces
     *   internal_invariant_violation.
     * - Dependency errors are propagated.
     *
     * A failed label classification must never cause a successor
     * to be silently skipped.
     *
     * @note Calling before successful start(), or after a query error,
     *       produces invalid_argument for a compatible workspace.
     * @note Incompatible workspace produces incompatible_configuration.
     * @note After exhaustion, repeated calls return an empty optional.
     * @note After an error, the cursor becomes invalid.
     * @note A partial traversal cannot establish that all successors
     *       satisfy a property. It can establish a counterexample.
     * @note Errors should identify the physical successor when relevant.
     */
    [[nodiscard]]
    Result<std::optional<StateId>> next(Workspace& workspace) const;

private:
    ProductTransitionProvider(
        const PhysicalTransitions& physical,
        const Labeler& labeler,
        const Automaton& automaton,
        ProductStateSpace encoding) noexcept;

    const PhysicalTransitions* physical_;
    const Labeler* labeler_;
    const Automaton* automaton_;

    ProductStateSpace encoding_;
};

} // namespace symbolic