# Requirements

## 1. Purpose and scope

The goal is to develop a modular and extensible C++ framework for
symbolic abstraction and controller synthesis, following the theoretical
framework presented in the [reference paper](../paper/42717210-s7467.pdf).

The framework must support safety and reachability objectives, including
the finite-state automaton specification required by the robot application.
Its initial applications are robot navigation and temperature regulation
in a circular building.

Both applications must use shared mathematical and software contracts.
Model-specific dynamics and reachability methods must remain separate
from generic controller-synthesis algorithms.

The framework must provide a complete CPU implementation that requires
neither GPU hardware nor GPU software dependencies. Additional execution
backends and hardware-specific optimizations may be introduced, provided
they preserve the declared
[mathematical guarantees](mathematical-contracts.md).

The project prioritizes reducing computational work and memory usage
through algorithm and data-structure design. Performance improvements
must be evaluated through reproducible experiments.

This document defines required capabilities, constraints, and acceptance
criteria. Mathematical semantics are defined in [mathematical-contracts.md](mathematical-contracts.md);
software organization and implementation choices are defined in
[architecture.md](architecture.md).

## 2. Requirement conventions

- **Must** indicates a mandatory requirement, without which a minimum viable product (MVP) is not possible.
- **Should** indicates a preferred property; deviations must be justified.
- **May** indicates an optional capability.

Each requirement has a stable identifier, a statement, and an acceptance
criterion. Requirements that depend on unresolved decisions are marked
as pending.

## 3. Functional requirements

### FUN-01 - Safety controller synthesis

**Requirement:** The framework *must* compute the safety domain $R^*$ for a
given safety specification and generate the associated controller.

**Acceptance criteria:**
- The returned domain contains only states satisfying the safety specification.
- At every state in the returned domain, the controller enables at least one command.
- Every enabled command has a nonempty successor set entirely contained in the returned domain.
- The returned domain is the maximal controlled invariant subset of the safe set, relative to the supplied symbolic abstraction and available commands.

### FUN-02 - Reachability controller synthesis

**Requirement:** The framework *must* compute the reachability domain $R^\dagger$ for a
given reachability specification and generate the associated controller.

**Acceptance criteria:**
- From every state in the returned domain, every possible trajectory under the generated controller reaches the target set in finite time.
- At every winning state outside the target, the controller enables at least one command.
- Every enabled command guarantees progress toward the target, as established by a finite progress rank or an equivalent certificate.
- If a safety constraint is supplied, all trajectories satisfy it until reaching the target.
- The returned domain is the maximal winning domain for the specified reachability objective, relative to the supplied symbolic abstraction and available commands.

### FUN-03 - Automaton-based controller synthesis

**Requirement**: The framework *must* support specifications represented by deterministic finite automata, compute the associated winning domain, and generate a controller incorporating the required automaton memory.

**Acceptance criteria:**
- The specification defines labeling, initial automaton state, accepting states, and any rejecting states.
- Label consumption and controller-memory updates follow the convention defined in the mathematical contracts.
- From every winning product state, every possible trajectory under the controller reaches an accepting automaton state in finite time while respecting the specification’s constraints.
- The returned domain is maximal relative to the supplied abstraction, commands, and automaton.
- The result identifies valid initial physical states using the prescribed automaton initialization rule.

### FUN-04 - Monotonicity-based reachability

**Requirement**: The framework *must* allow the user to declare that a system satisfies the supported monotonicity assumptions and use that information to compute a conservative reachable-set enclosure and the corresponding symbolic successors.

**Acceptance criteria:**
- The model configuration explicitly records the user-supplied monotonicity declaration and any information required by the supported monotonicity convention.
- The declaration is treated as a trusted assumption; the engine does not attempt to establish monotonicity through numerical analysis.
- When this method is selected, the enclosure is computed from the appropriate extremal evaluations, accounting for the declared disturbance assumptions.
- Assuming the supplied declarations are valid, the resulting symbolic successor set covers every possible concrete successor, including possible exits from the modeled domain.
- The method is available only when its required declarations have been supplied.

### FUN-05 - Bounded-derivative reachability

**Requirement**: The framework *must* allow the user to supply uniform bounds on the relevant partial derivatives, under the supported differentiability assumptions, and use those bounds to compute a conservative reachable-set enclosure and the corresponding symbolic successors.

**Acceptance criteria:**
- The model configuration records the supplied derivative bounds and their domain of validity, including the applicable states, controls, and disturbances.
- Differentiability and validity of the bounds are treated as trusted user-supplied assumptions; the engine does not attempt to establish them through numerical analysis.
- The engine checks that the supplied bounds have the dimensions and format required by the selected method.
- When this method is selected, the enclosure is computed according to the bounded-derivative construction defined in [mathematical-contracts.md](mathematical-contracts.md).
- Assuming the supplied bounds and assumptions are valid, the symbolic successor set covers every possible concrete successor, including possible exits from the modeled domain.
- The method is available only when its required bounds and declarations have been supplied.


### FUN-06 - Transitions computed on demand

**Requirement**: The framework *must* allow supported controller-synthesis algorithms to request symbolic successors for individual state–action pairs during synthesis, without requiring prior construction or storage of the complete transition model.

**Acceptance criteria**:
- Synthesis can begin before all symbolic transitions have been computed.
- When requested, a transition is obtained using the selected reachability method and the supplied model configuration.
- Every computed transition satisfies the same mathematical soundness contract as a transition constructed beforehand, including the treatment of possible domain exits.
- Uncomputed transitions and failed computations remain distinguishable from successfully computed successor sets. Unknown information cannot justify selecting a controller action.
- For the same symbolic abstraction, action alphabet, and specification, completed exhaustive synthesis returns the same winning domain whether transitions are computed beforehand or on demand.
- On-demand computation takes place during offline synthesis; the resulting controller can execute without further reachable-set calculations.

Computed transitions *may* be cached and reused. Caching is optional and must preserve transition semantics.


### FUN-07 - Optional advanced abstraction and synthesis techniques

**Requirement:** The framework *may* implement advanced abstraction and synthesis techniques, provided they preserve the declared mathematical guarantees and comply with the competition rules.

**Acceptance criteria, when implemented:**

- The technique’s assumptions, scope, and compatibility with the competition rules are documented, including any relevant clarification from the professor.
- The original dynamics, constraints, specification, and prescribed discretization are preserved.
- The resulting controller satisfies the applicable correctness requirements.
- Any limitation concerning completeness or maximality is explicitly reported. A method producing only a certified subset is not presented as satisfying a requirement for the maximal winning domain.
- Performance results include the computation and memory costs introduced by the technique.

### FUN-08 - Controller execution and concretization

**Requirement:** The framework *must* support execution of a synthesized controller by mapping the current continuous state and, where applicable, controller memory to an admissible physical command.

**Acceptance criteria:**

- The continuous state is mapped to a symbolic state according to the partition, boundary, and periodicity conventions defined in [mathematical-contracts.md](mathematical-contracts.md).
- For states within the controller’s winning domain where an action is required, the returned command corresponds to an action authorized by the synthesized controller.
- Controller memory is initialized and updated according to the specification’s declared timing convention.
- States outside the modeled domain, states outside the controller’s winning domain, and task completion produce explicit statuses rather than arbitrary fallback commands.
- Execution preserves the synthesized controller’s safety or progress guarantees under the declared model assumptions.
- Execution requires no additional abstraction or controller synthesis.

## 4. Quality requirements

### QLT-01 - Modularity and single responsibility

**Requirement:** The framework *must* separate its responsibilities into cohesive components with explicit interfaces and dependencies. Each function must perform a clearly defined operation; each class and source file must serve a clearly defined responsibility.

**Acceptance criteria:**

- Each component’s responsibility, inputs, outputs, and dependencies are identifiable and documented at its interface.
- Model definitions, discretization, reachability calculations, symbolic transitions, specifications, synthesis, and controller execution have distinct responsibilities.
- Generic synthesis algorithms contain no model-specific equations or branches identifying the robot or thermal application.
- Changes to a model’s equations do not require modifications to generic synthesis algorithms, provided the model continues to satisfy their contracts.
- Hardware-specific execution details are isolated from model definitions and specification logic.
- Configuration loading, result serialization, and visualization are kept separate from core numerical algorithms.
- Components can be tested independently through explicit inputs and outputs, without relying on shared mutable global state.
- Dependencies between modules follow a documented direction and contain no cycles.

### QLT-02 - Portability and hardware independence

**Requirement:** The framework *must* provide a complete portable CPU implementation and support deployment across documented computing environments without modifying application logic. Hardware-specific acceleration *may* be provided through optional backends.

**Acceptance criteria:**

- Both applications can be built and executed on a supported CPU-only environment without requiring a GPU, CUDA, or Python.
- Supported operating systems, processor architectures, compilers, and required dependencies are documented.
- Moving between supported environments requires only documented build or configuration changes, without editing model definitions, specifications, or generic synthesis algorithms.
- Optional acceleration dependencies are required only when the corresponding backend is enabled.
- Hardware-specific instructions are used only when supported by the target processor; a portable CPU execution path remains available.
- Selecting an unavailable backend produces an explicit diagnostic or follows a documented fallback policy.
- Every supported backend satisfies the same mathematical contracts. Backend-specific numerical behavior and limitations are documented.
- Deployment does not depend on hard-coded machine paths, device identifiers, or cluster-specific settings; these are supplied through configuration.
- Portability is verified by building and running representative instances of both applications in the documented target environments.

### QLT-03 - Performance and benchmarking

**Requirement:** The framework *must* provide reproducible measurements of execution time and memory consumption. Performance improvements must be evaluated against a validated baseline while preserving the applicable mathematical guarantees.

**Acceptance criteria:**

- Benchmarks report abstraction time, synthesis time, total elapsed time, peak memory consumption, and the size or percentage of the certified winning domain.
- Timing boundaries are documented. For interleaved abstraction and synthesis, the accounting method avoids double-counting; total elapsed time is measured independently.
- Initialization, preprocessing, data transfers, verification, and input/output costs are identified so reported speedups do not conceal displaced computation.
- GPU measurements account for asynchronous execution and include appropriate synchronization. Host and device memory consumption are reported separately.
- Each benchmark records the problem configuration, algorithm and backend, numerical settings, software revision, compiler options, hardware, and allocated computing resources.
- Repeated runs follow a documented protocol covering warm-up, repetitions, and sources of randomness. Results report both a representative execution time and its variability.
- Performance comparisons identify differences in workload, abstraction conservatism, and certified coverage. Claims of equivalent results are validated.
- Experiments include common problem instances across the available hardware tiers and scalability measurements under documented time and memory limits.
- Failed, interrupted, or incomplete computations are reported explicitly and are not counted as successfully solved instances.

### QLT-04 - Error handling and diagnostic traceability

**Requirement:** The framework *must* detect and report invalid inputs and execution failures through explicit, documented error mechanisms. Diagnostics must provide sufficient context to identify the failing operation and investigate its cause.

**Acceptance criteria:**

- Configuration validation checks required parameters, dimensions, ranges, and compatibility between selected methods and supplied declarations. Mathematical properties declared by the user remain trusted assumptions.
- Indexing and size calculations detect integer overflow before use. Allocation failures, invalid numerical results, and backend execution errors are surfaced explicitly.
- Errors propagate with contextual information identifying the operation, processing phase, component, and relevant state–action identifiers where available.
- Expected outcomes, including task completion and queries outside the controller’s winning domain, are distinguishable from execution failures.
- Failures are never silently converted into valid transitions, controller actions, or successful synthesis results. Any fallback behavior is explicit and documented.
- Command-line failures return a nonzero exit status. Library interfaces expose failures through a documented structured mechanism.
- Results saved after interruption or failure are marked incomplete and cannot be mistaken for a completed synthesis or a certified maximal domain.
- Error identifiers, diagnostic fields, and common causes are documented, together with corrective guidance where applicable.

Debug builds *should* provide symbolic stack traces where supported; essential diagnostic context remains available in release builds.

### QLT-05 - Numerical soundness and correctness validation

**Requirement:** The framework *must* preserve its mathematical guarantees throughout numerical computation and validate its implementations against the declared mathematical contracts.

**Acceptance criteria:**

- Reachability calculations and conversion to symbolic successors use a documented numerical policy that accounts conservatively for rounding and approximation errors.
- Compiler options and backend implementations are compatible with that numerical policy.
- Validation covers cell boundaries, periodic coordinates, domain exits, and the safety or progress obligations of generated controllers.
- Optimized implementations are compared with a validated reference implementation on tractable instances.
- Numerical soundness is supported by a documented justification; agreement with reference outputs or sampled trajectories alone is insufficient.
- Guarantees remain explicitly conditional on the validity of user-supplied model assumptions and derivative bounds.

## 5. Technical constraints

### 5.1 Implementation language and dependencies

- The computational core *must* be implemented in C++.
- The supported C++ standard, compiler versions, and required dependencies *must* be documented before implementation.
- CUDA acceleration and Python bindings *may* be provided as optional components.
- Building and executing the CPU implementation *must NOT* require CUDA or Python.

### 5.2 Supported systems

- The initial applications *must* include robot navigation and temperature regulation in a circular building.
- The MVP supports systems for which the user supplies the assumptions and information required by either the supported monotonicity-based method or the bounded-derivative method.
- The user is responsible for establishing the validity and applicability of these mathematical assumptions.
- Each application *must* explicitly define its dynamics, admissible controls, disturbances, state domain, and specification.

### 5.3 Competition configuration

- Thermal competition runs *must* use the dynamics, parameters, constraints, and safety specification prescribed in the project slides.
- Each temperature coordinate *must* use ten uniform cells over [17, 22], with cell width 0.5.
- Each heater input *must* take values in {0, 0.3, 0.6}.
- Alternative representations and computational methods *must* preserve these prescribed semantics.
- Experimental configurations that depart from the competition settings *must* be clearly identified and excluded from competition comparisons.

### 5.4 Deployment and execution

- The framework *must* support offline abstraction and controller synthesis, followed by controller execution without additional synthesis.
- Target environments include a CPU-only machine, a GPU-equipped workstation, and the Toubkal cluster.
- Environment-specific build options, resource allocations, and execution settings *must* be supplied through documented configuration.

### 5.5 CPU deployment and instruction-set compatibility

- The framework *must* use C++20 as its minimum language baseline.
- GCC/g++ is the primary supported compiler, and GNU Make is the build system.
- Each supported OS/architecture combination *must* have a documented baseline CPU target.
- CPU executables *must* run on that baseline without requiring optional instruction-set extensions.
- Optimized implementations *may* be compiled for additional instruction sets and selected through runtime capability detection.
- An optimized implementation is selected only when the processor and operating system support its required features; otherwise, execution uses a compatible fallback.
- Architecture-specific compilation guards, intrinsics, and dispatch logic *must* remain isolated within the execution backend.
- Distributable builds *must NOT* globally enable instructions exceeding the documented baseline. Target-specific flags apply only to the corresponding optimized implementations.

## 6. Scope exclusions and open decisions

### 6.1 Outside the mandatory MVP scope

The following capabilities are not required for the MVP:

- Automatic discovery or proof of monotonicity, differentiability, or derivative bounds.
- Online controller synthesis or adaptation during deployment.
- General temporal-logic parsing or automaton acceptance conditions beyond those required by the initial applications.
- Advanced abstraction and synthesis techniques beyond the explicitly required capabilities.
- Python bindings, graphical interfaces, and interactive visualization tools.

Optional extensions remain subject to the applicable correctness and compatibility requirements.

Adaptive control partitions that replace the prescribed thermal grid are outside the competition implementation’s scope unless explicitly authorized by the professor.

### 6.2 Open decisions

The following decisions *must* be recorded when resolved:

- The professor’s clarification concerning advanced techniques and acceptable implicit abstraction or controller certificates.
- The numerical policy used to preserve conservative enclosures.
- The hardware configurations, resource limits, and benchmark protocol used for evaluation.
- The optional techniques and acceleration backends selected for implementation.

Each resolved decision should identify its rationale and any resulting changes to these requirements.