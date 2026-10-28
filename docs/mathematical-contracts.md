# Mathematical contracts

## 1. Scope

This document defines the mathematical objects, assumptions, conventions,
and correctness obligations used by the symbolic-control framework.
It provides a common reference for implementation, validation, and
interpretation of results, complementing the capabilities specified in
[requirements.md](requirements.md).

The framework considers discrete-time dynamical systems with continuous
state spaces, finite control alphabets selected from the admissible
physical inputs, and bounded disturbances where applicable. The initial
applications are robot navigation and temperature regulation in a
circular building.

The contracts cover state partitioning and quantization, reachable-set
enclosures, symbolic transitions, safety and reachability synthesis,
finite-state automaton specifications, and controller concretization
and execution.

The supported reachability methods rely on user-supplied monotonicity
declarations or derivative bounds. The user is responsible for the
validity of these assumptions over their declared domains. The
framework is responsible for correctly applying the selected method
and preserving its guarantees throughout numerical computation,
symbolic synthesis, and controller execution.

All implementations, including alternative transition representations,
on-demand computation, and accelerated backends, must satisfy the
contracts applicable to their declared mathematical operations.
Any additional approximation or method-specific assumption must be
explicitly identified and justified.

Winning-domain and maximality claims are relative to the specified
symbolic abstraction, action alphabet, and objective. Such claims do
not automatically establish maximality for the underlying continuous
system.

Software interfaces, data structures, and execution strategies are
described in [architecture.md](architecture.md). Validation procedures
and performance measurements are described in
[validation-plan.md](validation-plan.md) and
[benchmark-protocol.md](benchmark-protocol.md), respectively.

Finally, we always refer to the [reference paper](../paper/42717210-s7467.pdf)
and the [report](../report/report.pdf) for more details.

## 2. Notation and Preliminary Assumptions

### 2.1 Notation

The framework considers a discrete-time, continuous-state system described by
$$
\bm{x}(t+1)=f\bigl(\bm{x}(t),\bm{u}(t),\bm{w}(t)\bigr),
\qquad t\in\mathbb{N},
$$
where $\bm u(t)$ is the applied control input, and $\bm w(t)$ is the disturbance. Closed-loop dynamics result from connecting this system to a controller.
We adopt the following notation:

| Symbol | Meaning |
|---|---|
| $\mathcal{P}(\cdot)$ | The power set of a set |
| $n_X$ | Dimension of the state space of the system |
| $n_U$ | Dimension of the command space of the system |
| $n_W$ | Dimension of the perturbation space of the system |
| $\mathbb{X}\subset \mathbb{R}^{n_X}$ | State space of the system, assumed to be (topologically) compact |
| $\mathbb{U}\subset \mathbb{R}^{n_U}$ | Command space of the system, assumed to be a finite set $\left\{\bm{u}_1,\cdots,\bm{u}_\ell\right\}$ |
| $\mathbb{W}\subset \mathbb{R}^{n_W}$ | Perturbation space of the system, assumed to be (topologically) compact |
| $\bm{x}(t)\in \mathbb{X}$ | State of the system at time step $t$ |
| $\bm{u}(t)\in \mathbb{U}$ | Command to be received by the system at time step $t$ |
| $\bm{w}(t)\in \mathbb{W}$ | Perturbation to which the system might be subject at time step $t$ |
| $f:\mathbb{R}^{n_X}\times \mathbb{U}\times \mathbb{W}\longrightarrow \mathbb{R}^{n_X}$ | The concrete transition function |
| $\Xi$ | The set $\left\{0,\cdots,m\right\}$ of symbolic states |
| $q: \mathbb{R}^{n_X} \longrightarrow \Xi$ | The abstraction interface |
| $\Sigma$ | The set $\left\{1,\cdots,\ell\right\}$ of symbolic commands |
| $p: \Sigma \longrightarrow \mathbb{U}$ | The concretization interface |
| $g: \Xi\times\Sigma \longrightarrow \mathcal{P}(\Xi)$ | The abstract transition function |
| $\xi(t)\in \Xi$ | The abstract state at time step $t$ |
| $\psi(t)$ | The internal control variable at time step $t$ |
| $\Psi$ | The set of possible states of the internal control variable |
| $\mathcal{T}_\mathrm{symb}\left(\xi_0\right)$ | The set of generated abstract trajectories starting from the abstract state $\xi_0$ |
| $\mathcal{T}_\mathrm{conc}\left(x_0\right)$ | The set of generated concrete trajectories starting from the concrete state $x_0$ |
| $\tilde{\xi}(t) = \begin{pmatrix}\xi(t) \\ \psi(t)\end{pmatrix}$ | The extended abstract state at time step $t$ |


The state, command and perturbation spaces are non-empty.

Disturbances are modeled as arbitrary elements of $\mathbb W$. The controller selects its input without knowledge of the current disturbance realization, and correctness guarantees must hold for every disturbance sequence taking values in $\mathbb W$. No probability distribution is assumed.


The notation $\mathcal T_{\mathrm{conc}}(x_0)$ and $\mathcal T_{\mathrm{symb}}(\xi_0)$ refers to closed-loop trajectories for a fixed system, controller, and controller-memory initialization rule. These dependencies are omitted when clear from context. Each trajectory set includes all evolutions permitted by the disturbance model or abstract transition relation, respectively.

The abstraction interface is more concretly defined as:
$$\forall \bm{x}\in \mathbb{R}^{n_X},\quad q(\bm{x}) = \xi \Longleftrightarrow \bm{x}\in \mathbb{X}_\xi$$
where $\left(\mathbb{X}_\xi\right)_{1\leq \xi\leq m}$ is the adopted partition of $\mathbb{X}$ and $\mathbb{X}_0 = \mathbb{R}^{n_X}\setminus \mathbb{X}$.

Likewise, an explicit definition of the concretization interface is as follows:
$$\forall \sigma \in \Sigma,\quad p(\sigma) = \bm{u}_\sigma.$$


Vector inequalities are interpreted componentwise. All mathematical
definitions use exact quantities; numerical implementations must satisfy
the numerical soundness contract.


### 2.2 Preliminary Assumptions

- **Well-defined dynamics.**
For every $(\bm{x},\bm{u},\bm{w})\in\mathbb X\times\mathbb U\times\mathbb W$, $f(\bm{x},\bm{u},\bm{w})$ exists and is uniquely defined. Its value may lie outside $\mathbb X$.

- **Disturbance and information assumptions.**
Disturbances belong to $\mathbb W$, and guarantees cover every admissible disturbance sequence. The controller selects its input without observing the current disturbance. For the initial framework, assume the current symbolic state $q(\bm{x}(t))$ is available correctly; measurement uncertainty would require an additional contract.

- **Supported system properties.**
The user supplies either the monotonicity information or derivative bounds required by the selected enclosure method. These declarations must hold throughout their stated validity domains. Their precise mathematical conditions belong in the reachability contracts.

- **Division of responsibility.**
The user is responsible for the truth of those declarations. The framework validates their structure and compatibility - dimensions, bound ordering, required data - and computes sound results conditional on their validity.

- **Discrete-time interpretation.**
Guarantees concern the supplied discrete-time dynamics. If these originate from a continuous-time model, the sampling and input-holding conventions must be specified. Safety between sampling instants requires a separate justification.