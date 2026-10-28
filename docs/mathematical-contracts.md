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

```math
\boldsymbol{x}(t+1)=f\bigl(\boldsymbol{x}(t),\boldsymbol{u}(t),\boldsymbol{w}(t)\bigr),
\qquad t\in\mathbb{N}_0,
```

where $\boldsymbol{u}(t)$ is the applied control input, and $\boldsymbol{w}(t)$ is the disturbance. Closed-loop dynamics result from connecting this system to a controller.
Here, $\mathbb{N}_0=\{0,1,2,\ldots\}$. We adopt the following notation:

| Symbol | Meaning |
|---|---|
| $\mathcal{P}(\cdot)$ | The power set of a set |
| $\mathrm{cl}(\cdot)$ | The (topological) closure of a set |
| $n_X$ | Dimension of the state space of the system |
| $n_U$ | Dimension of the command space of the system |
| $n_W$ | Dimension of the perturbation space of the system |
| $\mathbb{X}\subset \mathbb{R}^{n_X}$ | Modeled state domain in canonical coordinates; the physical domain is compact with periodic endpoints identified |
| $\mathbb{U}\subset \mathbb{R}^{n_U}$ | Command space of the system, assumed to be a finite set $\left\{\boldsymbol{u}_1,\cdots,\boldsymbol{u}_\ell\right\}$ |
| $\mathbb{W}\subset \mathbb{R}^{n_W}$ | Perturbation space of the system, assumed to be (topologically) compact |
| $\boldsymbol{x}(t)\in \mathbb{R}^{n_X}$ | State of the system at time step $t$ |
| $\boldsymbol{u}(t)\in \mathbb{U}$ | Command to be received by the system at time step $t$ |
| $\boldsymbol{w}(t)\in \mathbb{W}$ | Perturbation to which the system might be subject at time step $t$ |
| $f:\mathbb{R}^{n_X}\times \mathbb{U}\times \mathbb{W}\longrightarrow \mathbb{R}^{n_X}$ | The concrete transition function |
| $\Xi$ | The set $\left\{0,\cdots,m\right\}$ of symbolic states |
| $q: \mathbb{R}^{n_X} \longrightarrow \Xi$ | The abstraction interface |
| $\Sigma$ | The set $\left\{1,\cdots,\ell\right\}$ of symbolic commands |
| $p: \Sigma \longrightarrow \mathbb{U}$ | The concretization interface |
| $g: \Xi\times\Sigma \longrightarrow \mathcal{P}(\Xi)$ | The abstract transition function |
| $\xi(t)\in \Xi$ | The abstract state at time step $t$ |
| $\psi(t)$ | The internal control variable at time step $t$ |
| $\Psi$ | The set of possible states of the internal control variable |
| $\mathcal{T}_{\mathrm{symb}}\left(\xi_0\right)$ | The set of generated abstract trajectories starting from the abstract state $\xi_0$ |
| $\mathcal{T}_{\mathrm{conc}}\left(x_0\right)$ | The set of generated concrete trajectories starting from the concrete state $x_0$ |
| $\tilde{\xi}(t)=(\xi(t),\psi(t))\in\Xi\times\Psi$ | The extended abstract state at time step $t$ |

The state, command and perturbation spaces are non-empty.

Disturbances are modeled as arbitrary elements of $\mathbb{W}$. The controller selects its input without knowledge of the current disturbance realization, and correctness guarantees must hold for every disturbance sequence taking values in $\mathbb{W}$. No probability distribution is assumed.

The notation $\mathcal{T}_{\mathrm{conc}}(x_0)$ and $\mathcal{T}_{\mathrm{symb}}(\xi_0)$ refers to closed-loop trajectories for a fixed system, controller, and controller-memory initialization rule. These dependencies are omitted when clear from context. Each trajectory set includes all evolutions permitted by the disturbance model or abstract transition relation, respectively.

The abstraction interface is more concretely defined as:

```math
\forall \boldsymbol{x}\in \mathbb{X},\ \forall\xi\in\{1,\ldots,m\},\quad q(\boldsymbol{x}) = \xi \Longleftrightarrow \boldsymbol{x}\in \mathbb{X}_\xi.
```

where $\left(\mathbb{X}_\xi\right)_{1\leq \xi\leq m}$ is the adopted partition of $\mathbb{X}$ and, in the absence of periodic coordinates, $\mathbb{X}_0 = \mathbb{R}^{n_X}\setminus \mathbb{X}$. For periodic coordinates, normalization is applied first, as specified in Section 3.3.

Likewise, an explicit definition of the concretization interface is as follows:

```math
\forall \sigma \in \Sigma,\quad p(\sigma) = \boldsymbol{u}_\sigma.
```

Vector inequalities are interpreted componentwise. All mathematical
definitions use exact quantities; numerical implementations must satisfy
the numerical soundness contract.

### 2.2 Preliminary Assumptions

**Well-defined dynamics.**

For every $(\boldsymbol{x},\boldsymbol{u},\boldsymbol{w})\in\mathbb{X}\times\mathbb{U}\times\mathbb{W}$, $f(\boldsymbol{x},\boldsymbol{u},\boldsymbol{w})$ exists and is uniquely defined. Its value may lie outside $\mathbb{X}$.

**State and perturbation spaces as hyperrectangles.**

For systems without periodic coordinates, the modeled state domain and disturbance set are Cartesian products of closed intervals. There exist vectors $\underline{\boldsymbol{x}},\overline{\boldsymbol{x}}\in \mathbb{R}^{n_X}$ and $\underline{\boldsymbol{w}},\overline{\boldsymbol{w}}\in \mathbb{R}^{n_W}$ such that

```math
\mathbb{X} = \left[\underline{\boldsymbol{x}},\overline{\boldsymbol{x}}\right] = \prod_{i=1}^{n_X} \left[\underline{x}_i, \overline{x}_i\right],
\qquad \mathbb{W} = \left[\underline{\boldsymbol{w}},\overline{\boldsymbol{w}}\right] = \prod_{i=1}^{n_W} \left[\underline{w}_i, \overline{w}_i\right].
```

For periodic state coordinates, the canonical intervals are half-open as specified in Section 3.3. Compactness refers to the physical domain with periodic endpoints identified, rather than its half-open coordinate representation.

**Disturbance and information assumptions.**

Disturbances belong to $\mathbb{W}$, and guarantees cover every admissible disturbance sequence. The controller selects its input without observing the current disturbance. For the initial framework, assume the current symbolic state $q(\boldsymbol{x}(t))$ is available correctly; measurement uncertainty would require an additional contract.

**Supported system properties.**

The user supplies either the monotonicity information or derivative bounds required by the selected enclosure method. These declarations must hold throughout their stated validity domains. Their precise mathematical conditions belong in the reachability contracts.

**Division of responsibility.**

The user is responsible for the truth of those declarations. The framework validates their structure and compatibility - dimensions, bound ordering, required data - and computes sound results conditional on their validity.

**Discrete-time interpretation.**

Guarantees concern the supplied discrete-time dynamics. If these originate from a continuous-time model, the sampling and input-holding conventions must be specified. Safety between sampling instants requires a separate justification.

## 3. Discretization and abstraction interfaces

### 3.1 State-space partition

The modeled state domain $\mathbb{X}$ is partitioned into a finite family of cells

```math
\left(\mathbb{X}_\xi\right)_{\xi=1}^{m},
```

satisfying:

**Nonemptiness:**

```math
\forall \xi\in\{1,\ldots,m\},\qquad \mathbb{X}_\xi\neq\varnothing.
```

**Coverage:**

```math
\bigcup_{\xi=1}^{m}\mathbb{X}_\xi=\mathbb{X}.
```

**Disjointness:**

```math
\forall \xi\neq\xi',\qquad
  \mathbb{X}_\xi\cap\mathbb{X}_{\xi'}=\varnothing.
```

Consequently, every state in $\mathbb{X}$ belongs to exactly one cell. Cell-boundary ownership must be explicitly specified and applied consistently.

Each symbolic state $\xi\in\{1,\ldots,m\}$ represents the entire cell $\mathbb{X}_\xi$. A representative point, such as its center, does not replace the cell when establishing reachability or controller correctness.

For systems without periodic coordinates, the outside-domain region is represented separately by

```math
\mathbb{X}_0=\mathbb{R}^{n_X}\setminus\mathbb{X},
```

with the treatment of periodic coordinates specified below.

For each problem instance, the partition is fixed before abstraction and synthesis. In competition instances, it must satisfy the prescribed discretization rules. Alternative abstraction techniques and internal representations must preserve the meaning of the original cells.

Internal subdivisions may be used to compute reachable-set enclosures, provided their results cover the entire original cell for each evaluated command. Such subdivisions do not introduce independently controlled symbolic states.

### 3.2 Uniform grid construction and state quantization

For a system with only nonperiodic coordinates, consider the modeled domain

```math
\mathbb{X}=\prod_{i=1}^{n_X}\left[\underline{x}_i,\overline{x}_i\right],
\qquad \underline{x}_i<\overline{x}_i.
```

Each coordinate interval is divided uniformly into $N_i\geq1$ subintervals. The number of cells is therefore

```math
m=\prod_{i=1}^{n_X}N_i.
```

For each coordinate $i$, define the grid boundaries

```math
x_i^{(j)}
=\underline{x}_i+j\frac{\overline{x}_i-\underline{x}_i}{N_i},
\qquad j\in\{0,\ldots,N_i\}.
```

To assign each boundary point to exactly one cell, define

```math
I_{i,j}=
\begin{cases}
\left[x_i^{(j-1)},x_i^{(j)}\right),&1\leq j<N_i,\\
\left[x_i^{(N_i-1)},x_i^{(N_i)}\right],&j=N_i.
\end{cases}
```

Thus, an internal boundary belongs to the interval above it, while the upper endpoint of the modeled domain belongs to the final interval.

A tuple

```math
\boldsymbol{j}=(j_1,\ldots,j_{n_X}),
\qquad j_i\in\{1,\ldots,N_i\},
```

identifies the cell

```math
\mathbb{X}_{\operatorname{enc}(\boldsymbol{j})}
=\prod_{i=1}^{n_X}I_{i,j_i}.
```

Cells are enumerated in column-major order (the first coordinate varies fastest), using

```math
\operatorname{enc}(\boldsymbol{j})
=1+\sum_{i=1}^{n_X}(j_i-1)
\prod_{k=1}^{i-1}N_k,
```

where an empty product equals $1$. This defines a bijection between cell-coordinate tuples and symbolic identifiers $\{1,\ldots,m\}$.

For $\boldsymbol{x}\in\mathbb{X}$, define

```math
j_i(\boldsymbol{x})
=
1+\min\left\{
N_i-1,\,
\left\lfloor
\frac{x_i-\underline{x}_i}
{(\overline{x}_i-\underline{x}_i)/N_i}
\right\rfloor
\right\}.
```

The abstraction interface is then

```math
q(\boldsymbol{x})=
\begin{cases}
\operatorname{enc}\bigl(j_1(\boldsymbol{x}),\ldots,j_{n_X}(\boldsymbol{x})\bigr),
&\boldsymbol{x}\in\mathbb{X},\\
0,&\boldsymbol{x}\notin\mathbb{X}.
\end{cases}
```

Domain membership must be checked before applying the coordinate formula. Out-of-domain states must not be clamped into valid cells.

For reachability computations, the closed box associated with a cell is

```math
C_{\boldsymbol{j}}
=\mathrm{cl}\left(\mathbb{X}_{\operatorname{enc}(\boldsymbol{j})}\right)
=\prod_{i=1}^{n_X}
\left[x_i^{(j_i-1)},x_i^{(j_i)}\right].
```

These closed boxes may overlap at their boundaries. Any reachable-set enclosure computed from $C_{\boldsymbol{j}}$ must cover the evolution of every point in that box under the evaluated command and every admissible disturbance.

For robot navigation, the grid resolutions are

```math
(N_1,N_2,N_3)=(100,100,30).
```

The periodic orientation coordinate follows the normalization and endpoint conventions of Section 3.3. The closed-box construction above uses closure in Euclidean coordinates, before periodic normalization.

For temperature regulation,

```math
N_i=n_d=10\quad\text{for every }i,
\qquad m=10^{n_X}.
```

In this case, the indexing formula simplifies to

```math
\operatorname{enc}(\boldsymbol{j})
=j_1+\sum_{i=2}^{n_X}(j_i-1)n_d^{i-1}.
```

### 3.3 Periodic coordinates

For each periodic coordinate $i$, let $L_i>0$ denote its period and choose a canonical interval

```math
[\underline{x}_i,\overline{x}_i),
\qquad \overline{x}_i=\underline{x}_i+L_i.
```

Values differing by an integer multiple of $L_i$ represent the same physical coordinate. Define the normalization map

```math
\nu_i(s)
=
\underline{x}_i+(s-\underline{x}_i)
-L_i\left\lfloor\frac{s-\underline{x}_i}{L_i}\right\rfloor.
```

It satisfies

```math
\nu_i(s)\in[\underline{x}_i,\overline{x}_i),
\qquad
\nu_i(s+kL_i)=\nu_i(s)
\quad\text{for every }k\in\mathbb{Z}.
```

For nonperiodic coordinates, set $\nu_i(s)=s$. Denote the resulting coordinatewise normalization by $\nu(\boldsymbol{x})$.

**Partition and quantization.**

A periodic coordinate is divided into $N_i$ uniform intervals using the grid boundaries of Section 3.2. All intervals, including the final one, are half-open:

```math
I_{i,j}=[x_i^{(j-1)},x_i^{(j)}),
\qquad j\in\{1,\ldots,N_i\}.
```

In particular, $\overline{x}_i$ is normalized to $\underline{x}_i$ and belongs to the first interval.

Domain membership and quantization are evaluated after normalization:

```math
q(\boldsymbol{x})=q\bigl(\nu(\boldsymbol{x})\bigr).
```

A periodic coordinate outside its canonical interval does not, by itself, constitute a domain exit. Violations of nonperiodic domain bounds remain domain exits.

For systems with periodic coordinates, the outside region introduced in Section 3.1 is therefore interpreted as

```math
\mathbb{X}_0
=
\{\boldsymbol{x}\in\mathbb{R}^{n_X}:\nu(\boldsymbol{x})\notin\mathbb{X}\},
```

where $\mathbb{X}$ is expressed using canonical coordinate representatives.

**Dynamics and reachable sets.**

The supplied dynamics and specifications must respect the identification of equivalent periodic coordinates. Concrete successor states are interpreted through

```math
\nu\bigl(f(\boldsymbol{x},\boldsymbol{u},\boldsymbol{w})\bigr).
```

For a reachable-set enclosure $E$, periodic normalization must preserve every represented successor:

```math
\nu(E)=\{\nu(\boldsymbol{y}):\boldsymbol{y}\in E\}.
```

An implementation may over-approximate this set but must not omit any of its points.

An interval crossing a periodic boundary may become a union of intervals after normalization. Normalizing only its endpoints and treating the result as an ordinary interval is insufficient in general. An interval whose width is at least one full period covers the entire periodic coordinate.

**Robot navigation.**

The orientation coordinate has period $2\pi$, with canonical interval

```math
[-\pi,\pi).
```

Its normalization is

```math
\nu_\theta(\theta)
=
\theta-2\pi
\left\lfloor\frac{\theta+\pi}{2\pi}\right\rfloor.
```

Thus, $\pi$ and $-\pi$ have the same canonical representation, and crossing this angular boundary is not a domain exit.

The temperature-regulation application has no periodic state coordinates.
