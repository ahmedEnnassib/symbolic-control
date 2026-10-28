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
| $\mathrm{cl}(\cdot)$ | The (topological) closure of a set |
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

- **State and perturbation spaces as hyperrectangles.**
The state and perturbation spaces are assumed to be cartesian products of segments; that is there exists vectors $\underline{\bm{x}},\overline{\bm{x}}\in \mathbb{R}^{n_X}$ and $\underline{\bm{w}},\overline{\bm{w}}\in \mathbb{R}^{n_W}$ such that 
$$\mathbb{X} = \left[\underline{\bm{x}},\overline{\bm{x}}\right] = \prod_{i=1}^{n_X} \left[\underline{x}_i, \overline{x}_i\right],
\qquad \mathbb{W} = \left[\underline{\bm{w}},\overline{\bm{w}}\right] = \prod_{i=1}^{n_W} \left[\underline{w}_i, \overline{w}_i\right].$$

- **Disturbance and information assumptions.**
Disturbances belong to $\mathbb W$, and guarantees cover every admissible disturbance sequence. The controller selects its input without observing the current disturbance. For the initial framework, assume the current symbolic state $q(\bm{x}(t))$ is available correctly; measurement uncertainty would require an additional contract.

- **Supported system properties.**
The user supplies either the monotonicity information or derivative bounds required by the selected enclosure method. These declarations must hold throughout their stated validity domains. Their precise mathematical conditions belong in the reachability contracts.

- **Division of responsibility.**
The user is responsible for the truth of those declarations. The framework validates their structure and compatibility - dimensions, bound ordering, required data - and computes sound results conditional on their validity.

- **Discrete-time interpretation.**
Guarantees concern the supplied discrete-time dynamics. If these originate from a continuous-time model, the sampling and input-holding conventions must be specified. Safety between sampling instants requires a separate justification.

## 3. Discretization and abstraction interfaces

### 3.1 State-space partition

The modeled state domain $\mathbb X$ is partitioned into a finite family of cells
$$
\left(\mathbb X_\xi\right)_{\xi=1}^{m},
$$
satisfying:

- **Nonemptiness:**
  $$
  \forall \xi\in\{1,\ldots,m\},\qquad \mathbb X_\xi\neq\varnothing.
  $$

- **Coverage:**
  $$
  \bigcup_{\xi=1}^{m}\mathbb X_\xi=\mathbb X.
  $$

- **Disjointness:**
  $$
  \forall \xi\neq\xi',\qquad
  \mathbb X_\xi\cap\mathbb X_{\xi'}=\varnothing.
  $$

Consequently, every state in $\mathbb X$ belongs to exactly one cell. Cell-boundary ownership must be explicitly specified and applied consistently.

Each symbolic state $\xi\in\{1,\ldots,m\}$ represents the entire cell $\mathbb X_\xi$. A representative point, such as its center, does not replace the cell when establishing reachability or controller correctness.

The outside-domain region is represented separately by
$$
\mathbb X_0=\mathbb R^{n_X}\setminus\mathbb X,
$$
with the treatment of periodic coordinates specified below.

For each problem instance, the partition is fixed before abstraction and synthesis. In competition instances, it must satisfy the prescribed discretization rules. Alternative abstraction techniques and internal representations must preserve the meaning of the original cells.

Internal subdivisions may be used to compute reachable-set enclosures, provided their results cover the entire original cell for each evaluated command. Such subdivisions do not introduce independently controlled symbolic states.

### 3.2 Uniform grid construction and state quantization

For nonperiodic coordinates, consider the modeled domain
$$
\mathbb X=\prod_{i=1}^{n_X}\left[\underline x_i,\overline x_i\right],
\qquad \underline x_i<\overline x_i.
$$

Each coordinate interval is divided uniformly into $N_i\geq1$ subintervals. The number of cells is therefore
$$
m=\prod_{i=1}^{n_X}N_i.
$$

For each coordinate $i$, define the grid boundaries
$$
x_i^{(j)}
=\underline x_i+j\frac{\overline x_i-\underline x_i}{N_i},
\qquad j\in\{0,\ldots,N_i\}.
$$

To assign each boundary point to exactly one cell, define
$$
I_{i,j}=
\begin{cases}
\left[x_i^{(j-1)},x_i^{(j)}\right),&1\leq j<N_i,\\
\left[x_i^{(N_i-1)},x_i^{(N_i)}\right],&j=N_i.
\end{cases}
$$

Thus, an internal boundary belongs to the interval above it, while the upper endpoint of the modeled domain belongs to the final interval.

A tuple
$$
\bm j=(j_1,\ldots,j_{n_X}),
\qquad j_i\in\{1,\ldots,N_i\},
$$
identifies the cell
$$
\mathbb X_{\operatorname{enc}(\bm j)}
=\prod_{i=1}^{n_X}I_{i,j_i}.
$$

Cells are enumerated with column-major, using
$$
\operatorname{enc}(\bm j)
=1+\sum_{i=1}^{n_X}(j_i-1)
\prod_{k=1}^{i-1}N_k,
$$
where an empty product equals $1$. This defines a bijection between cell-coordinate tuples and symbolic identifiers $\{1,\ldots,m\}$.

For $\bm x\in\mathbb X$, define
$$
j_i(\bm x)
=
1+\min\left\{
N_i-1,\,
\left\lfloor
\frac{x_i-\underline x_i}
{(\overline x_i-\underline x_i)/N_i}
\right\rfloor
\right\}.
$$
The abstraction interface is then
$$
q(\bm x)=
\begin{cases}
\operatorname{enc}\bigl(j_1(\bm x),\ldots,j_{n_X}(\bm x)\bigr),
&\bm x\in\mathbb X,\\
0,&\bm x\notin\mathbb X.
\end{cases}
$$

Domain membership must be checked before applying the coordinate formula. Out-of-domain states must not be clamped into valid cells.

For reachability computations, the closed box associated with a cell is
$$
C_{\bm j}
=\mathrm{cl}\left(\mathbb X_{\operatorname{enc}(\bm j)}\right)
=\prod_{i=1}^{n_X}
\left[x_i^{(j_i-1)},x_i^{(j_i)}\right].
$$
These closed boxes may overlap at their boundaries. Any reachable-set enclosure computed from $C_{\bm j}$ must cover the evolution of every point in that box under the evaluated command and every admissible disturbance.

For robot navigation, the grid resolutions are
$$
(N_1,N_2,N_3)=(100,100,30).
$$
The periodic orientation coordinate follows the normalization and endpoint conventions of Section 3.3.

For temperature regulation,
$$
N_i=n_d=10\quad\text{for every }i,
\qquad m=10^{n_X}.
$$
In this case, the indexing formula simplifies to
$$
\operatorname{enc}(\bm j)
=j_1+\sum_{i=2}^{n_X}(j_i-1)n_d^{i-1}.
$$

### 3.3 Periodic coordinates

For each periodic coordinate $i$, let $L_i>0$ denote its period and choose a canonical interval
$$
[\underline x_i,\overline x_i),
\qquad \overline x_i=\underline x_i+L_i.
$$

Values differing by an integer multiple of $L_i$ represent the same physical coordinate. Define the normalization map
$$
\nu_i(s)
=
\underline x_i+(s-\underline x_i)
-L_i\left\lfloor\frac{s-\underline x_i}{L_i}\right\rfloor.
$$
It satisfies
$$
\nu_i(s)\in[\underline x_i,\overline x_i),
\qquad
\nu_i(s+kL_i)=\nu_i(s)
\quad\text{for every }k\in\mathbb Z.
$$

For nonperiodic coordinates, set $\nu_i(s)=s$. Denote the resulting coordinatewise normalization by $\nu(\bm x)$.

**Partition and quantization.**

A periodic coordinate is divided into $N_i$ uniform intervals using the grid boundaries of Section 3.2. All intervals, including the final one, are half-open:
$$
I_{i,j}=[x_i^{(j-1)},x_i^{(j)}),
\qquad j\in\{1,\ldots,N_i\}.
$$
In particular, $\overline x_i$ is normalized to $\underline x_i$ and belongs to the first interval.

Domain membership and quantization are evaluated after normalization:
$$
q(\bm x)=q\bigl(\nu(\bm x)\bigr).
$$
A periodic coordinate outside its canonical interval does not, by itself, constitute a domain exit. Violations of nonperiodic domain bounds remain domain exits.

For systems with periodic coordinates, the outside region introduced in Section 3.1 is therefore interpreted as
$$
\mathbb X_0
=
\{\bm x\in\mathbb R^{n_X}:\nu(\bm x)\notin\mathbb X\},
$$
where $\mathbb X$ is expressed using canonical coordinate representatives.

**Dynamics and reachable sets.**

The supplied dynamics and specifications must respect the identification of equivalent periodic coordinates. Concrete successor states are interpreted through
$$
\nu\bigl(f(\bm x,\bm u,\bm w)\bigr).
$$

For a reachable-set enclosure $E$, periodic normalization must preserve every represented successor:
$$
\nu(E)=\{\nu(\bm y):\bm y\in E\}.
$$
An implementation may over-approximate this set but must not omit any of its points.

An interval crossing a periodic boundary may become a union of intervals after normalization. Normalizing only its endpoints and treating the result as an ordinary interval is insufficient in general. An interval whose width is at least one full period covers the entire periodic coordinate.

**Robot navigation.**

The orientation coordinate has period $2\pi$, with canonical interval
$$
[-\pi,\pi).
$$
Its normalization is
$$
\nu_\theta(\theta)
=
\theta-2\pi
\left\lfloor\frac{\theta+\pi}{2\pi}\right\rfloor.
$$
Thus, $\pi$ and $-\pi$ have the same canonical representation, and crossing this angular boundary is not a domain exit.

The temperature-regulation application has no periodic state coordinates.