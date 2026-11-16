# Certified numerical implementation

The stored `Real` values denote their exact represented values. Certified
evaluators enclose the mathematical point values, including any error in
constants and elementary functions. Derivative providers supply upper bounds
on absolute derivatives throughout the requested boxes.

Each basic arithmetic wrapper takes one adjacent representable step outward
after one IEEE operation. This encloses that operation in any IEEE rounding
direction when intermediate results use the declared type and gradual
underflow is active. Compose the wrappers to cover each intermediate error.
Keep the arithmetic configuration fixed while generating one transition
relation.

The numerical code requires IEC 559 arithmetic with `FLT_EVAL_METHOD == 0`.
Use GCC's standard floating-point semantics with exceptions masked. Builds
that enable fast math, finite-only math, associative math, or reciprocal
approximations are rejected when the compiler exposes those settings. The
enclosure and transition entry points check gradual underflow, including
flush-to-zero and denormals-are-zero modes on SSE2. A dependency must leave
the caller's supported arithmetic mode in effect.

The monotone enclosure uses the certified lower endpoint at the lower corner
and the certified upper endpoint at the upper corner. The derivative method
measures outward-rounded radii from the representable center returned by
`std::midpoint`. A zero-width coordinate or a zero derivative contributes
exactly zero. The method propagates positive contributions upward, then moves
the center evaluation endpoints outward by the resulting radius.

Successor mapping bounds positions in cell units before selecting closed-cell
intersections. It retains the full axis when an intermediate calculation
cannot bound a cell position more tightly. Nonperiodic exits use direct
comparisons with the stored endpoints. Periodic axes reduce the integer cell
range modulo the subdivision count, retaining both seam-adjacent cells when
the enclosure reaches the seam.
