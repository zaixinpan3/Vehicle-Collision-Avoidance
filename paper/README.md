# Draft manuscript

`manuscript.tex` is the IEEE Transactions-style draft titled
"A Predictive Control Barrier Function for Vehicle Collision Avoidance With
Nonlinear Relative Motion Estimation". It states the output-feedback control
problem and the conditions under which its clearance budget guarantees
physical separation.

Compile from this folder:

```bash
latexmk -pdf -interaction=nonstopmode -halt-on-error manuscript.tex
```

The derived `manuscript.pdf` is the readable draft. Remove build
intermediates with `latexmk -c manuscript.tex`.

## Algorithm specification

The continuous-time derivation is maintained in
[ALGORITHM.md](../ALGORITHM.md). Section III of the manuscript expresses
each observation as a constraint on the target position at admission
for a fixed motion hypothesis. A single conditional high-gain law
uses a second-order ego chain and a third-order target chain.
One complex residual yields both a local estimate and a disk of possible
future centers. The section derives the common input-to-state bound
and shows how retaining earlier constraints gives forecast inclusion.

In Section IV, Proposition 1 gives the exact signed clearance over a
nonempty intersection of closed convex position constraints. It takes
the larger of the best bound from one constraint and the best bound
from a normal shared by all positions in that intersection.

Theorem 1 proves recursive feasibility and deficit decrease from
forecast inclusion and invariant terminal continuation, including for
nonconvex information sets. Corollary 2 bounds peak shortfall. Theorem 2
uses a rate bound on every plan within the original budget through
handoff. Under (13) of [ALGORITHM.md](../ALGORITHM.md), one optimized
normal per motion and forecast time preserves the primary minimizers
and the cruise tie-breaker. The appendix gives a local contraction condition
for estimating acceleration and turn near straight cruise.

The manuscript defines the continuous-time optimization problem and
states the assumptions behind its guarantees. Numerical solution methods,
enclosure calculations and terminal membership tests belong with the
implementation.

## Numerical evidence and implementation scope

An earlier compact MATLAB controller was evaluated at commit
`2412aa951dd2a7132bf1a9f8746734d0ebffd074` with 13 encounters at 8, 15
and 20 m/s, 400 holds per run and sensor seed 20261107. All 39 runs
completed. Independent plant replay detected no collisions and recorded a
minimum clearance of 0.292 m. On a Ryzen 7 7800X3D under normal scheduling,
15,600 complete calls averaged 15.46 ms and peaked at 87.11 ms after 39.32 s
of separate warm-up. Forty-six calls exceeded the 50 ms control period.
These measurements predate the unified observer and the common-normal result. The continuous-time
theorem assumes sound joint predictions and invariant terminal continuation.

## Figures and submission fields

The generated figure outputs are not tracked. Compilation uses
`driving_environment_junction_v20.pdf`, `ego_bicycle.pdf`, and
`ego_obstacle_dynamics_v04.pdf`.
The generated manuscript PDF and these figure dependencies are excluded
from the source commit.

If a figure PDF is absent, compile its matching LaTeX source with
`pdflatex` in the `figures/` directory before building the manuscript.

Before submission, complete the author, affiliation, funding,
competing-interest, contribution and repository-release declarations.
Authors should review the proofs, references and AI-assistance disclosure.
