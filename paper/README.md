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
for a fixed motion hypothesis. It derives the observer error bounds and
shows how retaining these constraints gives forecast inclusion.

In Section IV, Proposition 1 evaluates the minimum signed clearance at
a fixed hypothesis, input and forecast time over a nonempty intersection
of closed convex position constraints. A pair attains this minimum for
a finite family. For continuous histories the formula uses a supremum
over pairs. The determining pair can change, so past observations still
constrain future updates.

Theorem 1 uses forecast inclusion and invariant terminal continuation
to prove recursive feasibility and deficit decrease. It also applies to
nonconvex information sets. Corollary 2 gives a peak shortfall bound
under a uniform rate assumption. The appendix proves the two moving-target
identification results.

## Numerical evidence and implementation scope

The current compact MATLAB controller was evaluated at commit
`2412aa951dd2a7132bf1a9f8746734d0ebffd074` with 13 encounters at 8, 15
and 20 m/s, 400 holds per run and sensor seed 20261107. All 39 runs
completed. Independent plant replay detected no collisions and recorded a
minimum clearance of 0.292 m. On a Ryzen 7 7800X3D under normal scheduling,
15,600 complete calls averaged 15.46 ms and peaked at 87.11 ms after 39.32 s
of separate warm-up. Forty-six calls exceeded the 50 ms control period.
The continuous-time theorem assumes sound joint predictions and an invariant
terminal continuation. Numerical replay and desktop timings are empirical.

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
