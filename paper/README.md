# Draft manuscript

`manuscript.tex` is the IEEE Transactions-style draft titled
"Safety-Guaranteed Output-Feedback Collision Avoidance Using NRMM-Based Vehicle
State Estimation". The current revision integrates the exact nonlinear
joint observer--feedback construction and its conditional shift proof. The title's
safety guarantee refers to the conditional mathematical design; the production
Fiala controller does not yet implement the complete certificate construction.

Compile from this folder:

```bash
latexmk -pdf -interaction=nonstopmode -halt-on-error manuscript.tex
```

The derived `manuscript.pdf` is the readable draft. Remove build
intermediates with `latexmk -c manuscript.tex`.

## Algorithm specification

The current continuous-time derivation for the observer and controller is
maintained in [ALGORITHM.md](../ALGORITHM.md). The manuscript records the
formulation and experiments from its own revision.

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
`driving_environment_junction_v20.pdf`, `ego_obstacle_dynamics_v04.pdf`,
`system_architecture_v12.pdf`, and `closed_loop_results_v03.pdf`.
The generated manuscript PDF and these figure dependencies are excluded
from the source commit.

The current system architecture source is
`figures/system_architecture_v12.tex`. Compile it with `pdflatex` in the
`figures/` directory before building the manuscript when its PDF is absent.
The driving-environment figure is generated in the same way from
`figures/driving_environment_junction_v20.tex`. Both vehicle figures share
`figures/vehicle_top_view_v01.tex`, which draws the contoured sedan body,
glazing, mirrors and four tires with independently steered front wheels.
The kinematics figure source is `figures/ego_obstacle_dynamics_v04.tex`.

Before submission, complete the author, affiliation, funding,
competing-interest, contribution and repository-release declarations.
Authors should review the proofs, references and AI-assistance disclosure.
