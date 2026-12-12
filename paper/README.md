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
[ALGORITHM.md](../ALGORITHM.md). The manuscript follows the effect
of ego velocity error on the target estimate and on the maneuver
the controller can certify.

- Sections II and III derive the nonlinear relative motion model
  and couple the GNSS and inertial observer to the radar observer.
- Section IV proves joint coverage in Theorem 1. The ego error bound
  limits the velocity error entering the target observer. The same
  matrix maps this error into the observer and determines the disk
  of possible initial positions. Between radar fixes, the turn
  identity from Section III bounds both course and distance traveled,
  including when a braking target has stopped.
- Section V translates the position bound into a loss of projected
  clearance and constructs the PCBF using signed rectangle distance,
  a common input and an invariant terminal continuation.
- Section VI proves recursive feasibility in Theorem 2 and the
  trajectory-wise output-feedback barrier property in Theorem 3.
  The exact family admits a shift after any prefix. The finite cover
  admits a shift at certified boundaries because every remaining
  segment covers its full entry set. Optimal value decrease assumes
  attainment. The zero level guarantees continuous physical clearance.

Appendices A and B cover the minimum dimension of the conditional
filters and local recovery near straight cruise. Appendix C gives
a sufficient terminal test. Appendix D derives cumulative and peak
shortfall bounds for suboptimal plans. Appendix E proves the conditional
clearance formula and the conditions under which a common normal
preserves the primary minimizers and cruise tie-breaker.

## Numerical evidence and implementation scope

An earlier compact MATLAB controller was evaluated at commit
`2412aa951dd2a7132bf1a9f8746734d0ebffd074` with 13 encounters at 8, 15
and 20 m/s, 400 holds per run and sensor seed 20261107. All 39 runs
completed. Independent plant replay detected no collisions and recorded a
minimum clearance of 0.292 m. On a Ryzen 7 7800X3D under normal scheduling,
15,600 complete calls averaged 15.46 ms and peaked at 87.11 ms after 39.32 s
of separate warm-up. Forty-six calls exceeded the 50 ms control period.
These measurements predate the unified observer and the common-normal
result. The finite construction in Sections IV–VI specifies what
a controller must certify. The sampled MATLAB controller uses separate
numerical propagation and replay checks. Its coverage of every entry
set, continuous-time bounds and terminal handoff remain unverified.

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
