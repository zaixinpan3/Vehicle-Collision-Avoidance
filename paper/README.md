# Vehicle Collision Avoidance With a Closed-Loop Predictive Control Barrier Function

[The manuscript](manuscript.tex) gives the continuous-time derivation for the
observer and controller. The experiment section
is reserved for future work.

## Reading guide

The main text proves continuous observer coverage, the directional
innovation envelope and the stored maneuver barrier. For other results,
click the parenthesized title in the PDF to open its proof. Click the
result number in the proof heading to return.

- Section II gives the vehicle and measurement models. The target travels
  at positive speed in the analysis.
- Section III designs one gain in three clearance coordinates and verifies
  a common metric at the acceleration drift vertices. Continuous innovation
  and local forcing determine the radar scale. A separate scalar bounds
  ego translation and heading under motion and tire feedback.
- Section IV combines the exact target arc and a held drift with its
  certified mismatch. It derives signed intersample acceleration, future
  guard bounds and a common projection of the measured correction.
- Section V certifies rectangle clearance and intersample loss. The
  controller selects a causal policy with an executable terminal law.
  Terminal safety and closure must hold for the covered information states.
- Sections VI and VII show how the stored policy and its original certificate
  support recursive feasibility and the barrier decrease test. The horizon
  monotonicity result concerns the best certifiable peak loss when shorter
  policies remain available.
- Appendices A–E cover target motion, terminal continuation, clearance
  calculations, suboptimal shortfall, observer proofs and initialization.
- Appendix F derives the tire direction, a second bound on joint
  storage and an excitation condition over time windows.
- Appendix G proves the prediction and directional feedback bounds.
  Appendix H proves the horizon, ordering and invariance results and the
  minimum-area barrier corollary.

## Implementation

The [motion bounds](../src/estimator/nrmmTargetParameters.m) use the
current joint error shape, including velocity and acceleration correlation.
The controller encloses the drift over a hold. It uses the completed
hold for the innovation projection and the upcoming hold for prediction.
Each candidate radius stays with its own forecast center. The observer
keeps neither a prior parameter box nor a heading arc.

A validated tire direction contributes to the heading differential
equation and the scalar budget. It can also improve the current output.
When direction information is weak the chord bound can reach two.

See the [controller entry point](../src/controller/collisionAvoidanceController.m)
for the admission contract. The [continuous design](../src/estimator/nrmmContinuousDesign.m)
solves the radar SDP for each candidate decay rate, rechecks all four
physical vertex inequalities and checks the ego channel limits after gain recovery. The [runtime](../src/estimator/nrmmContinuousObserver.m)
integrates reconstructed measurements numerically. A feedback certificate
also requires an enclosure of all compatible successors and a valid
terminal continuation. ODE tolerances alone give no rigorous integration
error bound. Earlier benchmark tables describe other implementations and
remain available in Git history.

## Build

Run from the paper directory with the required LaTeX packages installed.

```bash
latexmk -pdf -interaction=nonstopmode -halt-on-error manuscript.tex
latexmk -c manuscript.tex
```
