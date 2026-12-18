# Vehicle Collision Avoidance With a Closed-Loop Predictive Control Barrier Function

[The manuscript](manuscript.tex) gives the continuous-time derivation for the
observer and controller. The experiment section
is reserved for future work.

## Reading guide

- Section II gives the vehicle and measurement models. The target travels
  at positive speed in the analysis.
- Section III derives the continuous injection gains and the deterministic
  error bounds. The ego observer separates GNSS and IMU signals, then
  combines motion and tire information in a complex heading state.
- Section IV retains a heading arc across decisions. It derives position
  and directional bounds in the current ego frame, including the dependence
  between the innovation and the remaining error budget.
- Section V certifies rectangle clearance and intersample loss. The
  controller selects a causal policy with an executable terminal law.
  Terminal safety and closure must hold for the covered information states.
- Sections VI and VII show how the stored policy and its original certificate
  support recursive feasibility and the barrier decrease test. The horizon
  monotonicity result concerns the best certifiable peak loss when shorter
  policies remain available.
- Appendices A–F cover target prediction, examples of terminal continuation,
  clearance calculations, suboptimal shortfall, a longitudinal feedback
  example and ego initialization. The longitudinal example is an existence
  result with a small margin.

## Implementation

See the [controller entry point](../src/controller/collisionAvoidanceController.m)
for the admission contract. The [continuous design](../src/estimator/nrmmContinuousDesign.m)
checks a finite family of LMI candidates. The [runtime](../src/estimator/nrmmContinuousObserver.m)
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
