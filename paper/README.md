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
- Section III sizes a fixed invariant ellipsoid in three clearance
  coordinates measured in meters. Filtered GNSS and inertial signals give a joint bound
  on translation and heading. The controller reads velocity and heading
  directly from this bound.
- Section IV gives position and directional bounds in the current ego
  frame. A matched correction bounds physical rows on histories
  carrying a measurement witness. Fresh plans use fixed supports.
- Section V certifies rectangle clearance and intersample loss. The
  controller selects a causal policy with an executable terminal law.
  Terminal safety and closure must hold for the covered information states.
- Sections VI and VII show how the stored policy and its original certificate
  support recursive feasibility and the barrier decrease test. The horizon
  monotonicity result concerns the best certifiable peak loss when shorter
  policies remain available.
- Appendices A–E cover target motion, terminal continuation, clearance
  calculations, suboptimal shortfall, observer proofs and initialization.
- Appendix F derives the optional instantaneous tire direction for
  steady straight travel.
- Appendix G proves the prediction and directional feedback bounds.
  Appendix H proves the horizon, ordering and invariance results and the
  minimum-area barrier corollary.

## Implementation

The tire direction can replace a weak regression at readout. The runtime
selects a direction with its paired error bound and keeps no heading arc.

See the [controller entry point](../src/controller/collisionAvoidanceController.m)
for the admission contract. The [continuous design](../src/estimator/nrmmContinuousDesign.m)
solves the radar SDP for each candidate decay rate, verifies the physical
LMI and checks the ego channel limits after gain recovery. The [runtime](../src/estimator/nrmmContinuousObserver.m)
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
