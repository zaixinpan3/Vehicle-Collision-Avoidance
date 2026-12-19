# Vehicle Collision Avoidance With a Closed-Loop Predictive Control Barrier Function

[The manuscript](manuscript.tex) gives the continuous-time derivation for the
observer and controller. The experiment section
is reserved for future work.

## Reading guide

Start with the [two-page tube formulation](tube_pcbf_two_pages.tex).
The manuscript proves observer coverage, joint response bounds and the
stored trajectory barrier. Linked result titles jump to their proofs.

- Section II gives the vehicle and measurement models. The target travels
  at positive speed in the analysis.
- Section III designs one gain in three clearance coordinates and verifies
  a common metric at the acceleration drift vertices. Continuous innovation
  and local forcing determine the radar scale. A separate scalar bounds
  ego translation and heading under motion and tire feedback.
- Section IV maps the current observer shape and future readout errors
  into a sampled feedback tube. Slew limits use the support of the
  difference between consecutive command responses.
- Section V uses a common rectangle distance dual witness across each
  hold. The peak LP sets a clearance cap. One epigraph variable per
  hold represents the area of the continuous shortfall envelope.
- Sections VI and VII retain the original tube and executable handoff
  when shifting. A newly optimized candidate competes with the original
  suffix on separation class, area and fixed-cruise cost. The horizon
  result concerns the best certified peak when all shorter choices remain
  available.
- Appendices A–E cover target motion, terminal continuation, clearance
  calculations, suboptimal shortfall, observer proofs and initialization.
- Appendix F derives the tire direction, a second bound on joint
  storage and an excitation condition over time windows.
- Appendix G constructs the affine held model, comparison exponential
  and monitoring reserves. Appendix H proves the barrier ordering,
  invariance and minimum-area results.

## Implementation

The [motion bounds](../src/estimator/nrmmTargetParameters.m) use the
current joint error shape, including velocity and acceleration correlation.
Each fresh tube transports the root motion bounds over the planned holds.
Subsequent observer schedules leave a retained tube unchanged.

A validated tire direction contributes to the heading differential
equation and the scalar budget. It can also improve the current output.
When direction information is weak the chord bound can reach two.

See the [controller entry point](../src/controller/collisionAvoidanceController.m)
for the admission contract. The [continuous design](../src/estimator/nrmmContinuousDesign.m)
solves the radar SDP for each candidate decay rate, rechecks all four
physical vertex inequalities and checks the ego channel limits after gain recovery. The [runtime](../src/estimator/nrmmContinuousObserver.m)
integrates reconstructed measurements numerically.

For the continuous design the [planner](../src/controller/solvePredictiveControl.m)
uses affine arithmetic on the static bicycle field over one trial region
per hold. The comparison exponential bounds the integrated remainder.
The region, sensing, command, slew and neutral entry rows are hard.
The full signed distance dual supplies a reference direction for each
hold. Fixing that direction is sufficient and can lose feasible plans.
The MATLAB implementation uses CasADi with IPOPT for the three condensed
programs. It checks the returned commands against the rows and reconstructs
endpoint deficits before comparing plans. A solver status cannot establish
the peak optimum or the area-cost bound for a numerical iterate.

The neutral support and admissibility contract must cover the supplied
terminal box indefinitely. The rolling cone in Appendix B is one
sufficient construction. The implementation checks entry and transition
and assumes the supplied continuation contract. Its observer integration,
floating-point arithmetic and command delivery timing require external
bounds. The tests check algebra and interfaces. They establish neither
general nonlinear feasibility nor a hardware deadline.

## Build

Run from the paper directory with the required LaTeX packages installed.

```bash
(cd figures && latexmk -pdf -interaction=nonstopmode -halt-on-error ego_obstacle_dynamics_v04.tex)
latexmk -pdf -interaction=nonstopmode -halt-on-error tube_pcbf_two_pages.tex
latexmk -pdf -interaction=nonstopmode -halt-on-error manuscript.tex
latexmk -c manuscript.tex
```
