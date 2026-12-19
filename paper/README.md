# State Estimation and Predictive Control Barrier Functions for Vehicle Collision Avoidance

The [manuscript](manuscript.tex) asks how to estimate ego and target motion
during combined braking and steering, and when the resulting error bounds
guarantee separation of the two vehicles. Experiment and Conclusion are reserved.

## Reading guide

- Section II specifies the vehicle dynamics, measurements and safety objective.
- Section III estimates ego heading and body velocity, then relative motion and
  target acceleration. The two observers supply the error bounds for recovering
  target velocity and heading.
- Section IV follows the effect of these errors on predicted motion and future
  feedback commands. A projection onto a separating normal bounds the clearance
  of the two rectangles throughout a command hold.
- Section V constructs the predictive control barrier function (PCBF). Each
  feasible maneuver must reach the terminal domain by the deadline. The peak
  shortfall identifies a certificate of separation and the area ranks plans
  within each class.
- Section VI proves recursive feasibility and barrier decrease by retaining
  the unexecuted feedback policy. The zero level preserves the design clearance.
  The larger strict sublevel guarantees positive separation.

The two main proofs cover radar innovation and the shift of a certified
maneuver. Click a linked result title for its proof and the result number
in the proof heading to return.

- Appendices A–D give motion recovery and prediction, terminal entry,
  clearance geometry and shortfall estimates.
- Appendices E–F give the observer gains, initialization, heading feedback,
  excitation conditions and alternative readouts for weak motion cues.
- Appendix G constructs the error responses, model bounds and continuous
  constraint checks. Appendix H proves the ordering and invariance results
  and compares the stored barrier with minimum-area values.
- Appendix I gives the online optimization and verification steps. The
  [two-page formulation](tube_pcbf_two_pages.tex) summarizes the prediction
  tube and control program separately.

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
