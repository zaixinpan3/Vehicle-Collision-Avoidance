# State Estimation and Predictive Control Barrier Functions for Vehicle Collision Avoidance

The [manuscript](manuscript.tex) asks how to estimate ego and target motion
during combined braking and steering, and when the resulting error bounds
guarantee separation of the two vehicles. Experiment and Conclusion are reserved.

## Reading guide

- Section II specifies the vehicle dynamics, measurements and safety objective.
- Section III estimates ego heading and body velocity, then relative motion and
  target acceleration. The two observers supply the error bounds for recovering
  target velocity and heading.
- Section IV follows the same errors through prediction, feedback and
  clearance. Interpolating the response rows and matching physical corners
  across the endpoints gives a four-node bound throughout a command hold.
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
  excitation conditions and paired bounds under weak motion cues.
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

The [controller](../src/controller/collisionAvoidanceController.m) requires a
prepared continuous observer. The same minimax SDP uses four-node rows
from two reference holds at initialization or from supplied design data.
The estimator evolves both error budgets. The planner propagates one
shared response, including the joint target and radar residual over up to
three completed links. Verification also evaluates one initial target arc
across the horizon with two subdivisions per ratio axis.

The LP uses four nodes per hold. Verification combines position and yaw
on each corner and integrates the positive quadratic pieces. The stored
suffix retains these pieces, the original frame and the measured feedback
law. At transfer the six directional rows require the neutral travel
bounds, range, terminal state and actuator checks in Appendix B. A target
directly ahead may fail the lateral test despite a large separation.

The [MATLAB tests](../tests/tubePcbfTest.m) exercise the solver, shift,
directional handoff and rejection of incompatible contracts. The
[Python check](../tests/clearanceCertificateTest.py) verifies the
clearance algebra on synthetic holds. Neither establishes vehicle-level
feasibility or a real-time deadline.

## Build

Run from the paper directory with the required LaTeX packages installed.

```bash
(cd figures && latexmk -pdf -interaction=nonstopmode -halt-on-error ego_obstacle_dynamics_v04.tex)
latexmk -pdf -interaction=nonstopmode -halt-on-error tube_pcbf_two_pages.tex
latexmk -pdf -interaction=nonstopmode -halt-on-error manuscript.tex
latexmk -c manuscript.tex
```
