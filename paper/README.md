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
integrates reconstructed measurements numerically. Appendix E derives the
offline objective from the four clearance responses. The optional third
argument of `nrmmContinuousDesign` carries the scaled response rows.
The [repository guide](../README.md) shows how to extract them.

For the continuous design the [planner](../src/controller/solvePredictiveControl.m)
uses affine arithmetic on the static bicycle field over one trial region
per hold. The comparison exponential bounds the integrated remainder.
The region, sensing, command, slew and neutral entry rows are hard.
The full signed distance dual supplies a reference direction for each
hold. Fixing that direction is sufficient and can lose feasible plans.
The MATLAB implementation uses CasADi with IPOPT for the three condensed
programs. It checks the commands and reconstructs four signed deficits per
hold before comparing plans. The LP uses linear chords of the positive parts.
The stored barrier integrates the positive parts of three quadratics obtained
from the signed deficits. This can certify separation when the LP envelope
cannot. Only the linear objectives enter the LP optimality comparison.
The 16 area inequalities
include the empty subset. A solver status cannot establish
the peak optimum or the area-cost bound for a numerical iterate.

The default uses the product of error balls. The optional
`prior.contract.tube.refineSupports` setting tests a multiplier for the most
recent radar error constraint and directional upper bounds from the joint
ego storage. The first link uses the already selected acceleration schedule.
Later links use bounds valid across all admissible schedules. Each calculation retains the original bound as a fallback.
The area used for the barrier integrates the pointwise envelope. Appendix C
distinguishes the alternative bound for individual whole-hold executions.

The neutral support and admissibility contract must cover the supplied
terminal box indefinitely. The rolling cone in Appendix B is one
sufficient construction. The implementation checks entry and transition
and assumes the supplied continuation contract. For a straight target
it accounts for projected speed and acceleration. An optional exponential
transient requires the stronger ego support assumption described in the
controller help. For turns with curvature separated from zero it bounds
each corner's radius about the turning center. A separate opt-in spatial
test covers intervals including zero curvature given an ego reach disk
and positive target speed along the same curve. Its numerical illustration
checks geometry alone. Observer integration,
floating-point arithmetic and command delivery timing require external
bounds. The tests check algebra and interfaces. They establish neither
general nonlinear feasibility nor a hardware deadline.

From the repository root, `python3 tests/clearanceCertificateTest.py`
checks the pointwise inequalities and area identity on 10,000 synthetic
algebraic cases with 401 time fractions each. The MATLAB tests in
[`tubePcbfTest`](../tests/tubePcbfTest.m) also check the signed projections,
terminal bounds, program dimensions and stored-plan comparison.

## Build

Run from the paper directory with the required LaTeX packages installed.

```bash
(cd figures && latexmk -pdf -interaction=nonstopmode -halt-on-error ego_obstacle_dynamics_v04.tex)
latexmk -pdf -interaction=nonstopmode -halt-on-error tube_pcbf_two_pages.tex
latexmk -pdf -interaction=nonstopmode -halt-on-error manuscript.tex
latexmk -c manuscript.tex
```
