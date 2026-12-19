# State Estimation and Predictive Control Barrier Functions for Vehicle Collision Avoidance

The [manuscript](manuscript.tex) studies separation at the times when
the controller issues commands. The [two-page formulation](tube_pcbf_two_pages.tex)
summarizes the tube, the node constraint and the one-step proof.
Experiment and Conclusion remain reserved.

## Reading guide

- Sections II and III define the vehicle model and derive continuous
  error bounds for ego motion, heading and the relative state.
- Section IV propagates common errors through measured feedback.
  Projecting position and yaw together gives one affine lower bound
  on the gap at each preterminal node.
- Section V minimizes the peak and then the sum of node shortfalls.
  The terminal node has a hard entry test.
- Section VI proves recursive feasibility by retaining the original
  feedback policy. Deleting one command removes the current node
  shortfall. Zero score preserves the design clearance. Scores below
  the fixed separation threshold ensure a positive gap at every node.

Contact between nodes remains possible. The monitoring mesh checks
model and sensing assumptions that make the node bounds valid.

Appendix A derives the target motion and Appendix B gives the neutral
handoff. Appendices C and D cover observer design, initialization,
heading excitation and velocity readout. Appendix E derives the held
model and bounds the shared plant and observer errors.

## Implementation

The [motion bounds](../src/estimator/nrmmTargetParameters.m) use the
current joint error shape, including velocity and acceleration correlation.
Each fresh tube transports the root motion bounds over the planned holds.
Subsequent observer schedules leave a retained tube unchanged.

A validated tire direction contributes to the heading differential
equation and the scalar budget. It can also improve the current output.
When direction information is weak the chord bound can reach two.

The [controller](../src/controller/collisionAvoidanceController.m) requires a
prepared continuous observer. Its offline radar design uses the signed
position and yaw responses of the node constraints. Without sample
plans the reference rows use times 0, h and 2h. The planner retains
up to three completed radar links and one initial target arc over the
whole horizon with two subdivisions per ratio axis.

The optimizer and verifier use the same signed deficit at each control
node. The stored suffix retains the original shortfalls, frame, gains
and response columns. At transfer the six directional rows require the neutral travel
bounds, range, terminal state and actuator checks in Appendix B. A target
directly ahead may fail the lateral test despite a large separation.

The [MATLAB tests](../tests/tubePcbfTest.m) exercise the solver, shift,
directional handoff and rejection of incompatible contracts. The
[Python check](../tests/clearanceCertificateTest.py) verifies the
node projection and score inequalities on synthetic data. Neither establishes vehicle-level
feasibility or a real-time deadline.

## Build

Run from the paper directory with the required LaTeX packages installed.

```bash
(cd figures && latexmk -pdf -interaction=nonstopmode -halt-on-error ego_obstacle_dynamics_v04.tex)
latexmk -pdf -interaction=nonstopmode -halt-on-error tube_pcbf_two_pages.tex
latexmk -pdf -interaction=nonstopmode -halt-on-error manuscript.tex
latexmk -c manuscript.tex
```
