# State Estimation and Predictive Control Barrier Functions for Vehicle Collision Avoidance

The [manuscript](manuscript.tex) studies separation at the times when
the controller issues commands. The [two-page formulation](tube_pcbf_two_pages.tex)
summarizes the tube, the node constraint and the one-step proof.

## Reading guide

- Sections II and III derive the vehicle model and the continuous observer
  bounds. The prior may cover all headings. Appendix C gives preparation
  from two GNSS endpoints and reconstructed IMU signals.
- Section IV connects a radar storage forecast to a directional bound
  on physical tracking error. A finite-horizon incremental Lyapunov
  function supplies the feedback gain and contraction for each affine
  pair. The node constraint projects initial errors jointly and adds
  the arc remainder and the directional tracking contribution.
- Section V adapts the Wabersich and Zeilinger two-stage safety filter.
  An LP minimizes tightened slacks and a QP filters the proposed input
  under each attained cap. The physical neutral transition stays hard.
- Section VI proves recursive feasibility and finite-step decay of the
  verified slack cost. The proof covers a retained policy even without
  an optimal solve. A separate floor preserves strict separation.
- Appendix A bounds the arc over the full parameter box. Appendix B
  covers neutral rolling and swept distances. Appendices C and D give
  observer synthesis and heading and velocity bounds. Appendix E derives
  the held ego enclosure. Appendix F separates numerical implementation,
  paired comparisons, regression tests and proposed experiments.

## Implementation

The [controller](../src/controller/collisionAvoidanceController.m)
replans from the current observer output. The stored policy applies feedback
in its original frame and keeps the terminal continuation. The
[motion kernel](../src/estimator/nrmmTargetParameters.m) supplies
midpoints and radii for displacement and velocity. Terminal entry checks
four robust translation rows along with range, state and input constraints.

Run `addpath('scripts'); result = compareDirectionalTubeMargins();` in
MATLAB from the repository root to reproduce the node data in Appendix F.
The [script](../scripts/compareDirectionalTubeMargins.m) holds each
nominal motion, normal and slope fixed across the five deductions. It
compares the forward propagation with an independent calculation that
pulls the clearance row back through the dynamics.

The [MATLAB tests](../tests/tubePcbfTest.m) cover both stages,
contraction, readout bounds, feedback replay, joint slew margins,
geometry and recovery. The
[Python checks](../tests/clearanceCertificateTest.py) exercise the
projection and score inequalities. Illustrative terminal bounds in tests
do not validate neutral coasting for a particular vehicle. Contact between
control nodes remains possible. Vehicle-level evaluation is pending.

## Build

Run from the paper directory with the required LaTeX packages installed.

```bash
(cd figures && latexmk -pdf -interaction=nonstopmode -halt-on-error ego_obstacle_dynamics_v04.tex)
latexmk -pdf -interaction=nonstopmode -halt-on-error tube_pcbf_two_pages.tex
latexmk -pdf -interaction=nonstopmode -halt-on-error manuscript.tex
latexmk -c manuscript.tex
```
