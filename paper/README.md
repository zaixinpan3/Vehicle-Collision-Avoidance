# State Estimation and Predictive Control Barrier Functions for Vehicle Collision Avoidance

The [manuscript](manuscript.tex) studies separation at the times when
the controller issues commands. The [two-page formulation](tube_pcbf_two_pages.tex)
summarizes the tube, the node constraint and the one-step proof.

## Reading guide

- Sections II and III derive the vehicle model and the continuous observer
  bounds. The prior may cover all headings. Appendix C gives preparation
  from two GNSS endpoints and reconstructed IMU signals.
- Section IV separates the target arc from the ego acceleration integral.
  One initial ellipsoid and one ego tube yield an affine gap per node.
- Section V uses one peak LP and verifies commands independently. Tracking
  can break ties among verified plans.
- Section VI proves recursive feasibility, strict decrease of positive
  scores and geometric decay. The score uses the remaining number of holds
  times the peak plus a penalty when separation is uncertified.
- Appendix A bounds the arc over the full parameter box. Appendix B
  covers neutral rolling and swept distances. Appendices C and D give
  observer synthesis and heading and velocity bounds. Appendix E derives
  the held ego enclosure. Appendix F separates numerical implementation,
  regression tests and proposed experiments.

## Implementation

The [controller](../src/controller/collisionAvoidanceController.m)
replans from the current observer output. The stored command suffix
keeps the original frame, uncertainties and terminal continuation. The
[motion kernel](../src/estimator/nrmmTargetParameters.m) supplies a
midpoint and a uniform error radius. Terminal entry checks four robust
translation rows along with range, state and input constraints.

The [MATLAB tests](../tests/tubePcbfTest.m) cover the LP, suffix replay,
geometry, recovery and rejection of obsolete contracts. The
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
