# State Estimation and Predictive Control Barrier Functions for Vehicle Collision Avoidance

The [manuscript](manuscript.tex) derives conditional clearance for
rotating vehicle footprints throughout each control hold.

## Reading guide

- Sections II and III derive the vehicle model and the continuous observer
  bounds. The prior may cover all headings. Appendix C gives preparation
  from two GNSS endpoints and reconstructed IMU signals.
- Section IV couples the radar storage forecast to the physical
  tracking response. A joint support bounds future radar readouts.
  Projecting both endpoints onto a common normal and bounding corner
  accelerations gives the interval certificate.
- Section V minimizes the remaining shortfall profile at admission.
  Later projections inherit each shifted cap. Entry into neutral
  rolling and swept clearance after transfer remain hard constraints.
- Section VI proves recursive feasibility, a bound on cumulative
  shortfall and recovery within the initial profile's positive length.
- Appendix A bounds the arc over the full parameter box. Appendix B
  covers neutral rolling and swept distances. Appendices C and D give
  observer synthesis and heading and velocity bounds. Appendix E derives
  the held ego enclosure. Appendix F gives the certificate construction, radar
  reconstruction, a geometric counterexample and the evaluation plan.

## Implementation

The [controller](../src/controller/collisionAvoidanceController.m)
replans from the current observer output. The stored policy applies feedback
in its original frame and keeps the terminal continuation. The
[motion kernel](../src/estimator/nrmmTargetParameters.m) supplies
midpoints and radii for displacement and velocity. Terminal entry checks
four robust translation rows along with range, state and input constraints.

From the repository root, use `addpath('scripts')` in MATLAB.
Run [compareDirectionalTubeMargins](../scripts/compareDirectionalTubeMargins.m)
for a paired comparison of left endpoint deductions, including the
independent and joint radar bounds. Run
[verifyIntervalPolicies](../scripts/verifyIntervalPolicies.m) with
`false` and `true` for forced fallback and repeated replanning.

The [MATLAB tests](../tests/tubePcbfTest.m) cover contraction, readout
bounds, profile inheritance, feedback replay, joint slew margins and
terminal clearance. The [Python tests](../tests/clearanceCertificateTest.py)
check the geometry and profile inequalities independently. Illustrative
terminal contracts require physical validation.

## Synthetic checks

The default replay uses 12 straight or turning cases and seven close
crossings. Each run checks 236 holds of 50 ms with 30,848 RK4
substeps. Sixteen initial policies certify the design clearance.
The other three certify positive gaps and recover the full margin
after 4, 7 and 7 holds. The active policies use the retained suffix
through those positive-shortfall periods even with replanning enabled.
The symmetric correction ranges from 3.056 to 5.199 mm. In the
separate comparison of 132 left endpoint rows, preserving the radar
correlation reduces the deduction by at most 0.016 mm.

These cases use synthetic sensing, longitudinal ego speeds above
4 m/s and illustrative swept envelopes. They do not measure
population admission rates or guarantee physical coasting behavior,
real-time performance or numerical enclosure. The paper uses the
dynamic bicycle and modified Fiala law throughout. The separate
low-speed simulation extension is outside this analysis.

## Build

Run from the paper directory with the required LaTeX packages installed.

```bash
(cd figures && latexmk -pdf -interaction=nonstopmode -halt-on-error ego_obstacle_dynamics_v04.tex)
latexmk -pdf -interaction=nonstopmode -halt-on-error manuscript.tex
latexmk -c manuscript.tex
```
