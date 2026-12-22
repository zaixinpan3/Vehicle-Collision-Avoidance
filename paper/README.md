# State Estimation and Predictive Control Barrier Functions for Vehicle Collision Avoidance

The [manuscript](manuscript.tex) asks how a new observation can improve a
clearance guarantee without invalidating a feasible maneuver. For the same
absolute time, axes and direction, keep the larger of two certified lower
bounds. Successive estimation ellipsoids can change shape or move apart
as the physical state evolves.

## Reading guide

- Sections II and III derive the covariant relative-motion chain and
  one dissipation identity for the relative and optional ego observers.
  Completing the square gives the injection gain from the metric. An
  offline LMI chooses the metric and separate disturbance weights to
  bound future position and velocity scaled by one control interval.
  A bounded position, heading and velocity readout preserves the radar
  bearing during straight driving even without acceleration excitation.
- Section IV constructs a fixed tracking tube. The predicted nominal
  successor and current readout each bound every initial face. Taking
  their minimum permits recentering while retaining the shifted point.
  The physical chord combines the best endpoint projections. The
  forecast-specific chords retain their own curvature corrections.
  Test the upper envelope at its endpoints and interior breakpoints.
- Sections V and VI use one absolute-time weight \(\phi(t)=[1-t/T]_+\).
  A positive clearance reserve permits an admission LP. Each online QP
  filters the actual feedback-corrected input. Dropping the first hold
  leaves the times of all surviving rows unchanged. The remaining score
  cannot increase, and the displacement collision cone enforces the hard
  clearance target from \(T\) onward.
- Section VII tests the architecture on a nonlinear bicycle model.
  Appendices A through F give the geometric bounds, terminal faces,
  initialization, tube construction, held dynamics and interpolation.

## Reproduce Section VII

Use MATLAB with Control System Toolbox and Optimization Toolbox from the
repository root. Put YALMIP and SeDuMi on the MATLAB path or under
`solver/YALMIP` and `solver/sedumi`. The paired runs use the same ten encounters, first with
exact data and then with bounded disturbances, with the ego observer off
and on. The second call doubles the readout allowances for the same data.

```matlab
addpath('scripts')
[trials,holds,tube] = verifyRetainedPcbf();
[wideTrials,wideHolds,wideTube] = verifyRetainedPcbf(2);
disp(tube.observer.relative.gain)
disp(tube.observer.ego.gain)
disp(tube.observer.relative.designRadius)
disp(1000*mean(trials{~trials.ego,{'currentRadius','handoffRadius'}}))
disp(trials(trials.trial=="lead30",:))
disp(holds(holds.trial=="crossRecover" & holds.disturbed & ~holds.ego,:))
disp([tube.correction wideTube.correction])
results = runtests('tests/retainedPcbfTest.m');
assertSuccess(results)
```

- [Configuration](../src/config/retainedPcbfConfig.m) fixes the sensor
  bounds, 10 m/s trim, operating box and eight 50 ms holds.
  `retainedMotionObserver.design(c,c.observerRates)` solves one small
  LMI problem per chain and candidate energy decay rate in inverse
  seconds. It rounds the recovered metric and disturbance weights to
  nine significant digits before verifying the LMI in physical units,
  recovering the gain and scoring the forecast rows. It caches the
  design for matching inputs. Repeat the design if the
  domain, horizon, history length or sensor limits change.
- [Simulation](../scripts/verifyRetainedPcbf.m) integrates the nonlinear
  plant and [observers](../src/estimator/retainedMotionObserver.m).
  Only sensor-derived quantities and design data enter the controller.
  A trial with zero holds failed admission. The `direct` and `egoOnly`
  columns report target projections in metres along the first normal
  before subtracting the ego and footprint bounds.
- `currentRadius` and `handoffRadius` are the relative position supports
  at admission for leads of 0 and 0.4 s, excluding future jerk and ego
  errors. The twenty histories give mean radii of 0.355 and 2.744 mm.
  The scalar comparison in Section VII gives 0.293 and 3.007 mm.
  The 3.770 mm design bound covers every lead and the scaled velocity
  rows under the stated model and six-second history. The ego design
  radius describes a translation objective. Heading accuracy still
  depends on excitation.
- [Geometry](../src/controller/predictiveSafetyGeometry.m) builds the
  fixed invariant polytope and active chord envelope.
  [The solver](../src/controller/solvePredictiveControl.m) accepts
  `"retained"` with a one-based index, the observer snapshot and readout,
  previous command, requested command and previous state. Supply the
  design and unit normals at admission. The next call uses those frozen
  settings. After the eighth hold only the neutral command remains.
- In `holds` compare `nextBound` with the following row's `shiftScore`
  within a trial. These are the same plan's scores before and after the
  new observation. The selected score can differ. A `retained` status
  identifies a verified feasible point used after an unsuccessful QP.
  Inspect `nnz(holds.status=="retained")` when comparing solver runs.

## Scope

Six of ten encounters pass admission in each mode. The ego refinement
changes no admission in these runs. At a 30 m lead, the direct projection
restores the initial range but cannot establish enough room for an entire
neutral coast if the target slows down. The fixed tube consumes 51.2% of
the steering deviation at the stated readout bounds and 87.1% when doubled.

The example uses known tire parameters, a narrow operating box, very
small synthetic measurement errors and prescribed separating normals.
It assumes straight target motion with zero sideslip and arbitrary
positive subsequent speed. The paper also derives a turning continuation.
A jerk bound alone cannot justify either continuation. Sampled clearance
checks and floating-point solves do not establish real-time capability,
formal numerical guarantees or admission frequency in traffic.

The raw `collisionAvoidanceController` interface retains its own scheduled
observer, arc forecasts and finite-horizon propagation. It is separate
from the fixed-tube experiment.

## Build

Run from the paper directory with the required LaTeX packages installed.

```bash
(cd figures && latexmk -pdf -interaction=nonstopmode -halt-on-error ego_obstacle_dynamics_v04.tex)
latexmk -pdf -interaction=nonstopmode -halt-on-error manuscript.tex
latexmk -c manuscript.tex
```
