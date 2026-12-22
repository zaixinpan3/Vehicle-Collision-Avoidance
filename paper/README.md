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
- Section V selects a horizon and one feedback plan in a single
  convex QP per active sample. At admission it minimizes command
  deviation per metre of strictly positive certified clearance.
  The decoded plan fixes \(b_{\rm keep}=m_0 B^0/(2m_0-\min\{m_0,2\})\)
  using the chosen length \(m_0\) and clearance \(B^0\). Its predicted
  cost initializes the budget.
  Subsequent samples minimize the current weighted command correction
  within both limits. A largest weight selects an optimal length even
  if several lengths pass the request at zero cost. Apply one plan only.
- Section VI proves that shifting preserves the clearance bound and
  removes at least one hold plus its realized intervention from the
  predicted cost. The budget charges the largest component correction
  as a fraction of its actuator range. The same actuator margins bound
  corrections for any future requests clipped to those ranges.
  For admission length \(m_0\), handoff index \(K_{\rm f}\) and
  realized fractions \(\ell_k\), this gives
  \(K_{\rm f}+\sum_{k=1}^{K_{\rm f}-1}\ell_k\le 2m_0-1\).
  Include the first correction when comparing with the initial
  budget. The half-range lower bound on each future worst-case
  intervention gives \(K_{\rm f}\le\max\{1,2m_0-2\}\). Clearance
  remains above half the initial certificate.
- Appendices A through F give the geometric bounds, terminal faces,
  initialization, tube construction, held dynamics and interpolation.

## Separate MATLAB experiment

The MATLAB script uses one fixed handoff node and minimizes command
correction per metre of clearance at each sample. It tests the
retained certificates with a shrinking horizon. The variable-horizon
selection, subsequent minimum-intervention objective and cumulative
budget in Sections V and VI are outside this experiment.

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
disp(holds(holds.trial=="crossMiddle" & holds.disturbed & ~holds.ego,:))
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
  settings. The QP uses the first applied input as a coordinate and
  recovers the corresponding nominal input by the feedback law.
  After the eighth hold only the neutral command remains.
- In `holds` compare `tailClearance` with the following row's
  `shiftClearance` within a trial. Both describe the same remaining
  plan in metres. The new data may raise its lower bound. The selected
  plan's `clearance` can be smaller and must remain strictly positive.
  On the last hold `tailClearance` covers the entire neutral coast.
- `qpFlag` records the solver exit flag. If a solution is unavailable,
  `verifiedSeed` at admission and `retained` at later nodes identify a
  complete plan checked against the current rows. The tolerance on
  operating constraints never relaxes the sign check on clearance.

## Scope

Eight of ten encounters pass admission in each mode. At the original
allowances the minimum plan certificate was 4.59 mm across 256 holds.
The minimum sampled gap was 22.03 mm. All 224 shifts remained feasible.
With doubled allowances all 256 solves again returned verified plans.
The smallest certificate was 4.13 mm. The ego refinement changes no
admission in these runs. At a 30 m lead, the direct projection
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
