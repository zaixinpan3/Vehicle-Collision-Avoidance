# State Estimation and Predictive Control Barrier Functions for Vehicle Collision Avoidance

The [manuscript](manuscript.tex) asks how a new observation can improve a
clearance guarantee without invalidating a feasible maneuver. Each
remaining hold stores the two endpoints of the pointwise greatest
affine lower bound that preserves the selected plan's minimum
clearance. An affine envelope survives unchanged. For an envelope
with a corner, Section IV-E gives the exact loss for a different plan.

## Reading guide

- Sections II and III derive the covariant relative-motion chain and
  one dissipation identity for both observers. An offline LMI shapes
  the relative observer. The longest position row suffices for horizons
  of at least two holds. A one-hold design also uses scaled velocity.
  For the ego vehicle, GNSS position and IMU readings give an exact
  linear time-varying model of position, inertial velocity and heading.
  A three-state Riccati observer propagates their joint error ellipsoid.
  Its scalar level is bounded for any admissible history. Appendix C
  uses a window observability condition to bound the matrix for feedback.
  The heading phasor error must be smaller than one for the angle bound.
- Section IV constructs a fixed tracking tube. The predicted nominal
  successor and current estimate each bound every initial face. Taking
  their minimum permits recentering while retaining the shifted point.
  Each target forecast projects the joint ego error onto a single row.
  For clearance, the two interpolation bounds from the current forecast
  share endpoints. Keep the smaller loss and compare the resulting line
  with the saved line. Test both endpoints and at most one crossing.
  After selecting a plan, clip its projected ego chord slope to the
  range of slopes active inside the hold. Draw the line through the
  envelope at any minimizing knot. No additional optimization is needed.
  Sensing and terminal constraints retain their own projection maxima.
- Section V defines the autonomous controller. With at most \(j\)
  active holds, \(V^{[j]}\) is the largest signed clearance certified
  over all holds and the entire zero-input continuation. One LP selects
  a length and feedback plan. Decode one positive-weight block. Execute
  its first command or start the coast for length zero. Input and slew
  limits use the known first command and boxes for future commands.
  For immediate coasting with a straight target, a second zero-length
  block cancels the common position and uses one heading for relative
  position and longitudinal speed. A Schur complement retains the
  velocity and heading correlation. Both blocks require the same entry
  and slew checks.
- Section VI proves that a retained plan needs one fewer active hold
  without losing certified clearance. The positive domains
  \(\mathcal D_j=\{V^{[j]}>0\}\) are nested. The largest captures all
  feasible initial information states for the prescribed certificates.
  Using \(j_k=\bar N-k\) retains the full initial range of lengths and
  guarantees entry into the invariant zero-input set by step \(\bar N\).
  The initial optimal clearance is a uniform lower bound. A rolling
  limit alone guarantees no handoff deadline.
- Appendices A through F give the geometric bounds, terminal faces,
  initialization and Riccati bounds, tube construction, held dynamics
  and interpolation.

## Separate MATLAB experiment

The existing MATLAB script tests earlier observers, a fixed tube and retained
clearance certificates with a fixed handoff node. Its input-tracking
QP is a separate experiment. These runs do not evaluate the autonomous
LP, its recovery guarantee or the Riccati ego observer. The script
retains the earlier forecast row lists and full chord envelope. It does
not test the one-line update or the additional immediate-coast certificate.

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
