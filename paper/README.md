# State Estimation and Predictive Control Barrier Functions for Vehicle Collision Avoidance

The [manuscript](manuscript.tex) studies a fixed-horizon predictive control
barrier function (PCBF) under partial observation. At each update, minimize
one nonnegative slack \(\xi\) with stage weights \(1-j/N\). The policy must
satisfy the hard constraints and place **every** terminal information state
in \(\mathcal Z_f\). The terminal test has no slack.

## Reading guide

- Sections II and III bound relative motion and ego velocity. The ego
  observer propagates its Riccati matrix forward to the current sample.
  A velocity disk restricts target heading under a tracked-point geometry
  and a rear-slip bound. Otherwise all headings are allowed.
- Section IV fixes axes at the start of a plan and subtracts the ego
  displacement at constant initial velocity. The initial velocity cancels
  from the relative position forecast. It still affects the tire model,
  speed limits and target heading. IMU integration from zero supplies the
  subsequent displacement, velocity and angle increments.
- For each fresh maneuver the tracking Riccati recursion runs backward
  over the prescribed hold models. A joint state and input energy identity
  gives one forward radius per sample. Direct projection of the last
  transition bounds each required row before re-enclosing the error in
  an ellipsoid. The same rule covers position, velocity, input and mixed
  constraints. Two endpoint projections, swept footprints and an
  acceleration allowance certify the gap over the whole hold.
- Section V assumes an admissible terminal policy that meets the stage
  requirement without slack and preserves its information set for every
  successor. The information state includes the previous input, so slew
  into the terminal law is part of admissibility.
- Section VI proves recursive feasibility and
  \(h_{k+1}\le (1-1/N)h_k\). The zero set is robustly invariant.
  If \(h_0<d_{\rm s}\) the gap is at least \(d_{\rm s}-h_0>0\).
  Decay from larger initial values alone cannot exclude contact.
- Section VII verifies the terminal assumption for zero input using
  the vehicle bounds in Appendix B. This example requires a future
  target motion condition. A finite jerk forecast alone cannot provide it.
- Section VIII gives a fixed-gain counterexample, a nonnested observation
  example, a turning footprint and a two-hold nonlinear bicycle calculation.
  Appendix D explains the tracking norms. Appendix E supplies the
  intersample enclosures and the bicycle parameters.

## Why the stored policy matters

With fixed hold data and polyhedral entry tests the controller solves
one LP for a new policy. It compares the result with the stored value
\(\max_{j<N}[c_{j|k}]_+/(1-j/N)\), favoring the stored policy on ties.
After a step, drop the executed law and row, append the terminal law
and append zero. The suffix keeps its original axes, elapsed time, IMU
integrals, nominal states, gains, metrics, radii and projected bounds.
Starting new integrals or redesigning its gains at a later terminal node
could change the commands. A fresh plan starts its own integrals. This
distinction preserves the stored policy even if the new LP is infeasible.

Continuity is a separate question. In feedback operation the stored
value must be no larger than the new value at points where new policies
can disappear, provided both values are continuous on their domains
and the new feasible domain is relatively closed. Section VI also gives
an optional conservative modification when this boundary condition fails.
It can shrink the zero set. The continuity result concerns the information
coordinates in the paper. Continuity of sensor preprocessing requires
its own justification.

## Reproduce the tracking and braking examples

From the repository root, run the [calculation](../scripts/verifyRiccatiTracking.m)
with its [SI settings](../src/config/riccatiTrackingConfig.m). The
[tests](../tests/riccatiTrackingTest.m) require MATLAB and Optimization Toolbox.

```matlab
addpath('src/config','src/controller','scripts')
[region,replay,models] = verifyRiccatiTracking();
disp(region)
disp([min(replay{:,:}); max(replay{:,:})])
results = runtests('tests/riccatiTrackingTest.m');
assertSuccess(results)
```

The script uses the gain and metric from
`predictiveSafetyGeometry.incrementalFeedback`. Its third return value
measures state contraction alone. The joint identity also charges input
effort, so the script computes the largest generalized eigenvalue of
\((P_i-Q_i,P_i)\) for the squared rate. At the first node the measured
state equals the nominal state and the correction vanishes. At the next
node the feedback law uses the original IMU integrals.

For the fixed-gain double integrator of Section VIII-A, the ellipsoid
inflates the exact readout-box margin by \(2/\sqrt{2-c}\). The last
transition preserves the exact margin for that example. In general
it gives an upper bound over independent outer sets, even if the
physical errors are correlated. No common tracking metric is needed.
The backward recursion does not establish uniform incremental stability
of the nonlinear bicycle.

Section VIII-D uses two 30 ms holds, an initial ego velocity disk of
radius 0.01 m/s centered at 6 m/s along the real axis, and a target traveling at \(6-d\)
m/s along that axis. The initial position disk has radius 0.02 m and
center \(5+G\) m. The 5 m allowance covers both footprints. With identical
models, gains, radii and terminal tests, the two projections give the
following bounds. Values are rounded for display.

| Quantity | Ellipsoid | Last transition |
|---|---:|---:|
| Final longitudinal position margin (m) | 0.072534 | 0.029909 |
| Final longitudinal velocity margin (m/s) | 0.241779 | 0.113957 |
| Second steering correction bound (rad) | 0.002369 | 0.002195 |
| Second force-ratio correction bound | 0.020991 | 0.007439 |
| Gap intercept \(G_*\) (m) | 0.454290 | 0.411606 |
| Maximum nominal closing speed \(d_{\max}\) (m/s) | 0.131677 | 0.262094 |

On \(0\le G\le1\) m and \(0\le d\le0.30\) m/s, the LP gives zero slack
exactly for \(G\ge G_*+0.06d\) and \(d\le d_{\max}\). Use the unrounded
values in `region`. Both terminal rows favor the most negative admissible
nominal force ratios. The script evaluates this solution analytically.
The tests check the result with independent LPs at eight speeds.

At \(G=0.43\) m and \(d=0.20\) m/s the direct bound admits the maneuver.
The 32 RK4 runs (1 ms steps) integrate the full Fiala bicycle and IMU
increments at the lower initial position bound, combining both gyro
signs with four axial velocity errors and four axial acceleration errors.
Front tire saturation occurs in each run. Peak changes, rounded up,
are 0.09033 rad in steering and 0.54215 in force ratio, including entry
into the zero command. The minimum sampled projected gap exceeds
0.4077 m. These finite runs check the calculation. The analytical
enclosures in the paper cover the continuous holds. The settings are
synthetic, with zero road load and a fixed target course and speed.
The experiment has no real-time, road-test or complete sensing claim.
It does not modify the runtime controller.

## Reproduce the nonnested observation example

Use \(N=2\), \(h=1\) s, \(d_{\rm s}=0.10\) m, target speed 10 m/s, ego
speed 14 m/s and ego acceleration in \([-2,0]\) m/s². The same target
position offset lies in \([0,0.40]\) m at the first observation and
\([-0.15,0.05]\) m at the second. The true offset is zero. The second
interval is narrower but its lower bound is weaker. Intersecting the two
reports recovers the stronger lower bound because
both refer to the same constant offset. The stored plan also keeps its
terminal continuation.

In SI units the gap and closing speed obey \(G^+=G-d-a/2\), \(d^+=d+a\).
Subtract 0.25 m from the smaller endpoint gap of each active hold.
Coasting requires \(G_2\ge0.10\) and \(d_2\le0\) at entry. Full braking
is necessary on both initial holds. For \(G\ge4.10\), the initial
value is \(2[4.35-G]_+\) and the shifted value is \([4.35-G]_+\).
All table entries are in metres.

| Initial gap | Initial value | New LP at 1 s, latest only | New LP at 1 s, intersection | Selected at 1 s | Selected at 2 s |
|---:|---:|---:|---:|---:|---:|
| 4.10 | 0.50 | 0.80 | 0.50 | 0.25 | 0 |
| 4.20 | 0.30 | 0.60 | 0.30 | 0.15 | 0 |
| 4.40 | 0 | 0.20 | 0 | 0 | 0 |

Run the [independent manuscript checks](../tests/fixedHorizonPcbfTest.m)
from the repository root with MATLAB and Optimization Toolbox. They check
the table, infeasible terminal entry, \(N=1\), a signed grid of stage
shortfalls and the continuity counterexample.

```matlab
results = runtests('tests/fixedHorizonPcbfTest.m');
assertSuccess(results)
```

## Separate MATLAB experiment

The script uses earlier observers, a fixed handoff node, a chord
envelope and an input-tracking QP. The results below do not test the
Riccati observer, target heading arcs, the IMU increment feedback, the tracking
Riccati recursion or the barrier in Section V.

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
positive subsequent speed. Sampled clearance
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
