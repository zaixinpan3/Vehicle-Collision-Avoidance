# State Estimation and Predictive Control Barrier Functions for Vehicle Collision Avoidance

The [manuscript](manuscript.tex) fixes both the prediction length \(N\ge1\)
and the control period \(h\). At each decision solve one linear program
for a new feedback policy and compare its value with the stored policy.
Keep the stored policy on ties. A negative value certifies a uniform
positive gap in metres under the stated assumptions.

## Reading guide

- Sections II and III derive deterministic error ellipsoids for relative
  motion and the ego vehicle. The same forecast polynomial bounds target
  position and velocity. With a known tracked point ahead of the rear
  axle, forward rolling and bounded slip, the velocity disk yields a
  heading arc. Otherwise allow all headings.
- Section IV propagates the tracking tube. Each hold uses two endpoint
  projections on a common normal, a bound on both swept footprints and
  an acceleration allowance \(h^2M_i/8\). The endpoints may use different
  observations. The tube gain construction is in Appendix D.
- Section V collects the negatives of the \(N\) hold bounds and the
  continuation bound in \(c_0,\ldots,c_N\). The stored policy keeps its
  nominal states, feedback laws, continuation and certificates. Shift
  the numbers to \(c_1,\ldots,c_N,c_N\). The continuation covers the
  added interval and all later times. Its start time stays fixed.
- Section VI proves recursive feasibility for the controller including
  the stored policy. A new LP can be infeasible. If \(h_0<0\), the gap
  stays at least \(-h_0\). A positive shortfall decreases by at least
  a fraction \(1/N\) per feedback step, but contact remains possible.

The guarantee requires the observer, tube and continuation conditions
throughout the intervals where they are used. Appendix B gives a
sufficient zero-input continuation under a lower bound on the target
speed projected along the terminal direction. A finite jerk forecast
alone cannot supply that bound.

## Reproduce the two-step example

Use \(N=2\), \(h=1\) s, exact states and target speed 10 m/s. In SI units
let \(G\) be bumper gap, \(d\) closing speed and \(a\in[-2,0]\) ego
acceleration. Start at \(d=4\). Update \(G^+=G-d-a/2\), \(d^+=d+a\).
Require \(d_2\le0\) for a constant-speed continuation. This forces
\(a_0=a_1=-2\) and gives gaps \(G,G-3,G-4\). Subtract 0.25 m from the
smaller gap on each hold. The coast needs no such deduction.

The signed rows are \((3.25-G,4.25-G,4-G)\). For \(c_2\le0\), evaluate
\(\max\{c_0,c_1,2c_1,c_2\}\) before and after each shift.

| Initial gap (m) | Initial value (m) | After one shift (m) | After two shifts (m) |
|---:|---:|---:|---:|
| 4.1 | 0.30 | 0.15 | -0.10 |
| 10 | -5.75 | -5.75 | -6.00 |

The first case has a true minimum gap of 0.10 m. At the next decision,
a new LP still gives 0.30 m. Its second hold starts with at most 0.10 m
of gap and uses the 0.25 m deduction with weight \(1/2\). The stored
policy already covers that interval by its coast bound, giving 0.15 m.

## Separate MATLAB experiment

The script uses earlier observers, a fixed handoff node, a chord
envelope and an input-tracking QP. The results below do not test the
Riccati observer, target heading arcs, the two-endpoint clearance rule
or the fixed-horizon barrier in Section V.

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
