# State Estimation and Predictive Control Barrier Functions for Vehicle Collision Avoidance

The [manuscript](manuscript.tex) optimizes the steering and force
commands together with the number of active holds \(N\). The sample
period \(h\) stays fixed. The controller first minimizes one signed
scalar in metres, then takes the shortest plan that attains that
value. A negative value certifies a uniform positive gap.

## Reading guide

- Sections II and III derive deterministic error ellipsoids from a
  relative-motion observer and a three-state Riccati ego observer.
  A window observability bound and a phasor error radius below one
  provide uniform feedback margins. Projecting both ellipsoids gives
  a target velocity disk. For a fixed point ahead of a forward-rolling
  rear axle with bounded lateral slip, two scalar states per arc
  enclose body heading. Otherwise allow every heading.
- Section IV uses a common robust positively invariant tracking tube.
  At the initial node take the smaller of two upper bounds on each
  state projection. At future nodes keep the largest certified lower
  projection of target motion for each required time and direction.
  For each hold and direction keep the smallest valid upper bound
  on target footprint support over the entire hold. Two endpoint
  tests along one normal cover the hold after deducting both footprint
  supports and the acceleration allowance \(h^2 M_i/8\).
- Section V uses \(N\) active holds followed by an admissible
  continuation at node \(J=k+N\). Each fixed length gives a linear
  program under the stated polyhedral assumptions. Compare their
  optima, including immediate handoff with its entry and slew tests.
  A relaxed prefix can rule out all longer plans.
- Section VI shifts an \(N\)-hold plan to \(N-1\) holds at the same
  absolute handoff node. The shift preserves a negative bound and
  reduces a positive shortfall by a fraction \(1/N\). The next
  optimization can postpone handoff only by improving on that
  shifted value. There is no fixed handoff deadline. A nonnegative
  value gives no guarantee against contact. An optional one-hold
  replacement outside the strict certificate has no recursive guarantee.
- Appendices A through F give footprint and motion bounds, a sufficient
  zero-input continuation, observer design and initialization, the
  tracking tube, held dynamics and interpolation. The continuation
  example requires a lower bound on target speed projected along the
  terminal direction. Bounded jerk alone does not provide it. The
  turning example in Appendix A uses synthetic velocity disks. A
  finite heading forecast cannot by itself tighten the infinite
  coast bound in Appendix B. Appendix D includes a two-hold
  output-feedback construction with small sensor errors.

## Reproduce the horizon comparison

Section VI isolates the planner using exact forecasts. In SI units,
use \(h=1\), \(N=0,1,2,3\), and initial (bumper gap, closing speed)
pairs \((10,4)\), \((25,8)\) and \((4.1,4)\). Full braking maximizes
all gaps in these examples. Compute \(G_i=G_0-i d_0+i^2\) and
\(d_i=d_0-2i\). Discard lengths with \(10+d_N\notin[5,14]\) or
negative terminal bound \(s_f=G_N-2[d_N]_+\).

Start each remaining length at \(\xi=-s_f\). For every \(j<N\), set
\(c=0.25-\min(G_j,G_{j+1})\) and replace \(\xi\) by
\(\max\{\xi,c,Nc/(N-j)\}\). The smallest pairs \((\xi,N)\) are
\((-5.75,2)\), \((-6,3)\) and \((0.30,2)\). After one hold the
second case selects \((-8.75,3)\), delaying handoff by one second.
The last case illustrates how a conservative interval bound can
fail to certify a positive gap despite actual separation.

## Separate MATLAB experiment

The script uses earlier observers, a fixed handoff node, a chord
envelope and an input-tracking QP. The results below do not test the
Riccati observer, target heading arcs, the two-endpoint clearance rule
or the variable-horizon barrier.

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
