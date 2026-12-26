# PCBF experiment notes

These checks accompany the [manuscript](../paper/manuscript.tex).
Each section states the model and certificate used in its calculation.
The online controller is independent of the observer and tracking checks.

## Verify the observer and joint tube

Run from the repository root with MATLAB, Optimization Toolbox,
YALMIP and SeDuMi. Adjust the solver paths if installed elsewhere.

The [ego schedule](./egoLmiSchedule.m) evaluates the closed form using
the current information matrix, level, IMU error bounds and rate limits.
The [observer tests](../tests/egoLmiObserverTest.m) check the objective
against a real representation of the complex semidefinite program. They
also test missing channels and integrate the error and information flows
with and without acceleration. The closed form itself needs no solver.

The [body velocity disk](./egoBodyVelocityDisk.m) accepts the estimated
inertial velocity in m/s, the unnormalized complex heading estimate and
the velocity and heading block of the scaled shape. For the ego state
ordered as position, inertial velocity and phasor, use

```matlab
shape = level*(metric\eye(3));
[centerMps,radiusMps,tBracket] = egoBodyVelocityDisk(cHatMps,qHat,shape(2:3,2:3));
```

The calculation uses the unit modulus of the true phasor. It bisects
in \(t=1-x\) to retain small angular differences. A Cholesky factor in
heading and velocity order supplies the conditional radius. The final
allowance includes the shift from the ideal center to the bracket midpoint.
An empty heading intersection raises an error. With zero level the
heading estimate must be unit length.

The [tests](../tests/egoBodyVelocityDiskTest.m) cover full and tangent
heading sets, zero level, a narrow arc and an analytic interior optimum.
They check 401 conditional disks per ellipsoid for 150 complex inputs
and test both diameter endpoints against the original joint energy.
These are floating-point checks. Formal enclosure needs a verified
bracket, outward rounding and an allowance for numerical center error.
The guarantee of a minimum radius concerns the stated ellipsoid and unit
heading. Additional physical constraints may restrict the set further.

The [algebraic heading calculation](./pcbfTargetHeading.m) uses the target
model in Sharma et al. (2026), equations (2), (17) and (59). At the same
sample, supply the ego body velocity disk in m/s, relative velocity in m/s,
target inertial acceleration in m/s², the scaled relative observer shape
\(\Sigma_k\) in the order \((\rho,s,a_C)\), and the target center of mass
to rear axle distance in metres. The vectors use ego axes. Use inertial
acceleration in these axes, including the rotation term. Inputs 7 and 8
are the optional ego phasor estimate and its error radius. Use 0 and 1
to omit the inertial heading when specifying further inputs.

For velocity center \(Z\) and acceleration center \(A\), the complex
ratio \(\lambda=A/Z\) cancels the center in \(a_C-\lambda w\).
The ellipsoid projection and ego velocity disk give a residual radius
\(r_\lambda\) in m/s². With reciprocal speed \(t\), the curvature
interval has endpoints \(t\,\mathrm{Im}(\lambda)\pm r_\lambda t^2\).
The routine evaluates both extreme speeds using the dimensionless
scale \(|Z|t\) and intersects the resulting hull with the cross product
interval. Both expressions use the same residual radius. A disk
containing zero yields a full angular bound. Inconsistent forward
sideslip data raise an error.

The optional last two inputs are `rearSlipBoundMps` and
`sideslipRateBoundRadps`. Their defaults are zero. With positive
bounds the routine widens the sine interval before clipping to
\([-1,1]\) and taking the inverse sine. Use the same bounds and
rear axle distance in the hold calculation. These routines use
floating-point arithmetic without directed rounding.

The [tests](../tests/pcbfTargetHeadingTest.m) use constant tangential
acceleration and constant sideslip. They check both signs of turning,
straight motion, braking, changes in ego yaw and angle wrapping. Centered
differences of target velocity check the acceleration and jerk identities.
Another 512 draws combine correlated errors from the relative ellipsoid
with ego velocity and phasor errors.
These double-precision tests use synthetic observations. They do not
validate the model parameters or bound errors in actual radar data.

## Target rectangle during active feedback

The [geometry routine](./pcbfTargetHold.m) takes a unit direction,
two complex velocity centers in admission axes, two velocity error
radii in m/s, and the admission sideslip interval in rad.
Inputs 6 and 7 bound the negative projected ego acceleration and
the target center acceleration magnitude in m/s². It computes the
maximum acceleration scale, the savings at the two ends of the hold
and the change in the interpolation coefficient. The last two
quantities are in metres. An empty interval argument selects the
disk when the sideslip hypothesis is unavailable. Inconsistent data
must be resolved separately.

For the bounded deviations of Appendix A, pass the time from admission
to the hold start in seconds followed by the same two deviation bounds
used for heading. Pass the original admission interval on every hold.
The routine grows each endpoint interval separately. The interval at
the later endpoint covers the hold for (56). An upper speed bound in
m/s is the first disk's maximum speed plus the hold length times the
target acceleration bound. The two added terms in the interpolation
coefficient account for sideslip rate and rear lateral speed. No
derivative of rear lateral velocity is needed. The acceleration and
jerk bounds for the center must remain valid under the deviations.

The [solver](./solvePcbfSuffix.m) indexes these quantities by physical
hold. Its baseline support includes the disk, so the [cone](./pcbfHoldCone.m)
adds the savings to the endpoint margins. If neither bound dominates,
one scalar mixes both margins and their acceleration allowances.
The [clearance evaluator](./pcbfHoldClearance.m) minimizes the upper
envelope using endpoints, stationary points and crossings. The
interpolation loss is measured from the lower of the two adjusted
endpoints. The terminal row always uses the disk.

The replay configuration preserves the disk baseline used for the
measurements below. With a constant sideslip model certified through
handoff, set `c.constantSideslipCertified = true` before calling
`verifyInnovationTube(c)`. The straight replay uses zero acceleration
and jerk for the target center, so its acceleration increment is zero.
A turning target requires its own velocity forecasts, jerk bound,
center acceleration bound and compatible continuation assumptions.
The recorded baseline results do not evaluate that extension.

## Disk baseline

Run the [joint check](./verifyInnovationTube.m) with its
[parameters](../src/config/innovationTubeConfig.m) from the repository root.

```matlab
addpath('src/config','src/controller','scripts')
addpath(genpath('solver/YALMIP'),genpath('solver/sedumi'))
report = verifyInnovationTube();
disp(report.checks)
disp(report.heading)
results = runtests({'tests/egoLmiObserverTest.m','tests/innovationTubeTest.m', ...
    'tests/pcbfCertificateTest.m','tests/conditionalPcbfTest.m', ...
    'tests/innovationPathTest.m','tests/pcbfHoldTest.m', ...
    'tests/pcbfTargetHeadingTest.m','tests/pcbfTargetDiskTest.m', ...
    'tests/pcbfCollisionBodyTest.m','tests/jointSynthesisTest.m', ...
    'tests/deadlinePcbfTest.m','tests/directionalCertificateTest.m'});
assertSuccess(results)
```

The [solver](./solvePcbfSuffix.m) takes the remaining stages, the
current corrected measurement, the observer level and the previous
command. It uses [geometric weights](./pcbfSlackWeights.m) starting
at one on the current hold. The decay factor `c.slackFactor` is fixed
at admission. For the two-hold case the weights are first \((1,1/2)\)
and then \((1)\). The [conditional tests](../tests/conditionalPcbfTest.m)
also compare geometric and linear weights over longer horizons.

Both holds last 10 ms. The symmetric nonlinear Fiala vehicle initially
travels at 6 m/s up to a 0.01 m/s error. The target travels straight at
6.5 m/s. The nominal initial range is 5.10 m. Position and velocity
errors share the initial relative observer level. The run assumes a
covered ego velocity disk. The separate ego tests check its observer.

The [gain design](./designJointTube.m) minimizes the normalized trace
of each successor shape and input correction. The backward pass uses
the fixed row weights. The forward pass includes the same additive
reserve as the SDP. Check the full LMI in physical coordinates for
each recovered gain. The maneuver
solver takes the square root of the joint storage bound as its conic
variable. The first nominal center is free. Substituting the later
centers removes redundant dynamics equalities. The solver checks the command
boxes, slew, sensing rows, both clearance endpoints and terminal
separation. The physical acceleration and yaw acceleration bounds
cover the operating domain and terminal energy for every allowed
command over the two holds. The synthetic target measures 4.6 m by
1.8 m and is tracked at its center. The resulting 2.469818 m radius
is fixed on both holds and throughout the coast. With ego yaw bounded
by 0.018 rad on the holds and 0.15 rad on the coast, the two forward
supports are 4.785644 m and 4.878486 m. The baseline keeps the larger
allowances of 5 m and 4.93 m. The target speed covers the maximum entry
energy speed.

Two RK4 replays reverse the signs of the velocity, radar and inertial
errors. Each integrates the nonlinear vehicle, the rotating relative
observer, IMU increments, the innovation energy and the correction
response. `identityError` checks the sampled tracking equation.
The observer, tracking and joint reserves measure slack in their
respective dissipation inequalities. At every update after the
first, `shiftReserve` checks the old center against the new measurement.
The replay retains the old plan for independent checks. Each decision
uses a single SOCP without the old plan as input. `tailBoundM` is the
maximum of zero and the previous plan's remaining shortfalls divided
by the new weights. It bounds the new optimum from above. At handoff,
`report.handoff` gives the time, projected clearance reserve and ego
energy speed for each history.

The [handoff tests](../tests/deadlinePcbfTest.m) also split the original
two holds into four 5 ms holds with a fixed decay factor of 0.75.
The histories share their first decision. Profiling `verifyInnovationTube`
with this configuration gave seven calls each to `solvePcbfSuffix` and
`optimize`. The largest ratio of consecutive optimal slacks was 0.712.
Both histories reached handoff at 20 ms with at least 45.5 mm of reserve.
Separate tests check a single hold, infeasible terminal entry and convexity
of both the innovation budget and optimal slack in the stated parameters.

The current rows use the transported observer. At every future node
the [projection](./innovationPathProjection.m) carries the current
tracking error through the feedback matrices and sums the supports
of the residuals along the resulting rows. The [allocation](./innovationPathBudget.m)
keeps every prefix budget and combines the last innovation with the
observer error. It compares block ratios in logarithms to avoid
forming inverse powers of the decay. These calculations precede the
control solve. The terminal row and both adjacent holds use the same
prediction at a shared node.

For each active hold the [cone](./pcbfHoldCone.m) enforces the quadratic
lower bound with the same weighted slack at both endpoints. After the
solve the [closed form](./pcbfHoldClearance.m) independently evaluates
the minimum. In `report.first`, `projectionM` contains the common-axis
node bounds, `interpolationLossM` gives the deduction per hold and
`clearanceM` includes that deduction and the swept footprint. The solver
checks the optimal slack against the maximum weighted shortfall. The terminal
entry condition stays hard.

The [hold tests](../tests/pcbfHoldTest.m) compare 10,000 endpoint pairs
with the minimizing time of the quadratic and check symmetry, improvement
over the uniform deduction and monotonicity under a shift. Six independent
slack minimizations cover zero curvature, an interior minimum, a midpoint,
a boundary minimum, a tangency and a strictly feasible hold.

In `report.first`, columns of `pathCenter`, `pathLoss` and `tubeGain`
correspond to future nodes. The first two rows are in metres and
the last two in metres per second. `tubeGain` compares with the tube
at the same nominal decisions and radii. In `report.checks` the position
and speed gains compare the first prediction with that tube, and the
reserves compare it with the next observer bound. `shiftPositionGainM`
and `shiftSpeedGainMps` compare each old future forecast with the one
conditioned on the executed hold, keeping the nominal suffix fixed
before reoptimization. Each comparison uses the worse sign on each
axis. The common gyro allowance cancels.

The [path tests](../tests/innovationPathTest.m) solve the original
scalar constraints independently as Lorentz cones for six horizons
from 2 to 12 holds. They also exercise zero supply, late arrivals,
repeated merges and a 2,000-hold discount, then check both signs of
16 rows at every prefix of a 12-hold linear trajectory. The allocation
is exact for the relaxed energy and residual sets in real arithmetic.
The physical model can correlate the innovations and residuals.

The [certificate tests](../tests/pcbfCertificateTest.m) compare the
direct support and ellipsoid coefficients over 10,000 directions
on each hold. They also integrate the correction kernel for 500
synthetic innovations with known discounted energy at zero measured
yaw. The tests also check both sensing signs and terminal entry.

These are floating-point checks on a short synthetic maneuver.
They do not establish performance in traffic or validate a complete
sensing pipeline. The manuscript contains the theoretical conditions.

## Check the collision body

The [disk tests](../tests/pcbfTargetDiskTest.m) run independently of
the online controller. Both covers use the respective centers of mass.
The [combined support](./pcbfDiskSupport.m) takes the ego yaw interval
in radians and vehicle dimensions in metres. Half the diagonal of the
target rectangle gives \(R_C\). For each
unit direction \(n\), the [footprint routine](./pcbfFootprintSupport.m)
maximizes over the ego corners and yaw interval. Adding \(R_C n\) to
the maximizing point gives a support point for the body difference.
The observer uncertainty enters through the position sets alone.

Pass this point to the [hold support](./pcbfCollisionSupport.m) with
both endpoint points along \(-n\) and the relative acceleration
point along \(n\). The routine returns the support in metres, the point
attaining it and the fraction of the hold at which it is attained.
The [geometry tests](../tests/pcbfCollisionBodyTest.m) compare its
negative with the [quadratic minimum](./pcbfHoldClearance.m)
in 2,048 directions. They also check a closest normal analytically and
use 256 directions to compare the shared quadratic budget with the
conditioned predictions from the joint design.

These are floating-point checks of the stated set operations. The
independent endpoint and ego yaw sets may admit combinations that no
single physical trajectory realizes. A support point of this cover need
not come from a realizable trajectory.

## Compare gain synthesis and verify handoff

Run the [comparison](./verifyPcbfSynthesis.m) with the paths above.

```matlab
audit = verifyPcbfSynthesis();
disp([audit.direct.objective,audit.direct.lowerBound,audit.reference.objective])
disp([audit.riccatiS,audit.sdpS,audit.terminalReserveM])
disp(audit.checks)
disp(audit.handoff)
disp(audit.disk.domain)
disp(audit.disk.first.slackM)
disp(audit.disk.handoff)
```

The default vehicle has mass 1650 kg, unequal axle distances, tire
friction 0.85 and passive road load. The sensing errors, command boxes,
10 ms holds and straight target remain synthetic. The initial range
estimate is 5.27 m. Both calculations use the continuous
Fiala model in the paper. The independent controller blends models
at low speed.

Both gain solvers use a fixed initial shape, a normalized additive
reserve of \(10^{-5}I\) and eigenvalue limits \([10^{-6},50]\).
These limits are design choices. The SDP uses a shared input block
\(T\succeq Y\Xi^{-1}Y^\top\) in the weighted trace. Setting it tight
recovers the minimum row cost for fixed gains and shapes. The
[tests](../tests/jointSynthesisTest.m) cover mixed state and input
rows, a rank-deficient input map, an active shape floor and a singular
input cost block. The two reported synthesis times are medians after
warmup over 100 direct calls and five SDP calls, including YALMIP
assembly for the latter.

The first call covers two holds. At the second decision each history
has one hold left. The optimal slack drops from 34.219 mm to 15.584 mm
and 13.931 mm respectively. Each is below the shifted bound of 17.110 mm.
`gapAboveBoundM` compares sampled separation along the fixed direction
with the plan guarantee. `terminalReserveM` measures slack in the
initial terminal projection row. Neither measures exact worst-case
distance or establishes a real-time guarantee.

In the two-hold check the direct cost was 57.10830365 and the SDP
cost was 57.10830359. The normalized shape eigenvalues ranged from
0.01 to 24.005. At 5.27 m the initial optimal slack was 34.219 mm and
the terminal row had 23.79 mm of reserve. With the same data and the
uniform interpolation deduction, commit `e60e811` gave 34.464 mm of
slack. The new plan deducts 0.03976 mm on the first hold and zero on
the second. The uniform deduction was 0.122625 mm per hold. The second
hold has weight one half. The change in optimal slack is specific to
these inputs. Across the four holds at this range the sampled directional
gaps exceeded the plan bounds by 15.05 to 40.22 mm.

The additional disk check repeats the 5.27 m case with the same motion,
observer and input data. The 4.8 m by 1.9 m target has a centered track
and radius 2.581182 m. Using the ego yaw bounds replaces the fixed
allowances of 5.17 m and 5.13 m by 4.997892 m and 5.096199 m. The initial
slack is zero to \(10^{-7}\) m.
The improvement comes from tightening the ego supports. Both calculations
already cover arbitrary target orientation. For a target with known axes,
the disk adds 0.181182 m longitudinally and 1.631182 m laterally relative
to the centered target rectangle.

## Check conditional terminal entry

Run the [entry check](./verifyTerminalEntry.m) with the repository's
default vehicle, tire and road load parameters.

```matlab
addpath('src/config','src/controller','scripts')
entry = verifyTerminalEntry();
disp(entry.conditions)
disp(entry.stationary)
```

The check uses the paper's continuous Fiala model for all positive
longitudinal speeds. The runtime has a separate low-speed model.
The tests assume a previous command of zero, the default ego rectangle,
a 2.581182 m target disk, a 0.1 m clearance requirement and absolute
entry yaw at most 0.01 rad. The tire secants give a lower bound on
transverse decay.

The two rows of `conditions` use 6 m projected separation, longitudinal
speed within 0.05 m/s of 15 m/s and transverse energy speed at most
0.15 m/s. Both work with passive road load. They require target speed
projections of at least 16 m/s ahead or 0 m/s behind throughout the coast.

The `stationary` check has a stationary target ahead at 20 m,
longitudinal speed within 0.05 m/s of 1 m/s and transverse energy speed
at most 0.015 m/s. On \(0<v_x\le V_+=1.2\) m/s, rolling resistance
uses a concave hyperbolic tangent with transition speed \(v_s\).
Its secant gives
\(\mu_f=g c_{\rm rr}\tanh(V_+/v_s)/V_+\) with rolling coefficient
\(c_{\rm rr}\). The remaining load terms are nonnegative. With the
default parameters, \(\mu_f\) is about 0.08042 per second. The
[approach bound](./coastApproachBound.m) is about 13.06 m, leaving
about 1.75 m after footprints and clearance. This upper bound can be
conservative at higher speeds. The tests compare it with quadrature,
check the remaining integral after a shift and cover zero road load.

Each condition requires a target projection guarantee for the entire
coast. Finite jerk bounds alone cannot establish that guarantee. These
checks establish compatibility of entry bounds under the paper model.
Reachability from a particular sensor history requires separate verification.

## Separate directional feedback calculation

This separate baseline uses IMU increments, directional supports and
the uniform interpolation deduction.
It is independent of the joint observer and tracking test above.

The [tracking calculation](./verifyLmiTracking.m) uses the
[SI settings](../src/config/lmiTrackingConfig.m) and
[directional gain design](./designDirectionalGains.m). The
[tracking tests](../tests/lmiTrackingTest.m) verify the cost decrease
and the support calculations.

```matlab
addpath('src/config','src/controller','scripts')
addpath(genpath('solver/YALMIP'),genpath('solver/sedumi'))
[region,replay,models,history] = verifyLmiTracking();
disp(history)
disp(region)
disp([min(replay{:,:}); max(replay{:,:})])
results = runtests({'tests/egoLmiObserverTest.m','tests/lmiTrackingTest.m'});
assertSuccess(results)
```

The script uses two 30 ms holds. The initial ego velocity lies in a
disk of radius 0.01 m/s centered at 6 m/s along the reference axis.
The target travels at \(6-d\) m/s along that axis. The initial relative
position lies in a disk of radius 0.02 m centered at \(5+G\) m. The
combined footprint allowance is 5 m.

The first command has zero correction. One LMI selects the second gain.
Its objective uses six terminal state rows, two command rows and a
quadratic penalty for changing the gain. The three columns of `history`
give the weighted sum of supports, the penalty for this update and the
updated hold index (zero at initialization). The script recomputes the
supports from the resulting gain before checking descent.

Each call to `models(i).support(rows)` projects the
requested rows through the entire sequence up to the end of hold \(i\).
The tests check these supports independently by propagating the yaw-rate
interval, model residual boxes and IMU error sets forward.

The script returns one row in `region`. For \(0\le d\le0.35\) m/s and
\(0\le G\le1\) m, the zero-slack conditions are

\[
 d\le d_{\max},\qquad
 G\ge\max_{i=0,1,2}\{g_i+ihd\}.
\]

Here \(h\) is in seconds. `gapOffsetsM` contains the three \(g_i\)
in metres and `closingMaxMps` gives \(d_{\max}\) in m/s. The speed
row ensures \(E(T)\le 6-d\). The projected gap cannot decrease after
handoff, and the final active row already covers terminal separation.
The lowest admissible force ratios minimize all longitudinal rows.
Independent LPs check the resulting admission boundary.

At \(G=0.43\) m and \(d=0.20\) m/s the directional bounds admit the maneuver.
The 32 RK4 runs (1 ms steps) integrate the full Fiala bicycle and IMU
increments at the lower initial position bound, combining both gyro
signs with four axial velocity errors and four axial acceleration errors.
Front tire saturation occurs in each run. The tests check the sampled
gap, input corrections, slew limits and final energy speed. The script
also checks the assumptions of the continuous enclosures for these holds.
The settings are synthetic, with zero road load and a fixed target
course and speed.
The experiment has no real-time, road-test or complete sensing claim.
It does not modify the runtime controller.

## Independent fixed-horizon LP comparison

This independent LP baseline retains the uniform interpolation deduction
to isolate the effect of retaining forecasts.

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

Run the [fixed-horizon tests](../tests/fixedHorizonPcbfTest.m)
from the repository root with MATLAB and Optimization Toolbox. They check
the table, infeasible terminal entry, \(N=1\), a signed grid of stage
shortfalls and the feasibility boundary for cheaper, tied and more
expensive alternatives. This separate LP comparison is independent of
the shrinking-horizon SOCP and its barrier value.

```matlab
results = runtests('tests/fixedHorizonPcbfTest.m');
assertSuccess(results)
```

## Separate MATLAB experiment

The script uses earlier observers, a fixed handoff node, a chord
envelope and an input-tracking QP. The results below do not test the
ego observer LMI, tracked disk geometry, IMU increment feedback,
directional gain design or shrinking-horizon barrier.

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
- [Simulation](./verifyRetainedPcbf.m) integrates the nonlinear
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
