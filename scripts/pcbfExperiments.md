# PCBF experiment notes

The [manuscript](../paper/manuscript.tex) analyzes continuous
actuator-rate feedback and a differential dissipation inequality.
The MATLAB replay uses sampled commands, an energy budget on each
hold and a coasting condition for a straight target. It shares the
observer and rectangle geometry with the paper. Its numerical results
apply only to the model and feedback law used in the replay.

## Verify the observer and joint tube

Run from the repository root with MATLAB, Optimization Toolbox,
YALMIP and SeDuMi. Adjust the solver paths if installed elsewhere.

The [ego schedule](./egoLmiSchedule.m) evaluates the closed form using
the current information matrix, level, IMU error bounds and rate limits.
The [observer test](../tests/egoLmiObserverTest.m) integrates the error
and information flows with and without acceleration.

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

The [disk checks](../tests/egoBodyVelocityDiskTest.m) cover conditional
slices, diameter endpoints, and inconsistent data.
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

The [heading checks](../tests/pcbfTargetHeadingTest.m) cover algebraic
inversion on accelerating and braking turns, joint uncertainty and
inconsistent data.

## Target rectangle during active feedback

The [geometry routine](./pcbfTargetHold.m) takes a unit direction,
two complex velocity centers in common axes, two velocity error
radii in m/s, and the current sideslip interval in rad.
Inputs 6 and 7 bound the negative projected ego acceleration and
the target center acceleration magnitude in m/s². It computes the
maximum acceleration scale, the savings at the two ends of the hold
and the change in the interpolation coefficient. The last two
quantities are in metres. An empty interval argument selects the
disk when the sideslip hypothesis is unavailable. Inconsistent data
must be resolved separately.

For the bounded deviations of Appendix A, pass the time from forecast issuance
to the hold start in seconds followed by the same two deviation bounds
used for heading. Use the sideslip interval at that sample.
The routine grows each endpoint interval separately. The interval at
the later endpoint covers the entire hold. An upper speed bound in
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

Set `c.constantSideslipCertified` to true only when the model holds
through handoff. The straight replay has zero target acceleration and
jerk. At every decision it uses the relative observer and IMU increments
to reconstruct a current target velocity disk, including the uncertainty
in yaw transport. It then keeps the smaller of the valid target support
and acceleration bounds for each physical endpoint and interval.
The manuscript intersects the underlying angle sets, which can give
tighter bounds. The default replay uses the disk.

## Disk baseline

Run the [joint check](./verifyInnovationTube.m) with its
[parameters](../src/config/innovationTubeConfig.m) from the repository root.

```matlab
addpath('src/config','src/controller','scripts')
addpath(genpath('solver/YALMIP'),genpath('solver/sedumi'))
report = verifyInnovationTube();
disp(report.checks)
disp(report.heading)
```

The [solver](./solvePcbfSuffix.m) minimizes one nonnegative slack in metres
shared by all remaining clearance constraints. Each decision updates the initial
inclusion, correction centers, residual supports and innovation budgets.
The normal, gain and model refer to the same physical hold after a
shift. The caller supplies the terminal entry rows on the last stage.
They receive the final projection, uncertainty, nominal center, radius
and last command box. The current replay supplies the separately
verified straight-target coasting test. That test has no role in the
general shift theorem. The local feedback proposal in Section VII
requires its own invariant set and vehicle-specific validation.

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
uses one SOCP. The largest nonnegative deficit on the unexecuted
holds bounds the next slack from above. Once the slack reaches zero,
the replay checks that it stays zero within solver tolerance.
At handoff the report gives time, clearance reserve and energy speed.

For each future node, the [projection](./innovationPathProjection.m)
returns the propagated row, symmetric loss and signed shift from the
observed correction. With two outputs, the loss includes the signed
shift. The [allocation](./innovationPathBudget.m) respects all prefix
budgets and reserves energy for the final observer error. The
[hold evaluator](./pcbfHoldClearance.m) checks the minimum over each
continuous interval. The returned plan records these bounds in
`clearanceM` and the required relaxation in `slackM`. The solver
checks the shared slack against the deficits computed from these bounds.

The [path](../tests/innovationPathTest.m) and
[handoff](../tests/deadlinePcbfTest.m) checks cover both projection signs,
the conic budget, suffix feasibility and hard terminal entry. No
timings or numerical performance results are asserted for this revision.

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
comparison reports the objective values and median synthesis times.
The two calls to the replay use the same maneuver and different
footprint allowances. The reported sampled gaps bound neither the
exact continuous minimum nor the real-time execution cost.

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
[directional gain design](./designDirectionalGains.m).

```matlab
addpath('src/config','src/controller','scripts')
addpath(genpath('solver/YALMIP'),genpath('solver/sedumi'))
[region,replay,models,history] = verifyLmiTracking();
disp(history)
disp(region)
disp([min(replay{:,:}); max(replay{:,:})])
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
