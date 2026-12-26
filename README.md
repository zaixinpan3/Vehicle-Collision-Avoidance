# Collision Avoidance

This project combines relative-motion estimation with predictive collision
avoidance. The [paper](paper/manuscript.tex) derives a predictive control
barrier function (PCBF) for continuous rectangle clearance. It retains
certified bounds on future motion so a new observation can improve the
certificate while preserving the previously feasible policy.

- [src](src/) contains the controller, estimator, perception, configuration and numerical routines.
- [scripts](scripts/README.md) contains setup and calibration tools.
- [tests](tests/) contains MATLAB and Python regression tests.
- [paper](paper/README.md) contains the manuscript, figures, theory and [references](paper/reference/).
- Local solver dependencies live in `solver/`.

## Manuscript and numerical work

The [paper](paper/README.md) minimizes the nonnegative slack needed to
meet a prescribed safety distance along a continuous feedback trajectory.
All feasible policies that meet the distance have zero slack.
The [MATLAB solver](scripts/solvePcbfSuffix.m) and
[replay](scripts/pcbfExperiments.md) use a separate control model and
terminal condition. Their checks do not establish the continuous
feedback guarantees in the paper.

## Fixed-tube QP comparison

Run from the repository root with MATLAB, Control System Toolbox and
Optimization Toolbox. Offline observer design uses YALMIP and SeDuMi on
the MATLAB path or in `solver/YALMIP` and `solver/sedumi`. The
[reading guide](paper/README.md) describes the design and its limits.

```matlab
addpath('scripts')
[trials,holds,tube] = verifyRetainedPcbf();
disp(tube.observer.relative.gain)
disp(tube.observer.relative.designRadius)
results = runtests('tests/retainedPcbfTest.m');
assertSuccess(results)
```

The [experiment](scripts/verifyRetainedPcbf.m) selects the relative and
ego observer gains by bounding forecast error with Lyapunov inequalities.
The relative observer runs with a bounded inertial readout and an optional
ego refinement. It calls `solvePredictiveControl("retained",request)` once
per sample. Its sole collision criterion is strictly positive rectangle
clearance on the holds and the entire coast. One QP minimizes weighted
command deviation per metre of certified clearance. The raw sensor API
below has its own estimator and solver.
Keep each interface's state with the controller that produced it.

## Raw sensor controller and PCBF admission

Use MATLAB R2026a and CasADi 3.8.2 with IPOPT. Set `CASADI_PATH` to the folder
containing `+casadi` if CasADi is outside the default installation.
Offline radar synthesis requires
YALMIP and SeDuMi. Put them on the MATLAB path or under
`solver/YALMIP` and `solver/sedumi`.

Prepare gains once for the actual sensor bounds and operating domain.
The example assumes an existing admission prior, a terminal contract, a
synchronized in-range block and a reference. See the [controller help](src/controller/collisionAvoidanceController.m)
for their fields. The configuration defaults are illustrative.

```matlab
addpath('scripts','src/config','src/controller','src/estimator')
setupJointNlpSolver
cfg = collisionAvoidanceControllerConfig();
bounds = nrmmEllipsoidConfig(cfg.controller.sampleTime);
prior.contract.observer = nrmmContinuousDesign(bounds);
block.ellipsoidPrior = prior;
[u,~,certificate,state] = collisionAvoidanceController(block,[],reference,cfg,[]);
```

On subsequent calls pass the returned state and all synchronized fixes for
the completed hold. Omit the admission prior.

When starting without initial ego velocity or heading, supply
`prior.preparation` in place of `b,q,rb,rq`. Use two GNSS endpoints
`startPosition,position` in meters at `startTime,time` in seconds, the
final radar `relativePosition` in meters and IMU arrays `durations` (1 by N,
seconds), `acceleration` (2 by N, m/s²) and `yawRate` (1 by N, rad/s).
Each position is a two-element column. The observer uses the average
inertial velocity and a weighted IMU moment, with a full heading circle.
The radar prior `s,a,rs,ra` applies at this endpoint. Optional
`prior.history` contains subsequent complete `ellipsoidStep` frames at
the design period through the admission sample. The final time and fixes
must agree. A wide cover can prevent admission. The conventional bounded
prior also permits an unknown heading via `q=0,rq=1`.

The continuous design uses a common gain across the target acceleration
drift range. The observer integrates radar and joint ego error budgets.
The radar scale uses the smaller complete supply from physical bounds
and estimated magnitudes. A missing required channel disables the latter.
The normalized innovation uses the physical upper bound. A fresh trial
can tighten the future supply on each verified hold.
Each decision uses current motion bounds to select the next drift and
its mismatch allowance. The [reading guide](paper/README.md) describes
the current-state and clearance bounds. A change to the sensor or model
limits requires a new offline design before admission.

For an offline redesign, use a representative verified tube plan with
positive hold count. Use the scalar scale at the original plan creation.
Each hold endpoint projects the same initial six-dimensional radar error through
its complex arc coefficient.

```matlab
plan = state.storedPlan;
rows = predictiveSafetyGeometry.radarRows(plan,state.observer.tau);
candidate = nrmmContinuousDesign(bounds,[1 2 4 8],rows);
```

Vertically concatenate cell arrays to include more trials. The metric
minimizes the largest sampled radar radius. Reinitialize and verify the
plan before using a new design. Without samples the design uses straight
position rows at 0, h and 2h.

## Continuous clearance with a fixed deadline

Set `prior.contract.steps` to the fresh horizon N in holds. Zero requests
direct transfer. Start a new admission with `previousState=[]` after
upgrading. The `tubePcbf-v9` state stores a feedback policy and rejects
earlier plans. The preparation path still accepts unknown ego speed and
heading.

The target forecast covers a box of initial speed-change and turn rates.
A fresh trial requires a resolved target velocity, finite ratios and
positive speed on the horizon. The ego tube uses displacement in the
saved axes (m), relative yaw (rad), two body velocities (m/s) and yaw
rate (rad/s). Optional `prior.contract.tube.stateWidth` and `inputWidth`
give the operating half-widths. The inverse squared scales also weight
the backward Riccati recursion. The separate displacement scale
`cfg.outputFeedback.trackingPositionMeters` defaults to 1 m.

Each verified hold bounds range, relative speed and acceleration. These
limits constrain both the radar disturbance channels and the error of
interpolating rotated radar fixes. The first recursion forecasts a bound
on true radar error storage without assuming future innovation credit.
The physical response map projects each constraint through the held
closed-loop dynamics. The position and velocity in a future radar
readout share an ellipsoid. A substitute velocity from the ego observer
must satisfy the tighter joint threshold in `velocityGate` (m/s).
Adjacent feedback corrections share their earlier uncertainty columns.

Each hold fixes one normal from the two endpoint directions and a
direction from the convex hull of both nominal footprint differences.
The controller compares the smaller robust endpoint gap for each choice
on the guide. It keeps the best pair, including at the last hold.
In `state.storedPlan.tube.steps`, `clearanceMargin` gives the left and
right deductions (m). The interval lower bound subtracts `interpolation`
(m) from the smaller projected gap. This correction is the sum of
`accelerationTerms` (relative translation and both rotations in m/s²)
times the squared hold duration divided by eight. Each endpoint row
includes the joint uncertainty of ego displacement and yaw.

Set a hard clearance floor and, optionally, a reserve to recover by the
original deadline. Both are in meters. For example, the following settings
require 0.10 m throughout and 0.15 m after the first N holds.

```matlab
cfg.outputFeedback.clearanceMeters = .10;
cfg.outputFeedback.clearanceReserveMeters = .05;
```

The reserve defaults to zero. In that case the projection QP directly
requires full clearance. With a positive reserve, admission first minimizes
a single initial concession in meters. The allowed concession at node
\(j\) is \(s\max(0,1-j/m)\) for \(m>0\) holds left to the deadline.
All weights are zero at \(m=0\). The two ends of a hold use their own
weights. The interpolation correction certifies the straight line between
them. The terminal continuation must meet the full target in every case.
A verified concession may never exceed the reserve. Failure to verify any
eligible policy at admission raises `ellipsoidPcbf:noCertificate`.

The filter projects the requested command within the verified concession.
For 20 holds the optional LP has 41 variables and the QP has 40.
Subsequent steps use one fresh QP at most. A fresh plan can use the
previous target forecast after rotating it and subtracting the completed
IMU velocity and displacement moments with their error bound. The endpoint
comparison preserves the initial velocity and radar feedback correlations.
The physical acceleration correction remains valid when endpoints use
different forecasts. `usedPrior` identifies these selections in each step.

Supply optional `block.proposedInput` as a 2 by 1 column of steering
angle (rad) and longitudinal force ratio. The default is the first
cruise command. The filter verifies candidates, including the guide
and cruise sequence, independently of solver status.

On timeout the controller uses the stored policy with the latest readout
in its original frame. This requires the synchronized sensor stream.
`predictedInput` returns only the current 2 by 1 command. Future nominal
commands in `state.storedPlan.originalInputs` require feedback at execution.
Keep the full returned state for the next call.

The active suffix begins at `first`. The two rows of `endpointShortfall`
store the left and right deficits from the target (m). `prediction.pcbfValue`
is the least concession required by the selected policy, an upper bound on
the optimum. To obtain it, divide each deficit by its positive weight and
take the largest ratio, requiring zero deficit wherever the weight is zero.
A replacement may use at most the shifted suffix's score. The counter
`prediction.deadlineSteps` decreases on every update down to zero,
including when `remainingSteps` returns to N on a fresh plan.

`peak` and `shortfallSum` describe individual hold deficits relative to
the target. `continuousClearanceCertified` refers to the hard floor and
`targetClearanceCertified` to the full target. Returning a positive score
requires an explicit reserve. The guarantee assumes valid model and sensor
bounds, timely execution and a safe continuation. Numerical rounding and
physical coasting envelopes require independent checks.

## Terminal collision cone

Supply a 4 by 2 interval matrix in `prior.contract.terminalDomain`.
Rows give yaw relative to the frozen frame (rad), longitudinal and
lateral velocity (m/s), and yaw rate (rad/s). Each row contains its
lower and upper limits. The longitudinal lower limit must be positive.

The filter tests all remaining motion under zero input. A target
pulling away at handoff can slow down later. The collision cone
therefore covers displacements at independent rates of progress.
The target keeps its curvature and sideslip from the selected anchor
and can vary its positive speed. This is an additional assumption
beyond the finite prediction horizon.

The ego cone follows from the modified Fiala tire and road load bounds.
Its heading interval includes all remaining yaw. Multiplying
`terminal.roll.travelSeconds` by the entry longitudinal speed in m/s
bounds the total forward travel in meters. The factor integrates
dissipation across speed intervals. If it is infinite, only directions
with no forward projection can certify clearance.

| `terminal.kind` | Geometry checked for every ego body point |
|---|---|
| `ray` | One separating normal covers every forward target course. |
| `exterior` | A supporting line keeps the coast outside the largest turn disk. |
| `line` | Both extreme course normals must separate the vehicles. |
| `disk` | Six chords keep the coast inside the common safe part of the turn disks. |

A straight family uses the last node. For turns the guide compares the
initial and final anchors, or `prior.contract.terminalAnchor` selects a
node from 0 through `steps`. The controller fixes one side and anchor
before solving. It combines anchor, terminal position and speed errors
before taking support on each face. The transition to zero, entry box
and every face remain hard constraints. Failure to find a separating
region rules out the trial even if the instantaneous velocities look safe.

In `state.storedPlan.terminal`, `anchor` and `anchorTime` (s) refer to the
original policy, including after a shift. `slack` holds the face reserves
in meters. The lower bound `gap` equals the target clearance plus their
minimum. The PCBF uses the dynamic bicycle at positive speed. For numerical
propagation use `nonlinearBicycleModel.fialaDerivative(x,u,cfg)` or
`fialaSample(x,u,cfg,duration)` with duration in seconds. After transfer
the command is zero. The general simulation methods have a separate
low-speed model outside the certificate.

## Checks

Run from the repository root with the dependencies above.

```bash
matlab -batch "results = runtests('tests'); assertSuccess(results)"
matlab -batch "addpath('scripts'); compareDirectionalTubeMargins();"
python3 -m unittest discover -s tests -p '*Test.py'
```

The [paired comparison](scripts/compareDirectionalTubeMargins.m) checks
the left endpoint deductions against an independent backward calculation.
The [interval replay](scripts/verifyIntervalPolicies.m) checks signed
rectangle distances throughout synthetic turning and crossing maneuvers.

```matlab
addpath('scripts')
[admissions, fallback] = verifyIntervalPolicies(false);
[~, replanning] = verifyIntervalPolicies(true);
[withReserve, recovery] = verifyIntervalPolicies(true, .10);
```

The fallback run executes the entire initial policy. The replanning run
checks the same number of holds per case with new trials enabled.
Each rejected admission has status `noCertificate` and no hold rows.
The directional margin comparison uses outward turns with 30 m initial
lateral separation. The interval replay retains the original 20 m lateral
offset for both turn signs. Dense RK4 sampling checks admitted holds.
It can reveal a violated bound. It cannot establish a guaranteed
execution deadline, continuous coverage or the size of the feasible domain.

## Scalar PCBF replay

Each run admitted 12 of 19 synthetic encounters and checked 148 holds.
The preceding construction (`9e4e72f`) admitted 8 and checked 104.
The four additional cases have parallel straight motion and 20 m
initial lateral offset. Three close crossings and four inward turns
returned `noCertificate`. Each test retains its prescribed floor.

| Extra reserve (m) | Replanning | Holds with a fresh plan | Smallest sampled gap (m) |
|---:|:---|---:|---:|
| 0 | Disabled | 12 | 0.16465 |
| 0 | Enabled | 42 | 0.16156 |
| 0.10 | Disabled | 12 | 0.18595 |
| 0.10 | Enabled | 35 | 0.18595 |

Fresh counts include admission. With the extra reserve, three cases used
a positive concession and certified the full target after 4, 7 and 7
holds in both modes. In the two replanning runs, 26 and 8 executed
endpoints respectively used the transported forecast. All sampled gaps
met the active affine lower bound. These checks include fixed sensor
bounds, a positive-speed model and long solver budgets. A rejected trial
does not show that collision is inevitable.

## Prior synthetic checks

The following results predate the orbit-based terminal design and used
illustrative travel limits. They do not evaluate the current controller.

The earlier replay used 12 straight or turning cases and seven close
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
