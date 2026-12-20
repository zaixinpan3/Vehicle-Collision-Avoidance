# Collision Avoidance

This project combines relative-motion estimation from raw vehicle sensors with
predictive collision avoidance. The controller uses CasADi and IPOPT to plan
steering and longitudinal force. The [PCBF](paper/manuscript.tex) certifies
rectangle clearance at control updates only. Contact between updates is possible.

- [src](src/) contains the controller, estimator, perception, configuration and numerical routines.
- [scripts](scripts/README.md) contains setup and calibration tools.
- [tests](tests/) contains MATLAB and Python regression tests.
- [paper](paper/README.md) contains the manuscript, figures, theory and [references](paper/reference/).
- Local solver dependencies live in `solver/`.

## Continuous observer and PCBF admission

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
Each node projects the same initial six-dimensional radar error through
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

## Two-stage control-node PCBF

Set `prior.contract.steps` to the fresh horizon N in holds. Zero requests
direct transfer. Start a new admission with `previousState=[]` after
upgrading. The `tubePcbf-v6` state stores a feedback policy and rejects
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
The second propagates the physical tracking error along each constraint
direction in the incremental Lyapunov metric. A measurement error affects
the next physical state through the feedback input. Shared initial errors
are projected jointly. The slew constraint projects the difference of
adjacent corrections before taking its worst case.

For each step in `state.storedPlan.tube.steps`, `estimation` bounds radar
storage. The clearance deduction in meters is
`clearanceMargin = sharedMargin + arcMargin + directionScale * directionalRadius`.
The direction includes the yaw slope. The scalar `tracking` checks the
readout against the nominal state during replay. The controller evaluates
the directional recursions together using response matrices whose column
count grows with the horizon. This adds no optimization variables.

The LP minimizes the sum of nonnegative slacks on clearance tightened by
`i * clearanceMeters / N` for i from 0 to N. Only the extra reserve at
handoff can be relaxed. The QP then filters a proposed first command
while respecting each attained slack. Supply optional `block.proposedInput`
as a 2 by 1 column of steering angle (rad) and longitudinal force ratio.
The default is the first cruise command. At 20 holds the LP has 61
variables and the QP has 40. Replay checks feasible candidates, including
the guide and cruise sequence, independently of solver status.

On timeout the controller uses the stored policy with the latest readout
in its original frame. This requires the synchronized sensor stream.
`predictedInput` returns only the current 2 by 1 command. Future nominal
commands in `state.storedPlan.originalInputs` require feedback at execution.
Keep the full returned state for the next call.

The active suffix begins at `first`. Reindex its tightenings after each
hold. A new plan must match or improve the retained slack cost and
preserve any certified positive clearance floor. The
[two-page formulation](paper/tube_pcbf_two_pages.tex) gives the shift proof.

`prediction.slack` and `pcbfValue` report the tightened slacks and
their verified sum in meters. The latter is an upper bound on the ideal
barrier under incomplete optimization. `remainingSteps` counts holds.
`peak` and `shortfallSum` describe untightened preterminal shortfalls
in meters. `nodeClearanceCertified` requires a zero peak and
`nodeSeparationCertified` requires a peak strictly below the design
clearance. Recovery may allow contact.

## Swept terminal clearance

Supply `prior.contract.directionalHandoff = [L R0 P phi delta]`. The first
three entries are in meters. Certify total neutral forward travel at most
L and lateral travel plus ego corner radius at most R0. The yaw interval
phi plus or minus delta radians must contain all subsequent headings,
including entry, with delta below pi/2. The target keeps its curvature
and positive speed. The application must establish these physical bounds.

At the guide endpoint, the terminal check bounds the distance between
inflated ego travel and the target path. A straight family uses forward
rays. Turning families use complete circles and the straight-line limit.
Four sign inequalities limit the change of relative entry position.
The additional range diamond of radius P, terminal state box and transition
to zero remain hard checks. The range diamond bounds the 1-norm of the
relative entry position. `normal` is a fallback for degenerate node geometry.

## Checks

Run from the repository root with the dependencies above.

```bash
matlab -batch "results = runtests('tests'); assertSuccess(results)"
matlab -batch "addpath('scripts'); compareDirectionalTubeMargins();"
python3 -m unittest discover -s tests -p '*Test.py'
```

The checks cover algebra, interfaces, node bounds, suffix replay and hard handoff.
The [paired comparison](scripts/compareDirectionalTubeMargins.m) prints
the last preterminal node of each synthetic replay. Assign its result to
a variable for the full table. Appendix F describes the five deductions.
They do not validate on-vehicle deadlines, roundoff bounds or the extent
of the closed-loop feasible domain.
