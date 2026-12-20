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
The forecast and normalized innovation retain the physical upper bound.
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

## Control-node PCBF

Set `prior.contract.steps` to the fresh horizon N in holds. Zero requests
direct transfer. Optional `prior.contract.tube` fields are `stateWidth`
and `inputWidth`. Start a new admission with `previousState=[]` after
upgrading. The `tubePcbf-v4` state rejects earlier plans and the retired
`gains` and `fraction` options.

The predictor encloses the analytic target arc over the current motion
parameter box, using one joint radar ellipsoid. It subtracts the ego
acceleration integral. Only the eight real ego coordinates propagate in
the affine tube. Position and yaw share error columns. A fresh trial
requires a resolved target velocity, finite ratio bounds and positive
speed throughout the maneuver.

One LP minimizes peak shortfall Q at N preterminal nodes subject to hard
model, sensing, input and terminal rows. There are 2N + 1 variables, or
41 for N = 20. Independent replay recomputes the gaps. A verified guide
or cruise sequence can also be used. Tracking breaks exact score ties.

The active suffix starts at `first`. Its M remaining commands and their
original bounds stay fixed on fallback. New measurements update the
observer and may produce a fresh verified plan. It can replace the
suffix only at an equal or lower score. The score is M times Q plus
`maximumHorizonSteps * clearanceMeters` when Q reaches or exceeds
`clearanceMeters`. The terminal score is zero. See the
[two-page formulation](paper/tube_pcbf_two_pages.tex) for the proof.

The prediction reports `remainingSteps`, `peak`, `pcbfValue` and diagnostic
`shortfallSum`. The last three are in meters. `nodeClearanceCertified`
requires zero peak. `nodeSeparationCertified` requires peak strictly below
the design clearance. A recovery plan can permit contact. The returned
input array contains the entire executable suffix or one neutral command.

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
python3 -m unittest discover -s tests -p '*Test.py'
```

The checks cover algebra, interfaces, node bounds, suffix replay and hard handoff.
They do not validate on-vehicle deadlines, roundoff bounds or the extent
of the closed-loop feasible domain.
