# Collision Avoidance

The [manuscript](paper/manuscript.tex) and the [MATLAB controller](src/controller/collisionAvoidanceController.m)
use a fixed prediction length. At each decision, certify \(N\) feedback
segments of duration \(T\), apply the first segment, and plan again.
The only objective is to minimize one nonnegative slack \(\xi\) in
metres. At every time the largest ego body projection may exceed the
smallest target body projection along the chosen normal by at most
\(\xi\). The same slack applies to all \(N\) segments.

The terminal test uses the same transition as the other segments.
It asks whether a zero-slack policy can return the final relative
enclosure to itself. Dropping the first segment and appending that
policy yields a feasible plan of length \(N\) for every compatible
observation. For each issued plan, the controller retains the first
successor enclosure with the observer and actuator history. Planning
continues over all \(N\) segments even inside a repeatable enclosure.

- [Paper guide](paper/README.md) covers the continuous-time derivation and assumptions.
- [Implementation notes](scripts/pcbfExperiments.md) describe the segment design and limits.
- [Research tools](scripts/README.md) support offline design and analysis.

## Controller entry

Use MATLAB with YALMIP and SeDuMi. From the repository root, supply a
covering prior, synchronized sensor block, and a calibrated operating
domain. The example names the required data. The configuration defaults
are illustrative and do not imply a feasible segment certificate.

~~~matlab
addpath('scripts','src/config','src/controller','src/estimator')
addpath(genpath('solver/YALMIP'),genpath('solver/sedumi'))
cfg = collisionAvoidanceControllerConfig();
bounds = nrmmEllipsoidConfig(cfg.controller.sampleTime);
observer = nrmmContinuousDesign(bounds);
prior.contract = rollingPcbfConfig(observer,N,relativePositionM,speedBandMps, ...
    halfWidth,courseBoundRad,normal,parameterRadius);
block.ellipsoidPrior = prior;
[command,uEnd,prediction,state] = collisionAvoidanceController(block,[],[],cfg,[]);
~~~

Set `N` once in [rollingPcbfConfig](src/config/rollingPcbfConfig.m).
The interval length in seconds is `cfg.controller.sampleTime`.
The relative trim position in metres and separating normal are two-element
columns in the entrance ego axes. Supply the target speed band in m/s as
a two-element row. The half widths form an eight-element column for
estimated relative position (m), estimated relative velocity (m/s),
target course (rad), ego yaw rate (rad/s), steering (rad) and force ratio.
The optional four-element `parameterRadius` column bounds relative errors
in front and rear tire stiffness and friction, in that order. The course
error bound in rad must cover each entrance to the prediction.

### Sensor and actuator data

A `jointSensorBlock-v2` has `kind`, `time` in seconds, `actuatorInput`
as a two-element [steering angle in rad, force ratio] column, and `samples`.
Each synchronized reading has `time`, `position` (GNSS in metres),
`relativePosition` (radar in metres), `acceleration` (IMU in m/s²),
`yawRate` (rad/s) and logical `radarAvailable`. Planar readings are
two-element columns. The final time equals the block time.

The first block contains one reading and `ellipsoidPrior`. Supply complex
centers `s,a` for relative velocity and target acceleration in ego axes,
`b,q` for inertial ego velocity and heading phasor, and their positive
radii `rs,ra,rb,rq`. Alternatively, `prior.preparation` can replace
`b,q,rb,rq`. It contains `startTime,time`, GNSS columns
`startPosition,position`, final radar `relativePosition` and IMU arrays
`durations,acceleration,yawRate`. The relative prior applies at its
endpoint. Optional `prior.history` holds subsequent complete observer
frames through the first controller reading.

When `prediction.strict` is true, the first output specifies the actuator trajectory
`command.initial + t*command.rate` for elapsed time from zero to
`command.durationS`. Its rates are in rad/s and ratio/s. `uEnd` is the
endpoint. Supply the next block with every reading since the preceding
boundary, the executed rate in `executedRate`, and the actual endpoint in
`actuatorInput`. Omit `ellipsoidPrior` and pass the returned state.

~~~matlab
[command,uEnd,prediction,state] = collisionAvoidanceController(nextBlock,[],[],cfg,state);
~~~

The controller checks the reported trajectory against the command.
Start with an empty controller state when migrating to `rollingPcbf-v4`.
It stores the ego rectangle support, the target corner projections
and their common interpolation coefficient for the predicted arc.
The sensor block format remains `jointSensorBlock-v2`. Passing
the fifth argument explicitly keeps a stream independent of the persistent
state used when that argument is omitted. There is one policy optimizer,
[solvePredictiveControl](src/controller/solvePredictiveControl.m).

## Interpretation

`prediction.timesS` contains \(N+1\) absolute times.
`prediction.arcSlackM` lists the nonnegative slack required by each
arc of the returned plan. Their maximum, `prediction.pcbfValue`, is
the common slack in metres. A positive value can reflect conservative
bounds. Zero slack allows equality at contact.

`prediction.strict` requires strict separation in every projection
test, including the repeatable extension. If this check fails, the
controller returns the diagnostic prediction, empty `command` and
`uEnd`, and the unchanged state. A boundary minimizer can fail this
check even when another minimizer is strict. Invalid inputs, hard
constraint violations and solver failures raise errors.

The theory assumes observer coverage, persistent motion bounds,
a repeatable extension and timely execution. Vehicle calibration,
numerical certification and real-time performance remain open.
