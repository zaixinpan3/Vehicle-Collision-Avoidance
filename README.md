# Collision Avoidance

The [manuscript](paper/manuscript.tex) and the [MATLAB controller](src/controller/collisionAvoidanceController.m)
use a fixed prediction length. At each decision, certify \(N\) feedback
segments of duration \(T\), apply the first segment, and plan again.
The objective is one nonnegative slack in metres against a prescribed
safety distance. Every feasible plan meeting that distance has zero cost.

The terminal test uses the same transition as the other segments.
It asks whether a zero-slack policy can return the final relative
enclosure to itself. Dropping the first segment and appending that
policy yields a feasible plan of length \(N\) for every compatible
observation. Only the first successor enclosure and the certified
slack carry over with the observer and actuator history. There is no
deadline, countdown or switch to a terminal driving mode.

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

The first output specifies the actuator trajectory
`command.initial + t*command.rate` for elapsed time from zero to
`command.durationS`. Its rates are in rad/s and ratio/s. `uEnd` is the
endpoint. Supply the next block with every reading since the preceding
boundary, the executed rate in `executedRate`, and the actual endpoint in
`actuatorInput`. Omit `ellipsoidPrior` and pass the returned state.

~~~matlab
[command,uEnd,prediction,state] = collisionAvoidanceController(nextBlock,[],[],cfg,state);
~~~

The controller checks the reported trajectory against the command.
The v2 interface replaces the v1 input and saved plan formats. Passing
the fifth argument explicitly keeps a stream independent of the persistent
state used when that argument is omitted. There is one policy optimizer,
[solvePredictiveControl](src/controller/solvePredictiveControl.m).

## Interpretation

`prediction.timesS` contains \(N+1\) absolute times.
`prediction.pcbfValue` is the verified nonnegative deficit in metres.
The requested distance is `clearanceMeters + clearanceReserveMeters`.
The runtime retains `clearanceMeters` as a positive acceptance floor, so
a zero reserve requires zero deficit. A rejected contract, observation,
optimization result or execution record raises an error and provides no
certified command. The theory assumes a valid observer, persistent motion
bounds, feasible extension and timely execution. Vehicle calibration,
numerical certification and real-time performance remain open.
