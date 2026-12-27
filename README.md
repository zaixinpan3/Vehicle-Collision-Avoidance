# Collision Avoidance

The [manuscript](paper/manuscript.tex) and the [MATLAB controller](src/controller/collisionAvoidanceController.m)
use a fixed prediction length. At each decision, certify \(N\) feedback
segments of duration \(T\), apply the first segment, and plan again.
Each segment uses \(\dot u=\bar\omega+K(x_m-z)\), including the
extension. The measured relative state \(x_m\) changes during the
maneuver. Only the nominal profile is selected in advance.
Following Huang et al. (2025), the controller minimizes
\(\sum_{j=0}^{N-1}\xi_j\). Each nonnegative \(\xi_j\) bounds the
projection excess in metres for all four corners throughout segment
\(j\). Shifting the plan drops \(\xi_0\) and appends zero.

The paper assumes a terminal set and a law that appends one
zero-slack segment with its successor in the same set. This keeps
the shifted plan feasible for every compatible observation. The
MATLAB controller uses the common successor in Appendix F. During
setup it certifies a center and sixteen vertices with a positive
radius. Each terminal center can return to the common center under
the same feedback gain. The rolling prediction retains
the first successor enclosure with the observer and actuator history
and continues to plan over all \(N\) segments.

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
bounds.tangentialJerkMaxMps3 = tangentialJerkBoundMps3;
observer = nrmmContinuousDesign(bounds);
prior.contract = rollingPcbfConfig(observer,N,relativePositionM,speedBandMps, ...
    halfWidth,courseBoundRad,normal,parameterRadius);
block.ellipsoidPrior = prior;
[command,nominalEnd,prediction,state] = collisionAvoidanceController(block,[],[],cfg,[]);
~~~

Supply an upper bound on the absolute time derivative of target
tangential acceleration in m/s³. The illustrative default of zero
assumes constant tangential acceleration. Constant sideslip alone
does not justify zero. Regenerate the observer design before use.

Set `N` once in [rollingPcbfConfig](src/config/rollingPcbfConfig.m).
The interval length in seconds is `cfg.controller.sampleTime`.
The relative trim position in metres and separating normal are two-element
columns in the entrance ego axes. Supply the target speed band in m/s as
a two-element row. The half widths form an eight-element column for
estimated relative position (m), estimated relative velocity (m/s),
target course (rad), ego yaw rate (rad/s), steering (rad) and force ratio.
The optional four-element `parameterRadius` column bounds relative errors
in front and rear tire stiffness and friction, in that order. The course
error bound in rad must cover the entire motion.

### Sensor and actuator data

A `jointSensorBlock-v3` has `kind`, `time` in seconds, `actuatorInput`
as a two-element [steering angle in rad, force ratio] column, and `samples`.
Each synchronized reading has `time`, `position` (GNSS in metres),
`relativePosition` (radar in metres), `acceleration` (IMU in m/s²),
`yawRate` (rad/s), logical `radarAvailable` and the measured `actuatorInput` at
that same time. Planar readings are two-element columns. The last time
and actuator input must agree with the block fields.

The first block contains one reading and `ellipsoidPrior`. Supply complex
centers `s,a` for relative velocity and target acceleration in ego axes,
`b,q` for inertial ego velocity and heading phasor, and their positive
radii `rs,ra,rb,rq`. Alternatively, `prior.preparation` can replace
`b,q,rb,rq`. It contains `startTime,time`, GNSS columns
`startPosition,position`, final radar `relativePosition` and IMU arrays
`durations,acceleration,yawRate`. The relative prior applies at its
endpoint. Optional `prior.history` holds subsequent complete observer
frames through the first controller reading.

### Applying the feedback

A strict plan supplies `command.initialRate` in rad/s and ratio/s,
and a live evaluator `command.rateAt`. The second controller output
`nominalEnd` is the nominal actuator input at the end of this segment.
The measured endpoint depends on the intervening observations.

Pass the state explicitly. Start with a fresh observer design,
an empty state and a new prior for
`rollingPcbf-v7`. For each live synchronized reading, advance the
same observer and evaluate the feedback at its timestamp. The following
loop describes the data exchange for a segment with `M` readings
after its entrance. The actuator interface supplies each new measurement
and records the actual rate at the preceding timestamp.

~~~matlab
observer = state.observer;
rate = command.initialRate;
for j = 1:M
    % The actuator interface applies the feedback and reports its history.
    nextBlock.executedRate(:,j) = reportedRate(:,j);
    [rate,observer] = command.rateAt(observer,nextBlock.samples(j));
end
nextBlock.time = nextBlock.samples(end).time;
nextBlock.actuatorInput = nextBlock.samples(end).actuatorInput;
nextBlock.kind = "jointSensorBlock-v3";
[command,nominalEnd,prediction,state] = collisionAvoidanceController(nextBlock,[],[],cfg,state);
~~~

Each call uses only data received through that reading. The final
reading is at the next decision time. Omit `ellipsoidPrior` from
`nextBlock` and keep the original entrance `state` for the controller
to replay the readings. The controller checks the reported rates and
actuator changes. These checks cover the provided records only.
The [solver](src/controller/solvePredictiveControl.m) runs once per
decision. The evaluator uses the selected gain and nominal trajectory
without further optimization.

## Interpretation

`prediction.timesS` contains \(N+1\) absolute times.
`prediction.certificate.cornerPeakM` contains four signed projection
peaks per arc in metres. Each row follows one target corner across the
plan. The positive part of each column maximum gives the arc slack.
`prediction.arcSlackM` lists the nonnegative slack required by each
arc of the returned plan. With one arc per segment, their sum in
metres gives `prediction.pcbfValue`. A positive value can reflect conservative
bounds. Zero slack allows equality at contact.

`prediction.strict` requires strict separation in every projection
test. The two columns of `prediction.certificate.terminalPeakM`
check the extension to the common center and its repetition.
If this check fails, the
controller returns the diagnostic prediction, empty `command` and
`nominalEnd`, and an empty state. A boundary minimizer can fail this
check even when another minimizer is strict. Invalid inputs, hard
constraint violations and solver failures raise errors.

The theory assumes observer coverage, persistent motion bounds,
robust terminal invariance and timely execution. Vehicle calibration,
numerical certification, fidelity between readings and real-time
performance remain open.
