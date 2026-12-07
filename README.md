# Collision Avoidance Research Core

The default controller uses fixed raw-measurement consistency updates and a
compact nonlinear MPC problem. It optimizes one physical trajectory and the
steering and longitudinal-force commands. Observer gains and controller-memory
maps are not optimization variables. Every proposed command sequence is
numerically replayed against all retained physical hypotheses before use.

The nonlinear Fiala bicycle model, constant target tangential acceleration and
sideslip, and absorbing target-stop convention are retained. Moving, turning,
and accelerating targets are admitted; targets need not brake or stop.

The mathematical derivation is in
[ALGORITHM.md](ALGORITHM.md). Finite hypotheses,
numerical integration and sampled checks are deployment approximations. The
implementation does not claim universal uncertainty coverage, continuous-time
certification, a complete physical-feasibility test, or guaranteed deadlines.

## Geometric observer

The MATLAB raw-sensor and standalone paths use one extended ego pose and three
two-dimensional target position moments. The ego filters match GNSS-derived
and IMU-derived acceleration. The target filters use physical gyro increments.
The nominal decoder fits signed speed, tangential acceleration and curvature
after eliminating translation and course. It includes the admission transient
and splits the backward integral at zero speed. The quadrature and local fit
only select the nominal point.

The sampled enclosure charges GNSS interpolation, held acceleration, gyro
integration, radar coasting and gauge-transport errors. The target position,
velocity and acceleration radii use outer bounds on the exact moment preimage,
recentered on the numerical decoder. Physical position disks, velocity strips
and the absorbing speed clock further restrict the controller hypotheses.
This outer approximation can be wider than the exact nonlinear preimage.
For a positive-speed chart, `kklMovingChartBound(domain,omega)` evaluates a
sufficient inverse-conditioning bound using unit SI block scales. The current
poles are 6, 3 and 2 per second. The sufficient bound on the default
10–20 m/s chart is 144.46 at this gain and 0.746 at 300 per second.
The operating gain uses set-valued uncertainty. A stopped target can retain
indistinguishable body headings. The continuous-time theorem and its sampled
implementation have distinct guarantees.

## Run an experiment

The tested environment is MATLAB R2026a with external CasADi 3.8.2 and IPOPT.
The default generated-C compiler is Clang at `-O0`; GCC and `cc` are also
selectable. Solver distributions and compiled kernels stay outside the
repository. The geometric observer uses three positive KKL poles. The explicit
high-gain comparison design uses YALMIP and SeDuMi. The scenario driver
prepares its shared target design before timing controller calls. Load the
external CasADi installation once per MATLAB session:

```matlab
addpath('scripts');
setupJointNlpSolver; % Optional installation path, or CASADI_PATH.
result = runJointOutputFeedbackScenario( ...
    Scenarios=["headOn","intersectionCrossing"], Speeds=8, Frames=160, ...
    OutputDirectory=string(tempname));
```

For the complete encounter suite:

```matlab
names = ["stoppedLead","hardBrakingLead","brakingLead","headOn", ...
    "acceleratingHeadOn","intersectionCrossing","crossing", ...
    "turningCrossing","curvedHeadOn","curvedCrossing", ...
    "trafficBrakingLead","trafficHeadOn","trafficCrossing"];
result = runJointOutputFeedbackScenario(Scenarios=names, Speeds=[8,15,20], ...
    Frames=400, RandomSeed=20261107, OutputDirectory=string(tempname));
```

The default `outputFeedback.method="ipopt"` uses 24 control knots where
preview length permits. Preview duration follows the current retained speed,
a configured minimum duration, and inherited coverage. Physical commands
still update every 50 ms, with dynamics and collision checks between knots.
The allocated graph supports preview growth without online recompilation.
With 24 knots, CasADi/IPOPT optimizes 48 actuator variables. Each stage
slack equals its positive clearance deficit after algebraic elimination.

`outputFeedback.nlpCompiler` selects `"clang"`, `"gcc"`, or `"cc"`;
`nlpCompilerOptimization` selects levels 0--3. `nlpJit=false` permits execution
without a C compiler. Record these choices when comparing timings.
Compilation and virtual startup warmup are reported separately. The driver
warms initialization and continuation using private stopped and moving targets
before initializing the recorded plant.

`solverTiming` measures accepted NLP solves, including all solve attempts in
an accepted call. `timing` measures full controller calls, including rejected
calls. Both exclude startup warmup and offline plant simulation. Full-call
measurements include inference, preparation, solve and acceptance. The acceptance target is a maximum of
100 ms per complete call. The driver also counts misses of the 50 ms control
period. The solver checks its time limit at interruptible points.
Simulation does not inject computation delay into the plant.
The compact controller uses `initializationSolveSeconds` for startup and
encounter admission and `maximumSolveSeconds` for continuation.

## Information and actuation interface

```matlab
[command, predictedInput, prediction, state] = ...
    collisionAvoidanceController(block, [], referencePath, cfg, previousState);
```

`block.kind` is `"jointSensorBlock-v1"`. It contains `time`, `heldInput`
(the preceding `[steeringRadians; signedForceRatio]`) and all consecutive
sensor readings in `samples`:

| Field | Units and meaning |
| --- | --- |
| `time` | Absolute sensor time, s |
| `position` | Position-only GNSS, 2-by-1 m |
| `acceleration` | Gravity-compensated body acceleration, 2-by-1 m/s² |
| `yawRate` | Gyro yaw rate, rad/s |
| `relativePosition` | Radar position in the ego frame, 2-by-1 m |
| `relativeHeading` | Optional perceived target yaw relative to ego, rad. The simulator supplies it on detected stationary targets. |
| `radarAvailable` | Detection flag; absent values are ignored |

Initialize with `previousState=[]`, one boundary reading, and
`block.initialHypotheses`. Each hypothesis contains:

- `ego`: `[x;y;yaw;vx;vy;r]`.
- `target`: `[xT;yT;yawT;VT;AT;betaT;lrT;halfLength;halfWidth;offsetX;offsetY]`,
  or `[]` for a target-free contract.
- `parameters`: persistent positive `[CfScale;CrScale;muFrontScale;muRearScale]`.
- `sensorBias`: persistent `[GNSS(2);IMU(2);gyro;radar(2)]` offsets.

Hypotheses and their correlations persist through conditioning; their count
is not an optimization-trajectory count. The experiment driver starts with an ego-only prior. Avoidance starts after
NRMM has produced a full target estimate. The independent plant supplies
sensor readings and evaluates the executed motion.

On continuation, supply every reading from the preceding hold. The hold must
contain an even integer number of sensor periods. Do not reset initial
information. Acceleration measurements use the preceding actual input. Radar
dropout preserves target obligations and latent motion parameters. An empty
posterior or inconsistent input history is reported explicitly.

## Planning and acceptance

Endpoint control variables interpolate into a complete sequence of held
commands. Constraints apply to those actual inputs and their increments.
Collision checks use the rectangle distance dual at the control boundaries.
A candidate must pass nonlinear replay for every retained member, including
terminal membership and its continuation. CasADi/IPOPT minimizes the
sum of stage deficits under the inherited cap. A shifted plan must pass the same checks on the updated information.

## Tests and comparisons

```matlab
addpath('scripts'); setupJointNlpSolver;
results = runtests({'tests/compactPredictiveControlTest.m', ...
    'tests/rawSensorContractTest.m','tests/nonlinearOutputFeedbackTest.m', ...
    'tests/collisionAvoidanceControllerConfigTest.m','tests/controllerSourceBudgetTest.m'});
assertSuccess(results)
```
