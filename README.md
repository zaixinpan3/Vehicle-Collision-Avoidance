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

The raw-sensor controller matches inertial and body displacements to correct
ego heading on SO(2). The body velocity integrates IMU acceleration and the
physical gyro, constrained by the held-input force and momentum bounds.
A filtered GNSS displacement and an acceleration allowance bound speed magnitude.
Straight cruise supplies a heading reference when velocity is informative.

The target observer propagates four planar gamma moments in a Jordan chain at
one repeated pole (6 per second) and a joint deterministic shape matrix. The
quadratic phase of constant-curvature, constant-tangential-acceleration motion
gives a division-free complex identity for two dimensionless motion parameters.
Its real cubic supplies nominal candidates. For a fixed parameter pair the
adjusted rows give a polynomial inverse even when either row loses its
velocity coefficient. The radar chord contributes only the Jordan mass
missing from each propagated channel. Signed row bounds use the smaller
of the joint shape support and the sum of channel radii weighted by
absolute coefficients. Projecting the joint ellipsoid
onto the same identity gives a quadratic inequality in the normalized turn
rate at each normalized acceleration. The decoder encloses complete parameter
intervals, including unresolved branches. The PCBF uses physical speed,
tangential acceleration, curvature and course to predict footprint motion.
A declared constant-speed domain also supports the two-moment ratio.
The footprint recheck projects position and each rotating corner together
on tiles of the velocity disk. It keeps the independent heading bound near
zero speed. Stopped headings remain in the physical prior.

After changing observer sources, run `addpath('scripts'); buildNrmmObserverKernel`
to refresh the optional MEX kernels. The four-moment decoder uses the V2
interface with channel radii. Without that binary it uses MATLAB.

The static decoder uses the current moments and radar fix. The target filter
has no measurement window, periodic reset or online trajectory inversion.
The PCBF also retains its physical measurement constraints, forecast
intersection and accepted control tail. The continuous derivation and
conditions for the exact information update are in [ALGORITHM.md](ALGORITHM.md).

## Run an experiment

The tested environment is MATLAB R2026a with external CasADi 3.8.2 and IPOPT.
The default generated-C compiler is Clang at `-O0`; GCC and `cc` are also
selectable. Solver distributions and compiled kernels stay outside the
repository. The geometric observer uses a single repeated KKL pole. The explicit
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

For a paired open-loop observer comparison, use the same bounded sensor draws.
The returned estimate includes component radii, update times and the indicator
for use of the four-moment identity.

```matlab
addpath('scripts','estimator');
for design = {@synthesizeNrmmObserverGains, @geometricObserverDesign}
    runOnlineNrmmComplexManeuverScenario('Plot',false, ...
        'NoiseModel','boundedUniform','Seed',7,'DesignFunction',design{1});
end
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

The neutral terminal check can also accept small lateral motion at cruise.
For each physical member it tests the eight slope and speed vertices with a
4 m yaw weight, cone slope at most 0.03, longitudinal speed cap at most
24 m/s and decay rate at most 2 per second. The low-speed neutral branch
relaxes both transverse states at the inverse lag, so the continuous blend
shares the decay inequality. A reset to rest leaves pose unchanged. The
fixed normal must separate the entire continuation, using either a
nonclosing straight target or a bound on remaining material-point travel.
Other terminal checks remain available. Handoff, sampled propagation and
the first-variation tubes still carry modeling assumptions. The continuous
proof does not establish recursive feasibility of the numerical controller.

For each accepted encounter plan, `rootDeficitBoundMeters` evaluates the
common density at the start of the first hold. With this bound q, remaining
area B in meter-seconds and design margin d in meters, the diagnostic
`conditionalClearanceRateLimitMetersPerSecond` is
`max(0,(d^2-q^2/2)/B)` for positive B and infinity for zero B.
A uniform clearance rate strictly below this limit excludes contact under
the coverage, recovery and budget assumptions in [ALGORITHM.md](ALGORITHM.md).
The controller recomputes the threshold after conditioning. It never infers
a rate from sampled gaps or uses the diagnostic to accept a plan.
The scenario trace reports `representedGapLowerMeters` using the largest
pointwise cap over all member holds. A nonpositive forecast bound leaves
contact undecided. Plant replay reports measured gaps separately.

## Tests and comparisons

```matlab
addpath('scripts'); setupJointNlpSolver;
results = runtests({'tests/compactPredictiveControlTest.m', ...
    'tests/rawSensorContractTest.m','tests/nonlinearOutputFeedbackTest.m', ...
    'tests/collisionAvoidanceControllerConfigTest.m','tests/controllerSourceBudgetTest.m'});
assertSuccess(results)
```
