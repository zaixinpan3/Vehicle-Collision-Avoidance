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

## One covariant high-gain observer

One first-order filter runs twice for each ego input and four times for radar.
These eight planar vectors give the [minimum filter dimension](ALGORITHM.md#minimum-dimension-of-the-conditional-filters)
for smooth, exact evaluation of the full family of conditional estimates
when the three sensor histories can vary independently. The count excludes
heading estimation, intersample prediction and uncertainty propagation.

We filter GNSS positions in world axes and IMU accelerations in body axes.
Each assumed ego heading gives a position and a velocity.
A heading correction aligns the two vector pairs when the lateral
velocity is informative. Without excitation or a valid lateral cue,
straight cruise preserves the heading ambiguity. Radar never feeds back
into the ego stage.

The radar stage removes the target turn from the course derivative
by subtracting $\kappa J\rho$ from the course vector, where $J$ rotates
a planar vector by 90 degrees counterclockwise. A
[single integral identity](ALGORITHM.md#one-identity-generates-the-conditional-rows)
gives three conditional rows. The first two use the current radar
fix to test motion. The last two test it using only the four stored
moments. Both residuals cancel a common translation and may have
correlated errors.
For each motion angle, projection onto a line segment gives the nominal
turn. The current speed, acceleration and curvature bounds limit the
segment before the position and velocity readout. A local search from
straight cruise stops when the residual ceases to decrease or the step
vanishes. The default limit is ten evaluations.
The controller projects the historical residual through the joint
moment shape. It then restricts each surviving turn interval using
the first two rows, the same shape and the current fix bound. The
forecast uses both tests and retains the full four-moment enclosure.
Rebuild local observer binaries with `addpath('scripts'); buildNrmmObserverKernel`
after changing these readouts.
The point fit cannot rule out alternative courses
or absorbing stops. The controller intersects the forecast with
measurements and preserves the accepted control tail.

The [same turn identity](ALGORITHM.md#two-positions-constrain-one-turn)
also links two radar fixes. For a turn of at most half a revolution,
the chord length and signed curvature bound one angle. Adding that
angle to the chord bearing bounds the final course. The angle also
converts chord length to distance traveled, which constrains speed
and acceleration while the target is moving. A stopped branch keeps
the course reached at its own stop. Both the target tracker and the
raw sensor update use `covariantHighGain.chordBounds`.

`config/nrmmTrackingConfig.m` sets the ego and target poles to 2.5 and
6 per second in both sampled interfaces. `estimator/covariantHighGain.m` defines
both stages and their common parameters. `estimator/onlineNrmmTrackingRuntime.m` provides both
sampled interfaces. The synchronized standalone experiment uses joint
RK4 with intersample position prediction. The controller processes
completed sensor holds. It propagates the two transformed ego errors
through each GNSS chord and the measured yaw increment. It projects
the velocity estimate first onto the IMU reachability disk and then
onto the box allowed by the tire forces. Both projections preserve an
estimate that already satisfies the constraints. The controller
transports the four target vectors in a basis with unit translation
mass. The shape matrix and channel radii retain joint information
for footprint prediction. They remain available even when the nominal
motion estimate is ambiguous. The standalone experiment uses broader
physical bounds. Its point errors do not measure controller coverage.

The [closed-loop checks](report/JORDAN_OBSERVER_PREDICTIVE_OCCUPANCY.md#validation-after-adopting-the-joint-observer)
found a road departure and failed cruise recovery in the 8 m/s stopped-lead
encounter despite positive sampled clearance. A separate braking-lead test
also failed its check of which plan supplied the renewed horizon.

Run `addpath('scripts'); buildNrmmObserverKernel` after changing kernel
sources. `nrmmHighGainDecodeMex` and its MATLAB implementation evaluate
the same readout. The online runtime rejects other observer designs.
The structured-gain and reproduced Sharma studies have isolated comparison
entry points. To include their optional native kernels, run
`buildNrmmObserverKernel(IncludeComparators=true)`.

## Run an experiment

The tested environment is MATLAB R2026a with external CasADi 3.8.2 and IPOPT.
The default generated-C compiler is Clang at `-O0`; GCC and `cc` are also
selectable. Solver distributions and compiled kernels stay outside the
repository. Only the structured research comparison needs YALMIP and SeDuMi.
The scenario driver prepares its shared target design before timing controller calls. Load the
external CasADi installation once per MATLAB session:

```matlab
addpath('scripts');
setupJointNlpSolver; % Optional installation path, or CASADI_PATH.
result = runJointOutputFeedbackScenario( ...
    Scenarios=["headOn","intersectionCrossing"], Speeds=8, Frames=160, ...
    OutputDirectory=string(tempname));
```

The 80 Hz replay uses the same bounded sensor draws with and without
the lateral heading cue. It reports one-second target center error in
the frozen ego frame. The regular scenario uses the same observer.

```matlab
addpath('scripts','estimator');
runOnlineNrmmComplexManeuverScenario('Plot',false, ...
    'NoiseModel','boundedUniform','Seed',7);
[summary,trials] = benchmarkCovariantHighGain();
```

For the steering challenge, run the stricter qualification separately.

```matlab
addpath('scripts')
setupJointNlpSolver
challenge = runCollisionThreatValidation(Speeds=[8 15 20], ...
    Frames=160, RandomSeed=20261107, OutputDirectory=string(tempname));
```

The challenge requires a replayed in-road bypass and an independent
[maximum braking audit](scripts/maximumBrakingCollisionBaseline.m).
The latter must detect contact and satisfy the nominal longitudinal
order argument for a straight target ahead with overlapping lateral
projections. A collision under one braking policy alone leaves crossing
traffic unqualified. These offline checks cannot supply online controls.
The challenge also checks the ego footprint against the road at all 41
plant replay samples per hold. A departure fails the experiment even
with positive vehicle clearance.

The challenge enables `outputFeedback.earlyHandoff` and sets a capacity
of 240 holds (12 s at 50 ms) unless configured otherwise. A preview
exceeding capacity is refused. A valid stored encounter suffix remains
available for execution if the new preview exceeds capacity. The regular scenario driver keeps
the original mode for comparison. At acquisition the new mode skips
optional tracking work once replay verifies zero loss. During subsequent
updates the controller keeps its fixed-cruise reference. If all target
estimates are behind the ego and the previous accepted plan has zero
loss, it tries two nominal commands followed by the existing terminal
law. Only a fresh check of all labels, terminal membership, actuator
limits and comparison with the original suffix can replace the longer plan. A failed
attempt returns to the ordinary window with the entire suffix available.
The short prefix limits the number of freely chosen commands. The terminal
test can still predict beyond it. The trace records `earlyHandoffAttempted`
and identifies accepted short plans by `predictionWindow.source` equal
to `"earlyHandoff"`. The nominal handoff remains a model assumption.

The complete encounter suite also includes cases where braking can suffice.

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
With 24 knots the full search has 48 actuator variables. The
[reduced admission solve](#choosing-control-directions-at-admission)
can use fewer. Each stage slack equals its positive clearance deficit
after algebraic elimination.

`outputFeedback.nlpCompiler` selects `"clang"`, `"gcc"`, or `"cc"`;
`nlpCompilerOptimization` selects levels 0--3. `nlpJit=false` permits execution
without a C compiler. Record these choices when comparing timings.
Compilation and virtual startup warmup are reported separately. The driver
warms initialization and continuation using private stopped and receding
targets. Additional ordinary calls with approaching and laterally offset
targets exercise changes of the active constraints. These extra probes
use at most two periods of initialization search budget, even in offline
tests with longer allowances. All private trajectories are discarded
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
A new candidate must pass nonlinear replay for every retained member, including
terminal membership and its continuation. CasADi/IPOPT searches for zero
shortfall and for reductions in common shortfall area. The controller ranks
eligible replays by a certified positive gap first, then by area, then by
distance from the fixed cruise command. New extensions and refinements
undergo full replay. The controller also keeps the original suffix in its
certified coordinates.

### Choosing control directions at admission

The full sequence of held commands is $u=u_g+(M\otimes I_2)(z-z_g)$.
Here $u_g$ is the single planner rollout, $z_g$ its knot values and $M$
the interpolation matrix. This preserves every command between knots at
zero correction. The following reduction applies at first detection when
the guide needs a clearance or terminal correction. The existing arc
proposal still goes first for a moving lead with a clear driving prefix.

The scalar PCBF is nonnegative. Start by seeking a plan with
zero deficit. At the current knots linearize the signed swept-clearance,
physical-domain and terminal inequalities and include the actuator and
rate limits. Write these rows as $A p\le b$. The smallest change in the
held-input tracking metric solves

$$
\min_p \tfrac12\|Rp\|^2 \quad\text{subject to } Ap\le b,\qquad
R^\top R=h(M^\top M)\otimes\mathrm{diag}(\delta_{\max}^{-2},1).
$$

Normalize each nonconstant row of $AR^{-1}$ and its right-hand side by
the row norm to obtain $D y\le d$ with $y=Rp$. For supporting rows $S$,
stationarity and complementary slackness give

$$
(D_S D_S^\top)\lambda=-d_S,\qquad
y=-D_S^\top\lambda,\qquad \lambda\ge0.
$$

Adding the most violated row and dropping multipliers that reach zero
keeps the linear solve small. The controller checks the result against
every original row. This characterizes the feasible tangent projection
only. The nonlinear problem can need other directions. A singular system,
failed check or exhausted exchange limit leaves the other proposals
available within the call budget.

The controller tries the projection plus half the same displacement
when the actuator limits permit it, otherwise the projection alone.
It refreshes the tangents up to three times. Let $Q$ span the accumulated
supporting normals in whitened coordinates with orthonormal columns.
After validating a promising point $z_c$, the controller can spend one
IPOPT iteration on

$$
z=z_c+P v,\qquad P=R^{-1}Q,\qquad
\min_v \tfrac12\|v+P^\top\nabla J_{\rm nom}(z_c)\|^2
$$

with the nonlinear zero-deficit, domain, terminal and actuator inequalities.
The objective is the fixed-cruise cost up to a constant in the implementation's
half-squared norm convention, since $P^\top R^\top RP=I$. Only the columns
of $(M\otimes I_2)P$ need sensitivity propagation. The forward rollout
still uses the complete input sequence. A zero-deficit replay attains the
area lower bound. A positive-deficit iterate can improve the separation
guarantee even when its area is larger.
The controller retains the replayed point if the iteration is too costly
or fails to improve it. Continuation still stores and shifts the full fine
sequence independently of this basis.

The trace reports the full knot dimension in `nlpVariables`,
the accumulated rank in `normalCorrectionRank` and the dimension actually
passed to the reduced IPOPT call in `normalCorrectionVariables` (zero if
skipped). `normalCorrectionAccepted` records a replayed projection and
`normalCorrectionImproved` records a better incumbent from that solve.

### Replay and deficit accounting

The same density supplies area $B$ and peak $Q$. From admission onward
the [selection rule](ALGORITHM.md#preserving-positive-separation-across-updates)
compares $(\mathbf 1_{\{Q\ge d_*\}}, B, J_{\rm nom})$ lexicographically.
A peak strictly below the design clearance $d_*$ certifies a positive
represented gap. Equality leaves contact undecided. If no replay certifies
separation, the smallest eligible area wins, with cruise cost breaking ties.

The [stored score](ALGORITHM.md#the-stored-plan-barrier-and-the-optimal-values)
is $V_s=B+Td_*\mathbf 1_{\{Q\ge d_*\}}$ in meter-seconds.
The fixed bound $T$ is the sample period times the finite
`controller.maximumHorizonSteps`, by default 1,200 holds or 60 s.
The planner still chooses a shorter preview from the scenario.
Changing the bound during an encounter invalidates continuation.
A changed clearance requires fresh validation.

At updates compare the original suffix and new valid replays. Within a
class a larger area loses. A separating candidate beats an inconclusive
suffix even when the area increases. This can happen at most once in an
encounter. The label identities, observation cuts, bias and motion
parameters and terminal conditions still apply. Label totals are
diagnostics. Explicit common and paired caps in `validateInputSequence`
remain available for offline comparisons with earlier policies.

`state.storedPlan` retains the original numerical entry descriptions,
hold traces, controls, densities and terminal witnesses. Sensor conditioning
and the applied input check precede the shift. Only surviving labels
continue. If the search budget is already exhausted, the controller
can execute the original suffix without a new nonlinear replay. At its
handoff the invariant continuation supplies the command. Suffix reuse
assumes valid coverage, executable controls and a realizable terminal law.
The sampled implementation leaves continuous coverage and physical
handoff invariance unproved. Older states without the stored witness
require replay. Empty information or a mismatched command still fails.

The fixed reference is piecewise constant on the fine control clock.
Tracking comparisons pad the shorter maneuver with its zero terminal
command through the longer handoff. The rest of the nominal cost cancels.
The metadata field `pcbfValue` now gives the scalar score in meter-seconds.
`remainingDeficitMeterSeconds` gives $B$ and `state.pcbfDeficit` remains
the sum of the hold means. `suffixScoreMeterSeconds` and
`positiveAreaJumpMeterSeconds` describe the comparison. The scenario
output `barrier.encounters` reports the maximum score residual after
charging the executed density, jump counts, first separation, and
sampled shortfall integrated on 41 plant replay nodes per hold.
`originalSuffixUsed` distinguishes the retained witness from a replay
of the same commands. `minimumCandidateAreaMeterSeconds` includes the
original suffix where available.

The diagnostic fields are `inheritedPeakDeficitMeters`, `positiveGapRequired`
and `peakDeficitMeters`. Independent `validateInputSequence` replay takes
the same requirement in `budget.requirePositiveGap`. In each hold the
dual witnesses share a quadratic term. The maximum of their clipped
minimum occurs at an endpoint, a witness switch or a quadratic vertex.
For one surviving label, the controller integrates all holds in a batch.
It splits at affine witness crossings, then at the roots of the winning
quadratic against zero and the cap. The mean of an unclipped piece of
width $w$ is its midpoint value plus $c w^2/12$ for quadratic coefficient
$c$. Multiple labels still use the full pointwise maximum.
The scenario trace subtracts this peak over all holds and members from
the design clearance to give `representedGapLowerMeters`. A nonpositive
bound leaves contact undecided. Numerical replay alone does not verify
the continuous coverage or terminal handoff assumed in the proof.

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
Plant replay reports measured gaps separately.

## Tests and comparisons

```matlab
addpath('scripts'); setupJointNlpSolver;
results = runtests({'tests/compactPredictiveControlTest.m', ...
    'tests/rawSensorContractTest.m','tests/nonlinearOutputFeedbackTest.m', ...
    'tests/collisionAvoidanceControllerConfigTest.m','tests/controllerSourceBudgetTest.m'});
assertSuccess(results)
```
