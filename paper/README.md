# Draft manuscript

`manuscript.tex` is the IEEE Transactions-style draft titled
"A Predictive Control Barrier Function for Vehicle Collision Avoidance With
Nonlinear Relative Motion Estimation". It states the output-feedback control
problem and the conditions under which its scalar score guarantees
physical separation.

Compile from this folder:

```bash
latexmk -pdf -interaction=nonstopmode -halt-on-error manuscript.tex
```

The derived `manuscript.pdf` is the readable draft. Remove build
intermediates with `latexmk -c manuscript.tex`.

## Algorithm specification

The continuous-time derivation is maintained in
[ALGORITHM.md](../ALGORITHM.md). The manuscript follows the effect
of ego velocity error on the target estimate and on the maneuver
the controller can certify. The paper assumes positive target speed
through handoff and requires a covering, invariant terminal continuation.
The implementation also handles stationary targets and braking to rest.
The numerical notes below include those additional cases.

- Section II derives relative motion from the ego and target dynamics
  and specifies the sensor outputs.
- Section III filters the three sensor streams in parallel. All motion
  hypotheses share eight planar stages and use a common candidate
  velocity in the conditional readouts.
- Section IV converts error bounds into admission-position disks.
  Theorem 1 places the updated joint cover inside the first prediction.
- Section V derives a continuous distance dual. Lemma 1 combines at most
  two disk inequalities for each common-normal query. The segment uses
  both endpoint polygons and one witness. Proposition 1 bounds the
  intervening shortfall.
- Section VI derives the sharp offset in Proposition 2. Theorem 2 proves
  a trajectory-wise inequality for the stored score without attainment.
  Proposition 3 gives invariant levels for the design margin and strict
  separation. Corollary 1 treats attained area minima independently.
- Section VII compares new certified maneuvers with the unmodified suffix.
  Tracking includes the neutral tail across different handoff times.
- Sections VIII and IX describe pending comparisons and conclusions.

Appendices A–E cover the filter moments, heading information, terminal
continuation, cumulative and peak shortfall, and the scope of exactness
for a common normal.

## Numerical evidence and implementation scope

### Two-disk certificate in Section V

Run the geometry checks from the repository root.

```matlab
results = runtests('tests/diskClearanceTest.m');
assertSuccess(results)
```

`predictiveSafetyGeometry.diskClearance(centers,radii,first,last)`
takes a nonempty intersection of disks and two full-dimensional
endpoint collision polygons. Each column of `centers` is a position
in meters, with a corresponding entry in the row vector `radii`.
The endpoint arrays contain vertices of the two collision polygons
in the same admission frame. Their convex hull supplies the support
for the smaller endpoint gap. The returned weights, normal and two
gaps precede the acceleration allowance in Proposition 1.

The routine starts with the smallest disk and adds a disk violated
most by the current candidate point. In separation, a feasible nearest
point attains the dual bound and ends the search. Otherwise the routine
can visit all pairs. Each new disk is compared with the preceding ones.
Containment reduces to one disk, and external tangency to one point.

For a lens, the supporting point lies on a circular arc or at a vertex.
A single disk suffices on an arc. At a lens vertex the weighted center
lies where the supporting ray meets the line of centers. Test the edge
normals of the endpoint hull and the ray from the closest hull point
to each external lens vertex. To see completeness, away from a hull
edge and with both weights positive, the exposed points are locally
fixed vertices $p$ and $z$. A local maximum of $n^\top(p-z)$ on the
unit circle requires $n$ parallel to $p-z$ with positive projection,
which makes $z$ the closest hull point. If $p=z$ the value is constant
until a hull edge or a single disk becomes active. This includes
oblique separation and preserves a signed bound in overlap.

This is a standalone floating-point geometry check. It has no outward
rounding guarantee. An unresolved intersection cannot authorize pruning.
The sampled estimator and online solver still use their existing
forecast and replay paths. The closed-loop comparisons in Section VIII
remain pending.

### Weighted observer geometry

Run the independent projection checks from the repository root.

```matlab
results = runtests({'tests/weightedObserverTest.m','tests/geometricObserverTest.m'});
assertSuccess(results)
```

`covariantHighGain.weightedSection` accepts a conditional complex
three-vector, motion angle, turn, weighted radius and scaled horizon.
It returns the motion disk, the affine conditional position center
and the future disk. A negative squared budget indicates an empty
section. The test uses 10,000 QR projections with seed 20261215 and
checks the straight-motion example, a tangent section and braking
through the absorbing stop.

`covariantHighGain.radarTurns` takes the four complex moments, a fixed
motion angle, a bounded turn prior, a common companion radius and a
radar disk. An optional seventh argument supplies the first-pair
radius. With that radius the method intersects both intervals.
Each endpoint tangent cuts the weighted interval from outside.
The iteration limit may leave extra turns. A reversed interval means
the slice was excluded. The tests use seed 20261216 for 10,000 direct
constrained least-squares comparisons, including equality at the
minimum cost. A separate case has a constant residual and a moving
position center.

`covariantHighGain.historyRows` returns constant and linear columns
in turn. `advancePairRadius` integrates the scalar inequality for a
constant forcing bound over one moving step. `pairPosition` gives the
conditional center and squared radius for fixed motion. The tests use
1,000 random sections with seed 20261217 and the exact false-turn example.
The analytical reduction of 73.54% uses the joint constraints in
Appendix B at a fixed motion. It does not measure a change in the
sampled controller.

For sampled data, `jordanMomentConsistency.project` with the current
state bounds both residuals directly on the propagated history shape.
The three-argument form isolates the history-only comparison. For each
ratio cell, the first-pair row variation follows from its quadratic
Taylor expansion. The support at the midpoint uses both endpoints of
each prior turn segment. Both the decoder and forecast use this cut.
Rebuild locally generated kernels with `addpath('scripts'); buildNrmmObserverKernel`
before comparing native and MATLAB runs.

### Direct projection in Section VII and Appendix G

The four-filter shape in `covariantHighGain.initializeTarget`,
`transport`, `stepMatrices` and `advanceTarget` bounds history errors.
A stop changes the readout while the history continues. The tests cover
a stop inside a sample, the diagonal straight-motion example, curved
braking, a singular shape, multiple cells and 10,000 projections with
an eccentric radar disk (seed 20261215). The random test varies time,
normal and compatible states for one Hermitian shape.

`jordanMomentConsistency.forecastLower` uses complex unit normals and
absolute times from the forecast root. `momentFootprintLower` adds the
least rotated physical corner. On positive-cap holds, `localHoldDensity`
compares this gap, including ego uncertainty, with the box gap at both
endpoints for each of the three existing witnesses. The dual points
toward ego, so the target takes the opposite normal. The eight density
columns, shifted certificate, terminal decisions and solver dimension
are unchanged. This query runs in MATLAB outside the forecast MEX kernels.

To repeat the paired diagnostic, use the setup below. Run `headOn`,
`acceleratingHeadOn` and `trafficHeadOn` with `RequireSteering=true`,
then `intersectionCrossing`, `turningCrossing` and `hardBrakingLead`
with `RequireSteering=false`. Each group uses 8 m/s, 160 frames per
scene, seed 20261107, default warm-up and the joint metric. For every
evaluation of `localHoldDensity`, count finite direct endpoint gaps and
those exceeding the unmodified support by more than 1e-8 m. Recompute
the density on identical arguments with the direct maximum omitted.
Compare `predictiveSafetyGeometry.commonDensity` per label and hold
at the same tolerance. These are normalized integrals in meters.
Multiply by the 0.05 s hold duration to obtain meter-seconds.
Count all calls, including warm-up and rejected or repeated proposals.
The solver time budget affects counts. The separate road-departure
observation occurred while other MATLAB workloads ran. The isolated
repeat used the same three oncoming cases and seed.

### Forecast comparison

The three-arm comparison predates directional projection. Use revision
`43fa5da` for the three-arm comparison below.

The live forecast uses the four-moment shape directly. Its radius can
vary with turn. `jordanMomentConsistency.predictionModel` excludes
cells with disjoint position and radar disks, accounting for separate
cell errors. `forecastRadius` applies the conditional velocity bound
to resolved physical sections. The planner intersects the resulting
projections with the existing center and footprint bounds. Unresolved
forecasts keep a travel bound. Neither forecast selection nor a radar
cut changes the PCBF budget, terminal law or suffix acceptance test.

Run from the repository root. Rebuild the forecast MEX kernels after
changes to either method. The source and generated implementations
must agree. The three arms change the forecast only. The observer,
radar history and marginal motion bounds remain active in all arms.

```matlab
addpath('scripts')
setupJointNlpSolver
buildNrmmObserverKernel
addpath('solver/nrmm')
scenes = ["headOn","turningCrossing","acceleratingHeadOn","trafficHeadOn"];
folder = string(tempname);
for arm = ["joint","prior","euclidean"]
    metric = arm;
    if arm=="prior", metric="joint"; end
    cfg = struct('controller',struct('jointMomentPrediction',arm~="prior"), ...
        'target',struct('momentMetric',metric));
    campaign = runJointOutputFeedbackScenario(Scenarios=scenes,Speeds=8,Frames=160, ...
        RandomSeed=20261107,ControllerConfiguration=cfg,OutputDirectory=fullfile(folder,arm));
    radius=[]; gap=[]; ms=[]; clearance=[];
    for run=campaign.results
        data=jsondecode(fileread(run.source));
        assert(string(data.outcome)=="completed" && numel(data.trace)==160)
        f=[data.trace.forecast];
        radius=[radius,f.oneSecondCenterRadiusMeters];
        gap=[gap,f.representedGapLowerMeters];
        ms=[ms,1000*[data.trace.controllerCallSeconds]];
        clearance=[clearance,data.minimumReplayClearanceMeters];
    end
    disp(arm)
    disp([nnz(isfinite(radius)),mean(radius,'omitnan'),median(radius,'omitnan'), ...
        min(gap),min(clearance),median(ms),nnz(ms>50)])
end
```

The reported radius is the largest center-box half-diagonal across
labels at a decision with stored one-second boxes. The represented
gap is the clearance threshold minus the accepted density peak.
The plant gap is sampled independently. The time budget can alter
the accepted controls between runs.

For the paired diagnostic, a separate joint run supplied each active
posterior to `localCompactPlanningMembers` before intersection with
previous forecasts. At the call to `predictionModel`, retain the
chain, bandwidth, limits, yaw-rate bound and rest flag. Use the same
one-second nominal center from `predictTarget(coverRoot,1)` for both
evaluations. Compare `forecastRadius` with the current and pre-radar
versions of both methods (revision `8bf536a`). For each disk of radius
`r`, intersect both marginal axis intervals from `targetMotionEnvelope`
without the moment field with `[-r,r]`. The reported comparison used
415 paired snapshots and a tolerance of 1e-8 m. It measures fresh
bounds before shifting or replanning.

### First detection and timing

The measurements use controller revision `8c7f596`. To repeat the
four runs, start MATLAB in the repository root with CasADi available.

```matlab
addpath('scripts')
setupJointNlpSolver
campaign = runJointOutputFeedbackScenario( ...
    Scenarios=["headOn","intersectionCrossing","hardBrakingLead","turningCrossing"], ...
    Speeds=8, Frames=160, RandomSeed=20261107, OutputDirectory=string(tempname));
callMs = [];
for i = 1:numel(campaign.results)
    data = jsondecode(fileread(campaign.results(i).source));
    callMs = [callMs, 1000 * [data.trace.controllerCallSeconds]];
end
ordered = sort(callMs);
assert(numel(ordered) == 640)
percentilesMs = ordered(ceil(numel(ordered) * [0.50 0.95 0.99]))
misses = nnz(callMs > 50)
```

The pooled order statistics were 11.255, 24.417 and 35.420 ms.
One call took 52.114 ms. The call times exclude startup and independent
plant integration. Machine load can change which proposals fit
within the time budget. The ranks 5, 4 and 1 describe the accumulated
projection directions. Only the turning crossing used the optional
IPOPT refinement, with one decision variable. The hard-braking lead
used the arc proposal.

### Steering challenge

Use the same MATLAB setup. The validation driver sets a 240-hold
capacity and requires an independent bypass and a longitudinal
infeasibility check. The ordinary mode runs first.

```matlab
names = ["headOn","intersectionCrossing","hardBrakingLead", ...
    "turningCrossing","acceleratingHeadOn","trafficHeadOn"];
for mode = [false,true]
    cfg = struct('outputFeedback',struct('earlyHandoff',mode));
    paired{1+double(mode)} = runCollisionThreatValidation(Scenarios=names, ...
        ControllerConfiguration=cfg, OutputDirectory=string(tempname));
end
fast = runCollisionThreatValidation(Speeds=[15 20], ...
    Scenarios=["headOn","acceleratingHeadOn","trafficHeadOn","stoppedLead"]);
stationary = runCollisionThreatValidation(Speeds=25,Scenarios="stoppedLead");
```

The default seed is 20261107 and each admitted run has 160 holds.
Exclude `unqualifiedScenario` from controller outcomes. The ten
qualifying runs comprise the three oncoming cases at 8, 15 and
20 m/s and the stationary lead at 25 m/s. A separate repeat of
`trafficHeadOn` at 20 m/s is excluded from the pooled counts.
For each completed run, sum `metadata.horizonSteps` only where
`metadata.collisionTargetActive` is true. Count accepted short
plans using `metadata.predictionWindow.source == "earlyHandoff"`.
Timing includes all calls, including those before detection.

### Separation at admission and through a braking stop

Run the following from the repository root with CasADi available.

```matlab
addpath('scripts')
setupJointNlpSolver
assertSuccess(runtests('tests/storedPlanBarrierTest.m'))
```

The admission fixture starts at 8 m/s beside a parked target at
$(-1,2.02)$ m with two 2 m wide vehicles and a design clearance of 0.10 m.
With JIT disabled and four main IPOPT iterations allowed, the area-first
controller at `d1cffcb` selected an area of 0.034515 m·s and a peak of
0.111534 m. Separation-first selection gave 0.043667 m·s and 0.096757 m,
respectively, for a represented gap bound of 3.24 mm. The runs evaluated
different numbers of candidates. The new run also compared a cheaper
replay on the same call. A negative lower bound alone cannot establish
physical overlap.

In the raw-sensor fixture the ego starts at 8 m/s. A target initially
at $(-2.8,1.96)$ m brakes from 0.55 m/s at 4 m/s² to rest at 0.1375 s.
The position interval retained 2 mm of width along the first axis.
At 0.15 s the observer still allowed moving and stopped alternatives.
By 0.20 s its speed upper bound had reached zero. The test sets the
continuation budget to $10^{-12}$ s to expire the search before a new
solve. It checks the shifted commands, remaining area, gap bound and
terminal membership with neutral input.

A separate fault injection used a temporary copy of
`solvePredictiveControl.m` with `options.ipopt.max_wall_time=1e-9` at
construction of `projected_fiala`. In eight repeats of the same fixture
with 50 ms allowed at 0.15 s, five reached IPOPT and returned
`Maximum_WallTime_Exceeded`. Three did not start the solver. All eight
kept the complete sequence of suffix commands and passed the numerical
terminal check. In the five timed-out solves, fresh replay of those
commands supplied a tighter certificate. Its area was 0.005744 m·s
against 0.007253 m·s remaining, with residual −0.001509 m·s.
Four of eight calls exceeded 50 ms. Production solver settings were unchanged.
The expired-search regression separately exercises the original stored
witness without replay, including execution into terminal continuation.

### Comparing selection rules on the same candidates

The `aSeparatingReplayCanExceedBothLegacyAreaLimits` regression uses the
first two 60-hold sequences in the table below. Treat the second as the
suffix. With a fixed 60 s bound and 0.10 m clearance, its score is
6.058898 m·s. The straight sequence scores 0.059447 m·s. Minimum area and
separation with an inherited area cap both keep the turn. The scalar
barrier selects straight travel and gains a 0.04 m represented gap at an
extra cost of 0.000549 m·s. Both candidates passed numerical replay.
This comparison holds the candidate set fixed.

A separate deterministic closed-loop search used the same 8 m/s ego
and 2 m widths. For a parked target, vary initial longitudinal position
from −3 to 6 m in 1 m increments and lateral position over 2.005, 2.010,
2.015, 2.020, 2.025, 2.030, 2.040 and 2.050 m. Supply exact initial
hypotheses and use JIT off, four main iterations and initialization and
continuation budgets of 3 and 0.1 s. Advance the physical member on
12.5 ms sensor steps and update every 50 ms up to five times or until
separation. No positive jump above 1e-10 m·s was observed over 80 starts
and 163 decisions. A second search at the same 80 positions used
initial target speeds of 7.5 and 0 m/s as two hypotheses for the
parked target. Over at most three updates per start it produced
175 decisions with no positive jump above the same threshold.
Neither search established whether a shrinking radar uncertainty
set can trigger such a switch in closed loop.

### Closed-loop numerical checks

Run from the project root with the usual solver setup.

```matlab
addpath('scripts')
setupJointNlpSolver
cfg = struct('outputFeedback',struct('maximumSolveSeconds',1,'initializationSolveSeconds',2));
runJointOutputFeedbackScenario(Scenarios=["hardBrakingLead","trafficCrossing"], ...
    Speeds=8,Frames=120,RandomSeed=20261107,ControllerConfiguration=cfg, ...
    OutputDirectory=string(tempname));
```

| Scenario | Active holds | First separation (s) | Min sampled gap (m) | Median / p95 / max call (ms) | Max labels / knots / active rank |
| --- | ---: | ---: | ---: | ---: | ---: |
| hardBrakingLead | 119 | 0.05 | 0.13235 | 13.23 / 32.45 / 52.43 | 1 / 19 / 0 |
| trafficCrossing | 112 | 0.40 | 0.36702 | 11.98 / 19.37 / 66.72 | 1 / 19 / 7 |

Both runs had one 50 ms deadline miss, zero recorded solver timeouts
and zero direct executions of the untouched suffix. The minimum
represented bound was 0.10 m. Sampled shortfall by trapezoidal integration
was zero in both runs. The largest residual was zero, with no missing
values or positive area jumps. The residual and jump tolerances were
3.41e-12 and 1.36e-11 m·s, respectively. The normal scenario entry point
excludes controller delay from the plant simulation. The reported bounds
apply to the represented numerical trajectories.

### Peak preservation and earlier experiments

The [replacement test](../tests/compactPredictiveControlTest.m)
`aSmallerAreaCannotDisplaceASeparatingSuffixWithOverlap` compares three
input sequences from the same 8 m/s state beside a parked vehicle.
The straight sequence sets the remaining budget. All three pass the
terminal check and both area limits. The design clearance is 0.10 m.

| Maneuver | Area (m·s) | Peak bound (m) | Minimum signed gap at hold boundaries (m) | Accepted with inherited separation |
| --- | ---: | ---: | ---: | --- |
| Straight | 0.059447 | 0.060000 | 0.040000 | Yes |
| Initial steering of 0.06 rad | 0.058898 | 0.113522 | −0.003060 | No |
| Initial steering of 0.01 rad | 0.041691 | 0.094001 | 0.022634 | Yes |

The second maneuver costs less than the straight sequence and overlaps
the target at a hold boundary. The third has a higher peak than the
straight sequence yet retains a positive gap bound. The peak covers
the represented motion within holds. The signed gaps in the table
use only the boundary poses from the numerical replay.

An earlier compact MATLAB controller was evaluated at commit
`2412aa951dd2a7132bf1a9f8746734d0ebffd074` with 13 encounters at 8, 15
and 20 m/s, 400 holds per run and sensor seed 20261107. All 39 runs
completed. Independent plant replay detected no collisions and recorded a
minimum clearance of 0.292 m. On a Ryzen 7 7800X3D under normal scheduling,
15,600 complete calls averaged 15.46 ms and peaked at 87.11 ms after 39.32 s
of separate warm-up. Forty-six calls exceeded the 50 ms control period.
These measurements predate the unified observer and the common-normal
result. The finite construction in Sections IV–VI specifies what
a controller must certify. The sampled MATLAB controller uses separate
numerical propagation and replay checks. Its coverage of every entry
set, continuous-time bounds and terminal handoff remain unverified.

## Figures and submission fields

The manuscript uses one figure, `figures/ego_obstacle_dynamics_v04.pdf`.
If missing, compile its matching LaTeX source with `pdflatex` in
`figures/` before building the manuscript. The derived PDFs are untracked.

Before submission, complete the author, affiliation, funding,
competing-interest, contribution and repository-release declarations.
Authors should review the proofs, references and AI-assistance disclosure.
