# Draft manuscript

`manuscript.tex` is the IEEE Transactions-style draft titled
"A Predictive Control Barrier Function for Vehicle Collision Avoidance With
Nonlinear Relative Motion Estimation". It states the output-feedback control
problem and the conditions under which its clearance budget guarantees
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
the controller can certify.

- Sections II and III derive the nonlinear relative motion model
  and couple the GNSS and inertial observer to the radar observer.
- Section IV proves joint coverage in Theorem 1. The ego error bound
  limits the velocity error entering the target observer. The same
  matrix maps this error into the observer and determines the disk
  of possible initial positions. Between radar fixes, the turn
  identity from Section III bounds both course and distance traveled,
  including when a braking target has stopped.
- Section V translates the position bound into a loss of projected
  clearance and constructs the PCBF using signed rectangle distance,
  a common input and an invariant terminal continuation.
- Section VI proves recursive feasibility in Theorem 2 and the
  trajectory-wise output-feedback barrier property in Theorem 3.
  The exact family admits a shift after any prefix. The finite cover
  admits a shift at certified boundaries because every remaining
  segment covers its full entry set. Proposition 1 uses the peak of
  the same shortfall bound to preserve positive separation once the
  remaining plan certifies it. This rule can exclude a cheaper plan.
  Theorem 3 concerns the unrestricted optimum and assumes attainment.
  Its zero level guarantees continuous physical clearance.
- Section VII evaluates the planar dual on endpoint hulls and
  integrates the common shortfall bound over each hold. It derives
  the first variation at regular crossings and states the finite
  program in the control knots. The reported implementation uses
  finite differences for active positive-area rows. A zero knot
  correction preserves the shifted plan when its original certificate
  is retained. The active rows of a local projection in the tracking
  metric then restrict the optional nonlinear search at first detection.
- Section VIII reports first-detection ranks, simulated clearances
  and complete controller call times in four encounters (Table I).
  Section VIII-D separately tests early terminal handoff in
  encounters requiring steering. Section VIII-E compares three forecast
  choices under the same sensor and motion contract.

Appendices A and B cover the minimum dimension of the conditional
filters and local recovery near straight cruise. Appendix C gives
a sufficient terminal test. Appendix D derives cumulative and peak
shortfall bounds for suboptimal plans. Appendix E proves the conditional
clearance formula and the conditions under which a common normal
preserves the primary minimizers and cruise tie-breaker.

## Numerical evidence and implementation scope

### Weighted observer geometry in Section IV

Run the independent projection checks from the repository root.

```matlab
results = runtests('tests/weightedObserverTest.m');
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
radar disk. Each endpoint tangent cuts the interval from outside.
The iteration limit may leave extra turns. A reversed interval means
the slice was excluded. The tests use seed 20261216 for 10,000 direct
constrained least-squares comparisons, including equality at the
minimum cost. A separate case has a constant residual and a moving
position center.

### Forecast comparison in Section VIII-E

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

### First detection and timing in Section VIII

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

### Steering challenge in Section VIII-D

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

The generated figure outputs are not tracked. Compilation uses
`driving_environment_junction_v20.pdf`, `ego_bicycle.pdf`, and
`ego_obstacle_dynamics_v04.pdf`.
The generated manuscript PDF and these figure dependencies are excluded
from the source commit.

If a figure PDF is absent, compile its matching LaTeX source with
`pdflatex` in the `figures/` directory before building the manuscript.

Before submission, complete the author, affiliation, funding,
competing-interest, contribution and repository-release declarations.
Authors should review the proofs, references and AI-assistance disclosure.
