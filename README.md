# Collision Avoidance

This project combines relative-motion estimation from raw vehicle sensors with
predictive collision avoidance. The controller uses CasADi and IPOPT to plan
steering and longitudinal force. Simulation checks cover sampled trajectories.
See the [continuous-time theory](paper/manuscript.tex) for the safety assumptions.

- [src](src/) contains the controller, estimator, perception, configuration and numerical routines.
- [scripts](scripts/README.md) contains experiments, benchmarks and build tools.
- [tests](tests/) contains MATLAB and Python regression tests.
- [paper](paper/README.md) contains the manuscript, figures, theory and [references](paper/reference/).
- Local solver dependencies and compiled kernels live in `solver/`.

## Continuous observer and PCBF admission

Use MATLAB R2026a and CasADi 3.8.2 with IPOPT. Set `CASADI_PATH` to the folder
containing `+casadi` if CasADi is outside the default installation.
Offline radar synthesis and the structured observer comparison require
YALMIP and SeDuMi. Put them on the MATLAB path or under
`solver/YALMIP` and `solver/sedumi`.

Prepare gains once for the actual sensor bounds and operating domain.
The example assumes an existing admission prior, a terminal contract, a
synchronized in-range block and a reference. See the [controller help](src/controller/collisionAvoidanceController.m)
for their fields. The configuration defaults are illustrative.

```matlab
addpath('scripts','src/config','src/controller','src/estimator','src/optimization')
setupJointNlpSolver
cfg = collisionAvoidanceControllerConfig();
bounds = nrmmEllipsoidConfig(cfg.controller.sampleTime);
prior.contract.observer = nrmmContinuousDesign(bounds);
block.ellipsoidPrior = prior;
[u,~,certificate,state] = collisionAvoidanceController(block,[],reference,cfg,[]);
```

On subsequent calls pass the returned state and all synchronized fixes for
the completed hold. Omit the admission prior. Unknown initial heading is
represented by `q=0` and `rq=1`. The terminal contract and the covering
initial radii must come from the application. A sampled gain table
explicitly selects the separate sampled comparator.

The continuous design uses a common gain across the target acceleration
drift range. The observer integrates radar and joint ego error budgets.
Each decision uses current motion bounds to select the next drift and
its mismatch allowance. The [reading guide](paper/README.md) describes
the forecast and feedback certificates. A change to the sensor or model
limits requires a new offline design before admission.

## Condensed output-feedback tube

The continuous ellipsoid path prepares the joint error response once per
design. Each trial fixes the separating dual directions and feedback gains.
Within a hold, the two endpoint projections share the same error columns
and physical corner labels. The certificate interpolates four shortfalls
at fractions 0, 1/4, 3/4 and 1 of the hold. Their exact area weights are
`[1 3 3 1]/8`. Sixteen affine inequalities encode that area with one
variable per hold.
At 20 holds the peak LP has 41 variables. The area LP and fixed-cruise QP
each have 60. The quadratic preparation cost excludes solver time.
See the [two-page formulation](paper/tube_pcbf_two_pages.tex).

Set `prior.contract.steps` to the number of planned holds, or zero to
test immediate transfer. Optional `prior.contract.tube` fields specify the
gain sequence, trial widths and retained gap fraction (default 0.75).
Set `prior.contract.tube.refineSupports=true` to use the latest causal
radar error constraint and a directional ego velocity bound. This option
defaults to false and requires valid continuous readout error bounds.
The applied command includes the measured correction. The returned command
prefix ends before the first unknown reading. Pass the returned controller
state unchanged to preserve the suffix, its original frame and handoff.
The neutral support bound is an application assumption. Supply
`prior.contract.egoTransient=[R decay]` only if the neutral projection is
bounded by `egoSupport + egoSlope*t - R*exp(-decay*t)` at every time
from handoff, including entry. The default uses zero transient. Old feedback cell
contracts are incompatible with the continuous tube interface. The sampled
comparator and the exact-initial-state benchmark have separate paths.

## Research drivers and tests

The scenario driver accepts the same prior via `EllipsoidPrior=prior`.
Without that option it supplies an exact initial ego state for the compact
benchmark. Run from the repository root.

```matlab
addpath('scripts')
setupJointNlpSolver
campaign = runJointOutputFeedbackScenario(Scenarios="stoppedLead", ...
    Speeds=15, Frames=160, OutputDirectory=string(tempname));
```

For an observer-only run and the test suites, use the following shell commands.
The Python checks require NumPy and SymPy.

```bash
matlab -batch "addpath('scripts'); runOnlineNrmmComplexManeuverScenario('Plot',false)"
matlab -batch "results = runtests('tests'); assertSuccess(results)"
python3 -m unittest discover -s tests -p '*Test.py'
```
