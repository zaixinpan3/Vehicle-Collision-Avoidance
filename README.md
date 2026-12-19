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
