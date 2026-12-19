# Collision Avoidance

This project combines relative-motion estimation from raw vehicle sensors with
predictive collision avoidance. The controller uses CasADi and IPOPT to plan
steering and longitudinal force.
See the [continuous-time theory](paper/manuscript.tex) for the safety assumptions.

- [src](src/) contains the controller, estimator, perception, configuration and numerical routines.
- [scripts](scripts/README.md) contains setup and calibration tools.
- [tests](tests/) contains MATLAB and Python regression tests.
- [paper](paper/README.md) contains the manuscript, figures, theory and [references](paper/reference/).
- Local solver dependencies live in `solver/`.

## Continuous observer and PCBF admission

Use MATLAB R2026a and CasADi 3.8.2 with IPOPT. Set `CASADI_PATH` to the folder
containing `+casadi` if CasADi is outside the default installation.
Offline radar synthesis requires
YALMIP and SeDuMi. Put them on the MATLAB path or under
`solver/YALMIP` and `solver/sedumi`.

Prepare gains once for the actual sensor bounds and operating domain.
The example assumes an existing admission prior, a terminal contract, a
synchronized in-range block and a reference. See the [controller help](src/controller/collisionAvoidanceController.m)
for their fields. The configuration defaults are illustrative.

```matlab
addpath('scripts','src/config','src/controller','src/estimator')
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
initial radii must come from the application.

The continuous design uses a common gain across the target acceleration
drift range. The observer integrates radar and joint ego error budgets.
The radar scale uses the smaller complete supply from physical bounds
and estimated magnitudes. A missing required channel disables the latter.
The forecast and normalized innovation retain the physical upper bound.
Each decision uses current motion bounds to select the next drift and
its mismatch allowance. The [reading guide](paper/README.md) describes
the forecast and feedback certificates. A change to the sensor or model
limits requires a new offline design before admission.

For an offline redesign, use a representative verified tube plan with
positive hold count. Supply one fixed squared error scale per radar block.
For example, a uniform ceiling on the initial scale and one bounds all
future scales under the continuous coverage assumptions.

```matlab
plan = state.storedPlan;
tau = max(1,state.observer.tau)*ones(1,numel(plan.tube.steps));
rows = predictiveSafetyGeometry.radarRows(plan,tau);
candidate = nrmmContinuousDesign(bounds,[1 2 4 8],rows);
```

Use the original admission state for this example. Vertically concatenate
cell arrays to include more trials. Each row uses the same radar block
through all feedback paths. The metric minimizes the largest sum of radar
radii on this fixed sample. A new gain may change the admission scale.
Reinitialize and verify the new plan before use. Never swap filters inside
a stored maneuver. Without plan data the same SDP uses the four node responses on each of two zero-drift reference holds.

## Condensed output-feedback tube

The continuous ellipsoid path prepares the joint error response once per
design. Each trial fixes the separating dual directions and feedback gains.
Within a hold, the two endpoint projections share the same error columns
and physical corner labels. The LP interpolates four shortfalls
at fractions 0, 1/4, 3/4 and 1 of the hold. Their exact area weights are
`[1 3 3 1]/8`. Sixteen affine inequalities encode that area with one
variable per hold. The verifier interpolates signed deficits, subtracts
the tangent excess and integrates the positive part of each quadratic.
The barrier uses those integrals and peaks. LP caps still use linear scores.
At 20 holds the peak LP has 41 variables. The area LP and fixed-cruise QP
each have 60. The quadratic preparation cost excludes solver time.
See the [two-page formulation](paper/tube_pcbf_two_pages.tex).

Set `prior.contract.steps` to the number of planned holds, or zero to
test immediate transfer. Optional `prior.contract.tube` fields specify the
gain sequence, trial widths and retained gap fraction (default 0.75).
The controller always computes joint position and yaw bounds, directional
velocity supports, and the shared plant and radar response over the last
three available readout links. A two-by-two subdivision of the initial
ratio box keeps one target arc across the horizon. These calculations
add no control variables. A fresh trial requires a resolved target
velocity, finite ratio bounds and positive speed throughout the maneuver.

## Directional handoff

Supply `prior.contract.directionalHandoff = [L R0 P phi delta]`.
The first three entries are in meters. Certify a total forward travel
bound L and a lateral travel plus ego corner radius bound R0 under zero
input. The post-transfer yaw interval is phi plus or minus delta in
radians, with delta below pi/2. It must contain the entry yaw interval.
The target retains its curvature and positive speed after transfer.
These are application guarantees and cannot be inferred from one fix.

The terminal normal chooses the sign of the target lateral direction.
All six directional rows, the range diamond of radius P, terminal box
and transition to zero must pass. Pure longitudinal separation can fail
this test. Admission then fails. During replanning a rejected trial leaves
the previously verified suffix in its original frame. Use a fresh admission
when migrating to this version. Old contracts and stored states are rejected.

## Checks

Run from the repository root with the dependencies above.

```bash
matlab -batch "results = runtests('tests'); assertSuccess(results)"
python3 -m unittest discover -s tests -p '*Test.py'
```

The checks cover algebra, interfaces, synthetic holds and plan replay.
They do not validate on-vehicle deadlines, roundoff bounds or the extent
of the closed-loop feasible domain.
