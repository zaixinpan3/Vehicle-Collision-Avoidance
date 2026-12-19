# Research entry points

The controller and observer share one continuous-time derivation in
[the manuscript](../paper/manuscript.tex). Fiala forces belong to
`nonlinearBicycleModel` and lane charts to `predictiveSafetyGeometry`.
The `ellipsoidPrior` interface accepts a continuous LMI design prepared
by `nrmmContinuousDesign`. It integrates parallel ego and relative
observers with continuous radar and joint ego error budgets.

## Raw-sensor predictive controller

Pass `EllipsoidPrior=prior` to `runJointOutputFeedbackScenario` for an
in-range admission. The prior must cover the selected case and include a
neutral terminal contract. The continuous path uses fixed feedback gains
and one forward propagation of the joint state and command errors per
design. Set trial widths and gains in `prior.contract.tube` as described
in the [controller help](../src/controller/collisionAvoidanceController.m).
The default compact benchmark uses a known initial ego
state and its own radar acquisition path. Both use CasADi and IPOPT.

Load external CasADi with `setupJointNlpSolver` before execution. See the
[setup and example commands](../README.md).

## Offline clearance and terminal studies

From the repository root, run the rolling handoff scan with
`matlab -batch "addpath('scripts'); disp(runTerminalDissipationStudy())"`.
Each row compares the kinetic-energy test with the online weighted
rolling cone for one speed bound, lateral speed and axle stiffness scale.
The linear speed ceiling and margin columns refer to the kinetic-energy
test. `weightedParallelHandoff` checks a parked target in the next lane
at the same longitudinal position, with zero initial yaw rate and the
scanned ego speed limit. Rows outside the configured speed domain are
diagnostic.

With Python and SymPy installed, `python scripts/runParkedEgoBudgetStudy.py`
exercises the exact hold integrator on a bounded two-label passing scenario.
It transfers the budget at 16 ticks under one carried plan. The integrator
also accepts verified endpoints and acceleration bounds for other smooth
holds and returns their common area, label areas and minimum clearance bound.

Run `runPcbfSearchDeadlineStudy(outputDirectory)` in MATLAB with `scripts`
on the path to repeat the 8 m/s braking-lead comparison. The two runs
use identical sensor seeds and distinct continuation search allowances.
The returned table links to each raw-sensor scenario trace.

## Estimator and perception research

- `nrmmEstimatorControllerAdapter` provides the estimator scenario
  interface. It drives `onlineNrmmTrackingRuntime` at 80 Hz on bounded-noise sensors
  synthesized from the true path, acquires a target after 20 consecutive
  detections, publishes it only while detected, and passes the controller's
  held input to the estimator.
- `runObserverComparisonScenario` and `runObserverComparisonCampaign`
  run matched kinematic replays. Select `Estimators=["covariant","sharmaMatchedPredictor"]`
  for the covariant high-gain comparator and the Sharma et al. (2026)
  reproduction. The campaign builds designs per scenario and sample period.
  The designs table records those periods and leaves inapplicable gains empty.
  The structured-gain comparator is a separate research entry point.
- `runOnlineNrmmComplexManeuverScenario` and `runOnlineNrmmTrackingErrorBenchmark`
  use the high-gain observer by default. `benchmarkCovariantHighGain`
  measures one-second forecast error with and without a lateral cue.
- `buildNrmmObserverKernel` and `auditNrmmTruthEnclosure` support the estimator's
  independent native kernel and bound audits.
- `fitPerceivedRoadBoundaries`, `evaluatePerceivedRoadBoundarySafety` and
  `quadraticRoadBoundaryRectangleMargin` support offline curb experiments.
  `fitPerceivedRoadBoundaries` fits quadratics to curb polylines offset from
  the centerline, not to LiDAR curb detections. Fitted curb segments are not
  used by the current controller.
