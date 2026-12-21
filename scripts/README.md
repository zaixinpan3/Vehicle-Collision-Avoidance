# Research entry points

Add `scripts`, `src/config`, `src/controller` and `src/estimator` to the MATLAB path.

- `setupJointNlpSolver` loads an external CasADi distribution and checks IPOPT.
- `prepareCollisionAvoidanceController(block,road,cfg)` runs the same continuous
  observer and tube admission used by the controller. The block must carry
  a complete ellipsoid prior with verified directional handoff bounds.
  The preparation discards the command.
- `verifyIntervalPolicies(false)` executes the full admitted feedback policy.
  Pass `true` to allow new trials. The two tables report admissions,
  profile decay and sampled signed gaps for 19 synthetic cases.
- `compareDirectionalTubeMargins` checks joint radar support against a
  backward projection of each left endpoint row.
- `synthesizeClfMatrices` and `validateNominalClf` handle offline calibration
  and checks of the nominal cruise reference.
- `collisionThreatScenario` constructs initial geometry for a named encounter.
- `scenarioRoadFootprintMargin` measures footprint clearance from road boundaries.

See the [controller contract](../src/controller/collisionAvoidanceController.m)
and the [test instructions](../README.md#checks).
