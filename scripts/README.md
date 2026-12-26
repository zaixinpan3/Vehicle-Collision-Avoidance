# Research entry points

Use the [project setup](../README.md#controller-entry) to put the MATLAB
source and solver folders on the path.

- [designPcbfSegment](designPcbfSegment.m) constructs the common prediction
  and terminal set with a common successor from a relative operating domain.
- [prepareCollisionAvoidanceController](prepareCollisionAvoidanceController.m)
  calls the controller with an explicit empty state, reports the slack
  and strictness, and discards any command. Pass an empty second argument.
- [pcbfTargetHeading](pcbfTargetHeading.m) and [pcbfTargetHold](pcbfTargetHold.m)
  supply the target geometry. [pcbfHoldCone](pcbfHoldCone.m) builds
  the conic row for one target corner. All four rows share the
  segment slack. The controller minimizes the sum over segments.
  [pcbfProjectionRequirement](pcbfProjectionRequirement.m)
  evaluates the four quadratic peaks from the endpoint deficits and
  the corresponding acceleration bounds.
- [verifyInnovationTube](verifyInnovationTube.m) and [verifyPcbfSynthesis](verifyPcbfSynthesis.m)
  are offline gain studies. Their six-coordinate matrices cannot be passed
  to the eight-coordinate segment design.

See the [implementation notes](pcbfExperiments.md) for the assumptions
behind the [controller](../src/controller/collisionAvoidanceController.m).
