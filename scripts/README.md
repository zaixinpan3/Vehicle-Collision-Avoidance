# Research entry points

Use the [project setup](../README.md#controller-entry) to put the MATLAB
source and solver folders on the path.

- [designPcbfSegment](designPcbfSegment.m) constructs the common prediction
  and repeatable extension from a relative operating domain.
- [prepareCollisionAvoidanceController](prepareCollisionAvoidanceController.m)
  calls the controller with an explicit empty state, reports the slack
  and strictness, and discards any command. Pass an empty second argument.
- [pcbfTargetHeading](pcbfTargetHeading.m) and [pcbfTargetHold](pcbfTargetHold.m)
  supply the target geometry. [pcbfHoldCone](pcbfHoldCone.m) builds the
  conic row. [pcbfProjectionRequirement](pcbfProjectionRequirement.m)
  evaluates the peak of the quadratic from its two endpoint values
  and the common coefficient for the target corners.
- [verifyInnovationTube](verifyInnovationTube.m) and [verifyPcbfSynthesis](verifyPcbfSynthesis.m)
  are offline gain studies. Their six-coordinate matrices cannot be passed
  to the eight-coordinate segment design.

See the [implementation notes](pcbfExperiments.md) for the assumptions
behind the [controller](../src/controller/collisionAvoidanceController.m).
