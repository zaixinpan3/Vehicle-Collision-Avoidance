# Perception

One offline perception effort lives here. It runs on CARLA captures only and
is not in the closed control loop.

**`yolo_lidar_target_position.py`** with **`rectangle_pose_fit.py`** — the
YOLO + LiDAR target-position pipeline used as the radar-like target position
source for the MATLAB tracker.

The offline MATLAB LiDAR ring-based curb-detection experiment
(`curbDetectionExperiment/`), its nine tests and its recorded CARLA capture
were removed on October 6, 2026 at the user's direction; the code was last
present at commit `587f943`. Nothing in the closed-loop control path
depended on it.

## YOLO + LiDAR target position

The command line requires an estimator connection: the rectangle fit starts
from the pose that the target estimator predicts for the frame.

```bash
python3 src/perception/yolo_lidar_target_position.py \
  --dataset <capture folder> \
  --model /path/to/yolo26n.pt \
  --output <output folder> \
  --camera-id front \
  --target-association persistent \
  --estimator-factory <module>:<callable>
```

`--estimator-factory` names a callable that receives the parsed arguments and
returns a `PoseFeedback` adapter with `predict()` (a `PosePrior`: relative
center and body heading in ego axes at the frame time, from measurements
strictly earlier than the frame), `update(position or None)` and optionally
`close()`. No adapter is tracked in this repository; the NRMM adapters used
for the October 2026 reports are with their outputs under the untracked
`simulation_output/`. `run_pipeline(args, pose_feedback=...)` is the
programmatic entry.

Per frame:

1. **Detection.** YOLO, strict car-only (bus, truck and weak non-car classes
   are rejected), confidence 0.18, boxes below `--min-bbox-area-ratio` dropped.
2. **Target selection.** `--target-association confidence` (default) takes the
   highest-confidence box; `persistent` keeps the first acquired car by image
   overlap (`--association-minimum-iou`, `--association-maximum-gap`), works
   with exactly one camera and never silently replaces the target.
3. **LiDAR association.** Points are projected into the image; those inside
   the box (plus `--bbox-margin`) within the depth limits and within
   `--max-depth-span` of the near depth are kept, ground returns below
   `--min-object-height` are removed, and the largest XY cluster
   (`--cluster-radius`) with at least `--min-lidar-points` points is used.
4. **Pose fit.** `fit_rectangle_pose` fits the center and heading of a
   rectangle of known length and width by a damped Gauss-Newton iteration,
   starting from the estimator's predicted pose (at first acquisition the
   center is bootstrapped by a face-anchored fit). The prediction is only the
   starting point: there is no pose penalty. The objective has an
   edge-distance term on the lower-body points only (roof and trunk returns
   lie inside the footprint and would otherwise be pulled onto its edges), a
   containment term on all points, and a support-midpoint term that is active
   only where a dimension is almost fully observed
   (`--rectangle-symmetry-minimum-support`). A second pass rejects points more
   than `--rectangle-outlier-tolerance` outside the first fit.
5. **Feedback.** The fitted center is passed to the estimator as the
   relative-position measurement. A frame without an accepted fit is passed as
   a missing measurement; the prediction is never recycled as a measurement.

Vehicle length and width come from the dataset metadata or
`--vehicle-length`/`--vehicle-width`. CARLA target truth is read only after
estimation to compute errors.

Outputs:

- `target_measurements.jsonl`: one synchronous frame record per input frame.
- `target_measurements.csv`: compact MATLAB-friendly table with estimated and
  true longitudinal/lateral position and signed component errors.
- `summary.json`: localization rate, radial and component error statistics,
  confidence, LiDAR point-count, model, camera, and synchronization metadata.

The loader accepts both the original nested capture schema and the
deterministic multi-pass schema that stores camera records directly under each
frame's `sensors` mapping. Repeat `--camera-id` to process several views; when
several views report the vehicle, only mutually consistent LiDAR-derived
positions are fused (`--max-fusion-spread`).

## What the fit assumes, and what it does not

A LiDAR only sees the faces of a vehicle that point at it, so the problem is a
known-size rectangle constrained by one or two of its sides.

**Nothing rewards an observed span for matching a vehicle dimension.** A
vehicle seen from behind spans its full width, but the same vehicle seen from
the side spans almost nothing across its width. The observation constrains the
rectangle in one direction only: no point may fall outside it, and lower-body
points should lie on its boundary.

**The heading is fitted, starting from the estimator's prediction.** A single
view of one face does not determine orientation: a flank fixes it only up to
the angle that keeps the points inside the box, and a rear face is ambiguous
by a right angle. The estimator's predicted body heading (the target course
minus its estimated sideslip) selects the basin; the fit then moves freely.
Earlier versions read the heading from the target's own track over a window
(`--heading-iterations`, `--center-mode rectangle`); those options and the
truth-heading diagnostic `heading_oracle_diagnostic.py` have been removed.

**The lower-body split assumes a near-vertical sensor z axis and visible lower
surfaces.**

## Measured accuracy and known limits

Development fixtures only (CARLA straight-road follow, 300 frames at 50 Hz;
archived study `ESTIMATOR_SURFACE_FIT_IMPROVEMENT_20261003.tex`): after 2 s the raw
position RMSE is 0.125 m at a 15 m initial gap and 0.043 m at 20 m, and the
NRMM estimate has 0.152 m and 0.052 m. A longitudinal bias of about 0.12 m
remains at the nearer gap (archived study `ESTIMATOR_NEAR_VISIBILITY_20261003.tex`).
Raw errors exceed the 0.12 m measurement bound of `src/config/nrmmTrackingConfig.m`
on most frames of the nearer recording. Confidence-only selection switched to
parked cars in a scene that contains them; the first frame has a right-angle
heading ambiguity; the crossing scenario has not been rerun with the current
code; no real-time claim is made.

## Gates

Two gates decide whether a frame produces a measurement, and both are geometric
rather than statistical:

- `--minimum-support-fraction` (default 0.5) requires the larger observed span
  to cover at least that fraction of the vehicle extent along the same axis.  A
  cluster much smaller than the vehicle in both directions leaves the rectangle
  free to slide by the unobserved remainder, so its center is not a
  measurement.  This is what bounds the worst case; `--min-lidar-points` only
  has to keep the fit numerically sane.
- `--min-object-height` (default 0.3 m above the ego origin, which sits near the
  vehicle floor) removes ground returns.  Ground points inside the image box
  attach to the target cluster and drag its near support toward the sensor.

Both are absolute geometric quantities.  Note that `--min-bbox-area-ratio` is
not: it is a fraction of image area, so changing camera resolution at constant
angular resolution changes what it rejects.  Scale it by the squared ratio of
image widths when the camera changes.
