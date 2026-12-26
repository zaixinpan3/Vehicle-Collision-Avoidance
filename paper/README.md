# State Estimation and Predictive Control Barrier Functions for Vehicle Collision Avoidance

The [manuscript](manuscript.tex) studies a predictive control barrier
function (PCBF) for continuous vehicle motion under partial observation.
At time \(t\), one nonnegative slack relaxes the prescribed distance
\(d_{\rm s}\) on the remaining trajectory up to handoff at \(T\).
The barrier \(h(t,Z_t)\) is the least feasible slack in metres.
Every feasible policy meeting the prescribed distance has zero cost.
Terminal entry remains mandatory. Under the stated invariance conditions,
\(h(0,Z_0)<d_{\rm s}\) guarantees strict separation throughout.

## Reading guide

- Section II-B considers moving targets with \(V_C(t)\ge V_{\min}>0\).
  The bicycle model of Sharma et al. (2026), equations (2) and (17),
  assumes constant tangential acceleration and sideslip at the center
  of mass on the modeled interval. The yaw rate depends on speed.
  Appendix A derives a jerk bound from this model.
- Section II-D defines signed clearance between two centered rectangles.
  Appendix A relates the exact distance over all compatible histories
  to the sufficient condition of a common normal over a trajectory segment.
- Sections II and III bound relative motion and ego velocity. The ego
  observer discounts past GNSS fixes at a rate given by a two-channel
  LMI. Its closed form minimizes the instantaneous growth of every
  squared projection radius within this family. Coverage at any time
  requires an admissible prior and bounded errors. Appendix B gives an
  excitation condition for a uniform bound in state coordinates.
  The smallest body velocity disk uses the ego ellipsoid and unit heading
  constraint. Each pair of reflected heading slices supplies a diameter
  lower bound. Maximizing it gives the disk center and radius.
- The algebraic heading calculation uses target
  course and sideslip. When the velocity disk excludes zero, it
  projects the joint velocity and acceleration errors along
  \(L_\lambda=(0,-\lambda,1)\) with \(\lambda=\hat a_{C,k}/\widehat V_k(0)\).
  The real relative shape gives the same radius for the conjugate row.
  Intersecting the ratio and cross product bounds can only narrow the
  curvature interval. Both need just the two extreme speeds. The course
  bound is exact for its disk. The resulting heading interval can be
  conservative because course and sideslip share the same velocity.
  Each update bounds future courses in the same axes. Subtracting
  the sideslip interval gives a heading set at each future time.
- Lemma 2 integrates the relative observer dissipation over any duration.
  The radar correction and remaining estimation error share one
  discounted innovation budget.
- Section IV subtracts uniform ego motion. Transporting the relative
  observer by the measured yaw cancels the measured acceleration in
  the correction equation. The resulting signal drives the steering
  and force-ratio rates. Keeping the physical yaw rate in the error
  dynamics avoids differentiating the gyro noise.
- Lemma 3 bounds the innovation's effect along a fixed direction by
  the decrease in the remaining uncertainty bound. Corollaries 1 and 2
  apply it to the observer correction and relative motion. They compare
  the same future time under the same feedback policy.
- Theorem 2 uses a differential LMI. The innovation power enters the
  tracking and estimation inequalities with opposite signs. Their sum
  bounds a continuous tracking tube. Corollary 3 shows that conditioning
  the projection gives at least the lower bound from this tube.
- Theorem 3 interpolates the trajectory of each material point of the
  target rectangle. The prescribed normal and endpoints belong to the
  geometry of a curve segment. When the current time lies inside a
  segment, its recorded left projection and future right projection
  still bound the curve. The minimization only covers the remaining
  part. Sion's theorem combines this bound with the disk bound in at
  most one second-order cone per segment.
- Sections V and VI use an abstract invariant terminal set. Restricting
  a feasible feedback law from \(t\) to any later \(s<T\) preserves
  its slack. Along a minimizing policy, \(h(s,Z_s)\le h(t,Z_t)\).
  This comparison extends to finite concatenations of minimizing policies.
- Section VII gives a differential invariance condition for a relative
  state including both actuators. The terminal law uses relative
  position, yaw rate and actuator feedback. It requires a certified
  target speed band, acceleration bound, local stability and entry.

## Scope of the guarantees

The directional loss is exact for a single discounted energy budget.
It remains exact under all intermediate energy limits precisely when
the maximizing innovation respects each limit. Appendix E gives a
closed form for one additional limit at a fixed absolute time. This
can reduce the loss without adding a policy variable. Even the full
set of energy limits can admit paths excluded by the physical model.

The yaw-rate interval must cover the true rate and preserve the error
bounds from earlier observations. Appendix C computes an interval from
the gyro history, the other measured state components and nested
residual boxes. Two integrals and running extrema give the exact interval
for this relaxation. The boxes can enlarge the uncertainty relative
to the full vehicle equations. An isolated gyro reading does not in
general preserve the earlier bounds.

The control problem is convex for the stated affine family of
nominal trajectories. A finite SOCP requires finite conic constraints
for the parameter set and the operating and terminal conditions.
Appendix C gives a conservative sufficient construction for the
operating constraints. It requires uniform bounds over time.

The [experiment notes](../scripts/pcbfExperiments.md) describe a
separate MATLAB formulation. Its results do not validate the rate
feedback law, differential LMI or terminal set in the manuscript.
