# State Estimation and Predictive Control Barrier Functions for Vehicle Collision Avoidance

The [manuscript](manuscript.tex) studies a predictive control barrier
function (PCBF) under partial observation. At sample \(m\) one
second-order cone program maximizes the least certified clearance
\(d_m^\star\) over the \(J-m\) remaining control intervals.
The barrier \(h_m=[d_{\rm s}-d_m^\star]_+\) measures the shortfall
in metres. After handoff the terminal policy must keep the gap at
least \(d_{\rm s}\). Thus a positive \(\min(d_{\rm s},d_k^\star)\)
at the first decision \(k\) certifies strict separation.

## Reading guide

- Section II-B considers moving targets with \(V_C(t)\ge V_{\min}>0\).
  The bicycle model of Sharma et al. (2026), equations (2) and (17),
  assumes constant tangential acceleration and sideslip at the center
  of mass on the modeled interval. The yaw rate depends on speed.
  Appendix A derives a jerk bound from this model.
- Section II-D defines signed clearance between two centered rectangles.
  Appendix A relates the exact distance over all compatible histories
  to the sufficient condition of one normal per physical hold.
- Sections II and III bound relative motion and ego velocity. The ego
  observer discounts past GNSS fixes at a rate given by a two-channel
  LMI. Its closed form minimizes the instantaneous growth of every
  squared projection radius within this family. Coverage at a sample
  requires an admissible prior and bounded errors. Appendix B gives an
  excitation condition for a uniform bound in state coordinates.
  The smallest body velocity disk uses the ego ellipsoid and unit heading
  constraint. Each pair of reflected heading slices supplies a diameter
  lower bound. Maximizing it gives the disk center and radius.
- The [heading calculation](../scripts/pcbfTargetHeading.m) uses target
  course and sideslip. When the velocity disk excludes zero, it
  projects the joint velocity and acceleration errors along
  \(L_\lambda=(0,-\lambda,1)\) with \(\lambda=\hat a_{C,k}/\widehat V_k(0)\).
  The real relative shape gives the same radius for the conjugate row.
  Intersecting the ratio and cross product bounds can only narrow the
  curvature interval. Both need just the two extreme speeds. The course
  bound is exact for its disk. The resulting heading interval can be
  conservative because course and sideslip share the same velocity.
  Each update bounds future courses in the same axes. Subtracting
  the sideslip interval gives a heading set at each prediction node.
- Lemma 2 integrates the relative observer dissipation over a hold. The
  energy used by the radar correction and the remaining error level share
  one bound. The Gramian also bounds the correction for an arbitrary lead.
- Section IV subtracts uniform ego motion and transports the relative
  observer by the measured yaw. The measured acceleration terms cancel.
  The corrected displacement and velocity are available directly from the
  initial forecast and the live observer. Propagating the observed
  correction also recovers the IMU increments.
- The sampled tracking dynamics include the current correction and a
  residual from earlier corrections. The latter includes
  \((A_i C-C\Phi)\zeta_i\), IMU errors and the held vehicle residual.
  Theorem 2 charges the current correction against exactly the energy
  deducted by the relative observer. Time-varying metrics allow a finite
  sequence of feasible LMIs even when an input matrix loses rank. The
  resulting ellipsoids can grow and the hard tests can still fail.
- For a fixed initial shape and weighted squared row margins, a backward
  Riccati recursion computes candidate tracking gains. A forward pass
  gives shapes attaining the trace lower bound. This solves the design
  SDP when the input blocks and shapes are positive definite and the
  extra constraints hold. Otherwise solve the constrained SDP.
- Section IV conditions all position and velocity rows on the measured
  tracking error and observer level. Appendix C evaluates the innovation
  budget over the remaining holds, including the endpoint error.
  Theorem 3 interpolates each target body point before taking a minimum.
  The [hold calculation](../scripts/pcbfTargetHold.m) uses the two
  endpoint headings. Sion's theorem combines the rectangle and disk
  bounds with at most one [clearance cone](../scripts/pcbfHoldCone.m)
  per hold.
- Sections V and VI use an abstract invariant terminal set. Theorem 4
  gives \(h_{m+1}\le h_m\). A future interval may limit the optimum
  for several samples. The prescribed handoff time guarantees entry.
  The shortfall is locally Lipschitz on the relative interior of the
  stated parameter domain for fixed model and geometry.
- Section VII constructs a sufficient terminal test using relative
  position, relative velocity, target course in ego axes and ego yaw
  rate. Local feedback uses radar position and measured yaw rate.
  The one-hold checks cover continuous separation, operating limits,
  input slew and robust return to the set. The target speed band and
  acceleration bound must hold throughout continuation. Local stability
  and robust entry require verification for the vehicle and sensors.

## What changes at a sample

The common axes, handoff time, held models, gains, tube matrices and
one prescribed normal per physical hold give the remaining plan the
same meaning at the next decision. All remaining nominal commands and
the initial center are optimized again.

1. Use the new ego velocity estimate and the IMU increment to refine
   the initial velocity set. Transport each fresh target course forecast
   to the common axes and intersect forecasts for the same future time.
   Retain all connected components of the heading set.
2. Recenter the future correction at the propagated observed correction.
   The split Gramian and innovation budget prove nested correction
   sets at a common future time. The raw observer ellipsoids can move.
3. Recompute the residual supports and the path budget. Prepending
   the realized transition shows that the feasible suffix retains or
   improves every required projection. Both clearance quadratics
   improve pointwise or stay unchanged.
4. Maximize a single signed distance across the remaining holds.
   Computing the shortfall afterwards distinguishes plans even when
   all of them exceed the desired clearance.

## Implementation scope

The [companion solver](../scripts/solvePcbfSuffix.m) uses a terminal
entry constraint supplied by its caller. The [synthetic replay](../scripts/verifyInnovationTube.m)
uses a straight target, an initial ego velocity disk with IMU updates
and a separate coasting certificate for that particular motion.
It does not implement the local terminal feedback of Section VII.
The [experiment notes](../scripts/pcbfExperiments.md) distinguish this
calculation from the independent runtime controller. Numerical code
uses ordinary floating-point arithmetic.

The retained [path](../tests/innovationPathTest.m),
[joint dissipation](../tests/innovationTubeTest.m),
[continuous clearance](../tests/pcbfHoldTest.m) and
[handoff](../tests/deadlinePcbfTest.m) checks concern the companion
calculation. They provide no experimental guarantee for a physical vehicle.
