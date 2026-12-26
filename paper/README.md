# State Estimation and Predictive Control Barrier Functions for Vehicle Collision Avoidance

The [manuscript](manuscript.tex) studies an output-feedback predictive
control barrier function (PCBF) for two moving vehicles. Each plan
covers \(N\) continuous feedback segments of duration \(T\). The next
plan starts one segment later and again covers \(NT\) seconds.
The PCBF value \(h_N(Z)\) is the smallest nonnegative slack \(\xi\)
shared by all body projection inequalities in the window. In metres,
\(\xi\) bounds how far the largest ego projection may exceed the
smallest target projection along the chosen normal.

The terminal condition certifies that one more segment can be appended.
It sets no arrival time for the vehicle. Even inside a repeatable
enclosure the controller continues to plan over all \(N\) segments.

## Reading guide

- Section II-B considers moving targets with \(V_C(t)\ge V_{\min}>0\).
  The bicycle model of Sharma et al. (2026), equations (2) and (17),
  assumes constant tangential acceleration and sideslip at the center
  of mass on the modeled interval. The yaw rate depends on speed.
  Appendix A derives a jerk bound from this model.
- Sections II-C and II-D require the closed rectangles to be disjoint.
  Appendix A explains why a common separating normal is sufficient
  over all compatible motions and can be conservative.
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
  course and sideslip. The velocity disk must exclude zero. Project
  the joint velocity and acceleration errors along
  \(L_\lambda=(0,-\lambda,1)\) with \(\lambda=\hat a_{C,k}/\widehat V_k(0)\).
  The real relative shape gives the same radius for the conjugate row.
  Intersecting the ratio and cross product bounds can only narrow the
  curvature interval. Both need just the two extreme speeds. The course
  bound is exact for its disk. The resulting heading interval can be
  conservative because course and sideslip share the same velocity.
  Each update bounds future courses in the same axes. Subtracting
  a nonempty sideslip interval gives a heading set at each endpoint.
  Both endpoint bounds must cover every compatible motion, including
  those used to certify the repeatable extension.
- Lemma 2 integrates the relative observer dissipation over any duration.
  The radar correction and remaining estimation error share one
  discounted innovation budget.
- Section IV uses the relative position and velocity estimates, target
  course in ego axes, yaw rate and actuator states in one feedback law.
  The same coordinates also describe the next entrance. The initial
  ego tangent cancels from the relative motion.
- Theorem 2 uses one continuous storage inequality. The innovation
  power appears with opposite signs in the two energy bounds. The
  integral bounds tracking throughout a segment. Its value at the exit
  permits a center shift of at most \(1-\sqrt{S(T)}\) in the same metric.
- Lemma 3 bounds the effect of observed innovation by the reduction
  in the remaining directional loss. Corollary 1 gives the resulting
  ordering for a fixed closed-loop prediction. Corollary 2 proves that
  observing an entrance preserves the uniform projection bounds. The
  proof uses the error flow \(e^{(A+GK)t}\) throughout.
- Section IV-G bounds each target corner with its own two endpoint
  projections and acceleration coefficient. Theorem 3 gives the
  smallest nonnegative quadratic coefficient covering all four bounds
  at fixed endpoint supports. For a positive maximum coefficient,
  the reduction is strict unless one corner attains all three maxima.
  On the remaining arc the positive part of the peak of the
  resulting quadratic gives the required slack. The
  same interval inequality used to combine the four corner bounds
  gives a single second-order cone. For a zero coefficient only the
  endpoint inequalities are needed.
- Section V defines a transition between enclosures. It covers the
  entire segment, including the motion of both rectangles and all
  admissible observations at the exit. Equating the exit and entrance
  parameters at zero slack gives the terminal condition. Section V-C
  gives the finite conic rows. A convex combination of the predicted
  enclosure and the measured box permits recentering. At straight
  trim the terminal nominal rate vanishes and live feedback stays
  active. The same quadratic peak gives one affine extension row.
- Section VI drops the executed segment and appends the terminal
  witness. Hence \(h_N(Z_{k+1})\le h_N(Z_k)\). Zero slack rules out
  overlap of the interiors but permits contact. Strict projection
  inequalities throughout the plan and its witness certify disjoint
  closed bodies. If a strict plan exists, every relative interior
  point of the convex set of zero-slack plans is strict. Shifting
  preserves strictness. Positive slack gives no such guarantee.
  For each retained arc keep the original endpoint supports fixed.
  Tighten the individual corner bounds before recomputing the
  coefficient so the required slack cannot increase.

## Scope of the guarantees

The directional loss is exact for a single discounted energy budget.
It remains exact under all intermediate energy limits precisely when
the maximizing innovation respects each limit. Appendix E gives a
closed form for one additional limit at a fixed absolute time. This
can reduce the loss without adding a policy variable. Even the full
set of energy limits can admit paths excluded by the physical model.

The observer estimates of relative position and velocity enter the
feedback directly. The course and yaw-rate readout errors contribute
through \(GK\mathcal N\) at every time. Appendix C describes the
pointwise residual bound and its use in the joint storage inequality.

The fixed-length proof requires a common admissible family of segments
and a zero-slack extension valid for all future starts under the same
assumptions. Repeating an enclosure allows motion within it. With
\(N=1\) that enclosure already bounds the first exit. The construction
requires a persistent target speed band, a valid course error bound,
and a feasible local domain. Bounds on jerk over a finite window alone
do not establish these conditions.

Fixed gains, directions, affine policies and finite conic descriptions
give one second-order cone program. The regularity result applies only
under the stated joint convexity conditions. In particular, varying
measured vertices multiply the recentering variable.

The [MATLAB notes](../scripts/pcbfExperiments.md) describe the
implementation and its numerical assumptions separately.
