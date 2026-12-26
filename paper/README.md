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
- Sections II and III bound relative motion and ego velocity.
  Appendix B derives the ego LMI schedule, proves coverage and uses
  the unit heading constraint to obtain the smallest body velocity
  disk consistent with the ego ellipsoid.
- The target heading is the course minus the sideslip angle. The
  velocity disk must exclude zero. The row \(L_\lambda=(0,-\lambda,1)\)
  with \(\lambda=\hat a_{C,k}/\widehat V_k(0)\) projects the joint
  velocity and acceleration error before division. Evaluating the
  curvature bounds at the extreme speeds suffices. The heading interval
  can be conservative because course and sideslip share the same velocity.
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
- Section IV-D bounds the change of axes by rotating the four vertices
  of the estimated position box. Section IV-F bounds each column of
  the disturbance box separately in the projected direction. The
  weight is \(I_\tau=(1-e^{-\alpha_o\tau})/\alpha_o\). The joint LMI
  still uses the Euclidean enclosure of the full disturbance box.
- Section IV-G follows the same target corner at both endpoints and
  in the acceleration bound. Theorem 3 interpolates each corner before
  taking the maximum. Each arc needs at most four second-order cones,
  all using the same slack. Each corner with zero curvature coefficient
  needs only two endpoint inequalities.
- Section V defines a transition between enclosures. It covers the
  entire segment, including the motion of both rectangles and all
  admissible observations at the exit. Equating the exit and entrance
  parameters at zero slack gives the terminal condition. Section V-C
  gives the finite conic rows. A convex combination of the predicted
  enclosure and the measured box permits recentering. At straight
  trim the terminal nominal rate vanishes and live feedback stays
  active. The largest of the four precomputed corner peaks yields
  one affine terminal row. A support inequality characterizes strict
  feasibility for the specified trim family.
- Section VI drops the executed segment and appends the terminal
  witness. Hence \(h_N(Z_{k+1})\le h_N(Z_k)\). Zero slack rules out
  overlap of the interiors but permits contact. Strict projection
  inequalities throughout the plan and its witness certify disjoint
  closed bodies. On each retained arc the two endpoint bounds and
  the acceleration coefficient tighten independently for each corner.
  Appendix E covers selection among zero-slack plans and regularity.

## Scope of the guarantees

Positive slack gives no strict separation guarantee. If a strict
plan exists, every relative interior point of the convex set of
zero-slack plans is strict. Shifting preserves strictness.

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
