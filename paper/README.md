# State Estimation and Predictive Control Barrier Functions for Vehicle Collision Avoidance

The [manuscript](manuscript.tex) studies an output-feedback predictive
control barrier function (PCBF) for two moving vehicles. Each plan
covers \(N\) continuous feedback segments of duration \(T\). The next
plan starts one segment later and again covers \(NT\) seconds.
Following [Huang et al. (2025), Eq. (8)](https://doi.org/10.23919/ECC65951.2025.11187291),
the PCBF value \(h_N(Z)\) is the minimum of \(\sum_{j=0}^{N-1}\xi_j\).
Each \(\xi_j\ge0\) bounds the projection excess in metres on all
arcs of segment \(j\). The value vanishes exactly when a single
feasible plan satisfies every projection inequality at zero slack.

The only terminal constraint in the optimization is
\(c_N\in\mathcal C_f\). Assumption 4 gives a law that can extend
the prediction by one admissible segment at zero slack to another
center in the set. The vehicle has no terminal arrival deadline.

## Reading guide

- The target has positive speed and constant sideslip. The ratio of
  acceleration to velocity determines the course rate and the turning
  component of jerk. Supply separate bounds on total jerk and on the
  derivative of tangential acceleration, both in \(\mathrm{m/s^3}\).
  Project the predicted jerk onto the total jerk disk, then intersect
  the disk around that projection with the total jerk disk. The center
  of the smallest disk enclosing the intersection supplies the observer
  input. The projection ensures a common point at every trial level.
  Physical trajectory remainders still use total jerk.
- Theorem 1 proves coverage with continuous feedforward by bounding
  the positive part of the energy excess. Its ISS inputs include
  residual jerk. Appendix A gives conditions for exact tracking at
  zero level. For ideal uniform turns with a zero bound on the derivative of
  tangential acceleration,
  the explicit inequality \((D_o^{-1})_{33}L_\omega^2<\alpha_o\)
  certifies local exponential decay of the level.
  The MATLAB observers still use the total jerk bound without this
  feedforward. The derivation here makes no experimental claim.
- The closed rectangles must be disjoint. Appendix A explains why
  a common separating normal can be conservative.
- A single dissipation identity gives the two observer bounds. The
  ego observer uses the exact maximum over the complex disturbance
  box with at most two channels. Appendix B recovers the same
  schedule from the diagonal LMI, proves coverage and uses
  the unit heading constraint to obtain the smallest body velocity
  disk consistent with the ego ellipsoid.
- The target heading is the course minus the sideslip angle. The
  velocity disk must exclude zero to infer course this way. The row \(L_\lambda=(0,-\lambda,1)\)
  with \(\lambda=\hat a_{C,k}/\widehat V_k(0)\) projects the joint
  velocity and acceleration error before division. Evaluating the
  curvature bounds at the extreme speeds suffices. The heading interval
  can be conservative because course and sideslip share the same velocity.
  Each update bounds future courses in the same axes. Subtracting
  a nonempty sideslip interval gives a heading set at each endpoint.
  Both endpoint bounds must cover every compatible motion, including
  those covered by the terminal law.
- The target observer uses the full dissipation matrix to bound
  process errors. The rank-one formula is exact over three complex
  disks. A common gyro error can restrict the physical disturbance
  further. The comparison with a diagonal supply holds for the same
  initial level, metric, recorded estimates, innovation and residual
  radius. Independently evolving observers can change the feedforward
  and the innovation, so their levels and PCBF values need not be ordered.
- Lemma 2 accounts for remaining error, innovation energy and unused
  supply in one discounted identity. The unused supply includes both
  the difference from the uniform cap and the nonlinear square.
- Section IV uses the relative position and velocity estimates, target
  course in ego axes, yaw rate and actuator states in one feedback law.
  The same coordinates also describe the next entrance. The initial
  ego tangent cancels from the relative motion.
- Theorem 2 uses one continuous storage inequality. The innovation
  power appears with opposite signs in the two energy bounds. The
  integral bounds tracking throughout a segment. Its value at the exit
  permits a center shift of at most \(1-\sqrt{S(T)}\) in the same metric.
- Appendix B uses a single polynomial to test all three radar gains
  and recover the least shape matrix at a fixed gain and error level.
  Varying the third gain on the open parabola can improve the velocity,
  acceleration and forecast endpoint radii at a common positive level.
  Theorem 7 projects the feasible set onto the first two gains.
  Corollary 3 uses active slopes to select at most one boundary curve
  for the directional loss at fixed feedback. The global infimum
  assumes common bounds and only the two dissipation tests.
  Proposition 4 refines feedback at fixed first gain. Recompute
  \(W_o,m_o\) and check initial coverage, operating bounds and terminal
  feasibility after changing the shape. The dynamic levels may differ.
- Lemma 3 bounds the effect of observed innovation by the reduction
  in the remaining directional loss. Corollary 1 gives the resulting
  ordering for a fixed closed-loop prediction. Corollary 2 proves that
  observing an entrance preserves the uniform projection bounds.
  At the exit the uniform bound uses \(z(T)\) with the factor
  \(\sqrt{S(T)}\). Shifting the successor center leaves this
  projection unchanged. The proof uses the error flow \(e^{(A+GK)t}\) throughout.
- Section IV-D bounds the change of axes by rotating the four vertices
  of the estimated position box. Section IV-F bounds each column of
  the disturbance box separately in the projected direction. The
  weight is \(I_\tau=(1-e^{-\alpha_o\tau})/\alpha_o\). The joint LMI
  still uses the Euclidean enclosure of the full disturbance box.
- Section IV-G follows the same target corner at both endpoints and
  in the acceleration bound. Theorem 3 interpolates each corner before
  taking the maximum. Each arc needs at most four second-order cones,
  all using the segment slack. Each corner with zero curvature coefficient
  needs only two endpoint inequalities.
- Section V defines a certified transition between enclosures.
  The terminal law must work for the full predicted enclosure.
  One successor enclosure must cover every compatible exit.
  Section V-C gives finite constraints for the prediction segments
  and a conic entrance test that allows recentering.
- Section VI-A shifts a feasible plan and appends the terminal
  policy at \(c_N\). Its successor \(c_{N+1}\) can be any certified
  center in \(\mathcal C_f\). Theorem 4 gives
  \(h_N(Z_{k+1})\le h_N(Z_k)-\xi_{0|k}^\star\) for any minimizing
  plan. Along continued optimal execution the first slacks are
  summable and converge to zero.
- Section VI-B selects a relative interior point of the full optimal
  plan set at every decision. While the optimal sum stays positive
  and unchanged, the earliest segment with positive slack moves
  closer to the start. Theorem 5 gives \(h_N(Z_{k+N})<h_N(Z_k)\)
  whenever \(h_N(Z_k)>0\). The objective remains the same.
- Section VI-C proves uniform asymptotic recovery of the zero-slack
  set in the space of prediction data. Theorem 6 requires a compact
  invariant feasible domain, continuity of the value and a closed
  update relation away from zero slack. Appendix E gives sufficient
  conditions. These properties require separate verification for
  a given model and selection rule.
- Appendix F uses fixed constraints for the full enclosure.
  The repeatable center test characterizes indefinite continuation in a
  compact convex graph.
  The one-step set interpolates the policies of this center and
  sixteen vertices. A positive radius gives an eight-dimensional set.
- Theorem 8 bounds the Hausdorff error of finite returns to the
  repeatable center by \(R(R/(R+r_f))^L\) for positive unused
  successor allowance \(r_f\). The offline length \(L\) leaves the
  prediction horizon \(N\) unchanged. Appendix F-D gives a finite
  stopping rule for storing return paths when the center domain is
  a polytope. The bound uses exact projections and vertex maxima.
- Appendix F also gives a local existence proof near straight travel
  with \(Ke_\alpha=0\) and an initial course interval from lateral
  acceleration. The proof requires sufficiently small disturbances
  and persistent target bounds. Feasibility for a particular vehicle
  requires separate verification.

## Scope of the guarantees

Recovery gives no deadline for reaching zero slack. A positive first slack
gives no separation guarantee on the executed segment. At zero slack
the interiors remain disjoint, but contact is possible. Section VI-D proves strict
separation when a strict plan with a strict continuation exists.
The proof uses convexity of the segment constraints and terminal
set with common projection data at each future time.

The recovery proof assumes the selected policy is executed even at
positive slack. The current MATLAB solver does not enforce relative
interior selection. The controller issues a command only for a
strictly certified plan, so it does not implement recovery from
positive slack.

The observer estimates of relative position and velocity enter the
feedback directly. In MATLAB, course and yaw-rate readout errors contribute
through \(GK\mathcal N\) at every time. Appendix C describes the
pointwise residual bound and its use in the joint storage inequality.

The shift uses robust terminal invariance. The convex formulation
additionally requires a convex terminal set. A single second-order
cone program requires a finite conic description of membership and
the other constraints. The terminal control law supplies the shifted
plan. MATLAB checks its extension after solving.
The joint convexity argument in Appendix E applies to fixed coefficient
rows. In the entrance constraint, measured vertices multiply the
recentering variable, so continuity in these data needs separate
justification.

The [MATLAB notes](../scripts/pcbfExperiments.md) describe the
implementation and its numerical assumptions separately.
