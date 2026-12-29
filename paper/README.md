# State Estimation and Predictive Control Barrier Functions for Vehicle Collision Avoidance

The [manuscript](manuscript.tex) derives an output-feedback predictive
control barrier function (PCBF) for two moving vehicles. Each update
plans \(N\) continuous feedback segments of duration \(T\) seconds and
executes the first. The horizon always spans \(NT\) seconds.

## Three steps in the argument

1. **Innovation cancellation.** The relative observer estimates
   position, velocity and target acceleration in rotating ego axes.
   Innovation power enters tracking and estimation with opposite
   signs. One common metric certifies the next enclosure and the
   projection at each endpoint. Only time zero of the observed segment
   uses the live position bound. All other endpoints use joint storage.
2. **Continuous separation.** Each corner keeps its own acceleration
   and endpoint bounds. At most four second-order cones per arc bound
   the signed peaks by \(\xi_j-d\), in metres, even when the supporting
   corner changes. The repeatable terminal witness has zero slack
   and must support the same gap \(d\).
3. **One signed objective.** Use the segment slacks of
   [Huang et al. (2025), Eq. (8)](https://doi.org/10.23919/ECC65951.2025.11187291)
   with \(\lambda=2^{1/N}\). Minimize
   \(F_N=\sum_j\lambda^j\xi_j-d/2\) over nonnegative slacks and gap.
   If both \(d\) and any \(\xi_i\) are positive, reducing both by the
   same amount relaxes the other rows and strictly decreases cost.
   Terminal membership persists by nesting. Thus a single SOCP
   gives exactly the minimum weighted slack \(H_N=[F_N]_+\) and
   the largest feasible zero-slack gap \(d^\star=2[-F_N]_+\) when
   zero slack is feasible. There is no prescribed positive clearance.

For \(F_k=F_N(Z_k)\), a shift with the same gap yields

\[
 F_{k+1}\le F_k-(1-\lambda^{-1})[F_k]_+
                  -\lambda^{-1}\xi_{0|k}^\star .
\]

The positive part at least halves every \(N\) updates. Increasing
weights can favor future segments at the expense of the first one.
At zero, contact remains possible. A negative value guarantees a
projected gap of at least \(-2F_k\) metres from that update onward,
subject to continued coverage and extension. The certified gap cannot
decrease. Physical distance can vary. Positive slack gives no strict
separation guarantee. On a compact invariant feasible domain with a
continuous slack value and successors, the information state approaches
the zero-slack set uniformly. The geometric rate applies to the value.

## Observer startup and feedback admission

Initialize both observers with error coverage at \(a\le0\). The broad
relative-velocity prior in Appendix B gives
\(\tau_o(a)(P_o)_{22}\ge U_s^2\), so it cannot satisfy the strict
sensing test at startup. Use the covered level at feedback admission
\(t_0=0\) to check \(\bar\tau_o\ge\max\{\tau_o(t_0),s_o/\alpha_o\}\).
Require valid readouts, sensing and operating bounds and a feasible
initial plan with the entrance inclusion. Earlier observation alone
does not guarantee admission.

## Assumptions and scope

- The radar metric \(W_o\) satisfies the strict dissipation inequality.
  The process weight \(W_oR_o^{-1}W_o\) gives an exact maximum over
  three independent complex disks. Physical errors can be correlated.
  Compute \(s_o=\epsilon_\rho^2+S_\sharp(b_{\max})\) once from
  the sensor and motion bounds. The radar level evolves as
  \(\dot\tau_o=-\alpha_o\tau_o+s_o-|\nu|^2\).
- Two constant-gain filters represent the family
  \(\hat z_E(\zeta)=x_E+\zeta b_E\) for all unit headings. A separate
  auxiliary path ends at the true heading at each evaluation time.
  The innovation inequality holds along that path. Integration gives
  pointwise conditional error coverage. The auxiliary innovation is
  unavailable online and does not enter the radar storage.
- The ego filter needs a continuous-time position signal with bounded
  error. A sampled GNSS receiver requires a certified reconstruction
  between fixes. At each correction, intersect the propagated arc with
  the position test and retain a shortest covering arc. Empty sets
  signal inconsistent bounds. No window history is needed.
- Use the full body-velocity radius, including the arc contribution,
  to derive target course and sideslip bounds. Course feedback needs
  a valid readout between corrections and on both sides of each one.
  The readout can jump while the joint storage remains continuous.
- The target follows the kinematic bicycle yaw law with positive
  speed and absolutely continuous sideslip. Bound the sideslip
  rate by \(B_\beta\) in rad/s. Expand the sideslip interval to
  each endpoint for corner support and over the full arc for corner
  acceleration. The additional bound is
  \(|z|V_{i,+}B_\beta/l_{r,C}\) in \(\mathrm{m/s^2}\).
  The independent total jerk bound in \(\mathrm{m/s^3}\) includes
  rotation of centripetal acceleration. The constant-gain observer
  can have persistent tracking error during a uniform turn.
- The physical vehicle uses the modified Fiala law. For the error
  dynamics, a tangent extension retains coupled slip and capacity
  slopes and bounds the force discrepancy beyond the cut. The
  capacity secant stays finite at full braking if the nominal
  command stays uniformly inside its limits. Certify one gain and
  metric at every increment vertex with the same residual bounds.
  Hard constraints cover both nominal and physical trajectories.
- Terminal membership \(c_N\in\mathcal C_f(d)\) must be jointly
  conic in the center and gap. An extension at the same gap must
  cover every compatible exit with one successor. Appendix D uses
  a repeatable transition in a fixed compact convex graph. The
  center repeats while the physical state can change.

## Corner projections on the unit circle

At each endpoint the operating bounds on course and yaw rate give
a common arc of travel directions in the segment entrance axes.
Future segments and the terminal witness use this arc and the full
sideslip range. For the observed segment, intersect the arc with
directions allowed by the velocity disk and the positive speed band.
For example, a disk centered at \(10+0\mathrm i\) m/s with radius
10 m/s and a minimum speed of 10 m/s limits directions to
\(\pm60^\circ\) before intersection. The disk contains zero, so it
cannot provide the separate course readout required by feedback.

For each corner, find the course that aligns it with the negative
normal at the midpoint of the sideslip interval. Reduce its angular
distance to the admissible directions by the sideslip half-width,
clamping at zero. The corner radius times the cosine of this angle
gives the maximum projection over the product of the two sets.
Reject empty sets as inconsistent. These calculations precede the
SOCP. A shift can only shrink the sets on a newly observed segment,
so it preserves the previous corner bounds. The comparison is for
the same segment and data. It does not imply uniformly tighter
projections than the earlier course-rate extrapolation.

## Comparing projection bounds

Exact priority holds for fixed projection data. To assess removing
the earlier fixed-kernel calculation, hold the information state,
observer update, hard constraints, normals, geometry and terminal
witness tests fixed. Compare uniform projections U with a version C
that improves only positive-time first-segment lower bounds. Let
\(g\) be the greatest such increase, in metres. For the kernel in
revision `8197c2f`, this is

\[
 g=\max_{i,r:\tau_r>0}
 [\sqrt{S(\tau_r)}R_{n_i}-D_{\tau_r|0}(n_i)]_+ .
\]

Each first-stage peak can increase by at most \(g\) on reverting to U,
since the two chord weights are nonnegative and sum to one. Adding
\(g\) to the first slack of a C optimizer preserves its gap under U.
Conversely every U plan works for C. Reducing a positive C gap by up
to \(g\) preserves zero slack if the gap covers the loss. Consequently

\[
 0\le F_U-F_C\le g,\quad 0\le H_U-H_C\le g,\quad
 0\le d_C^\star-d_U^\star\le g .
\]

Thus \(H_U>g\) rules out zero slack for C, and \(d_C^\star>g\)
guarantees a positive gap for U. At fixed model data the kernel
loss at the planning instant is a constant plus nonnegative multiples
of \(\sqrt{1-\gamma\tau_o(0)}\) and
\(\sqrt{a_o(\tau)\tau_o(0)+b_o(\tau)}\).
It is concave in the entrance level. Evaluating both ends of its
certified level interval for each tested direction and time gives
an offline upper bound on \(g\). Changing the observer, model or
terminal constraints requires a separate comparison.

## Reproducible checks

### Ego observer

Run `python scripts/verifyEgoDisk.py` with NumPy, SciPy, CVXPY and Clarabel.
The grid runs from 0.25 to 4.00 s⁻¹ in steps of 0.01 s⁻¹. For numerical
scaling, the metric and supply weights are divided by 100 and the
objective is multiplied by 100. The script requires a margin of
\(10^{-6}\) on the scaled inequalities and checks all original matrix
and scalar residuals after recovering the gain.

The example uses the simulation bounds from
`src/config/collisionAvoidanceControllerConfig.m` for position (0.04 m),
acceleration (0.03 m/s²) and yaw rate (0.0015 rad/s). The assumed
physical acceleration limit is 3 m/s² and the initial speed bound
is 20 m/s. Among 376 designs, the smallest conditional velocity
objective occurred at 1.04 s⁻¹. The gain was approximately
\((2.60988,2.04859)^\top\), with steady conditional radii of
0.08684 m and 0.09640 m/s. The search establishes a grid result only.

The script checks the innovation inequality, numerical integrals of
the supply, disconnected arcs and inconsistent cuts. In 128,000
synthetic samples it checks the conditional ellipsoid, heading arc
and body disk, including both limits at 25,600 corrections. The
zero-noise cases reuse the gain with reduced bounds. The tests use
piecewise constant body acceleration, yaw rate and sensor biases,
matrix exponential propagation, 20 ms checks and 100 ms corrections.

For the following comparison, the true forward speed is 15 m/s.
The sensor biases are constant at the stated magnitudes, directed
along the imaginary axis for position and the real axis for acceleration,
with positive gyro bias. The prior two-window results can be reproduced
by running the script at `334e814:scripts/verifyEgoDisk.py`. Both designs start
without heading information. Only the new filter uses a continuous
position signal. The comparison excludes any repeated-pole design.

| Yaw rate (rad/s) | Two windows at 6 s (m/s) | LMI at 6 s (m/s) | LMI at 20 s (m/s) |
| ---: | ---: | ---: | ---: |
| 0 | 15.073 | 16.265 | 15.096 |
| 0.02 | 3.118 | 16.263 | 11.784 |
| 0.20 | 0.389 | 12.207 | 1.394 |

These are body-velocity radii. At 0.20 rad/s and 6 s the conditional
term is 1.255 m/s and the arc adds 10.953 m/s. The objective omits
both the transient and the arc width. The numerical checks establish
neither feedback admission nor real-sensor or closed-loop performance.

### Projection and barrier


Run `python scripts/verifyCornerSupport.py` with NumPy to compare
the disk direction test with projection onto a radial speed segment.
The [corner check](../scripts/verifyCornerSupport.py) independently
bisects the feasible angle and maximizes the projection on lifted
intervals. It checks the shift inequality for the support and covers
disconnected intersections, tangencies, zero centers and empty sets.

Run `python scripts/verifySingleSocp.py` from the repository root with
NumPy, SciPy and Clarabel. The [verification script](../scripts/verifySingleSocp.py)
uses a fixed seed. Each synthetic problem has a scalar plan, one to
eight segments and four terminal corner rows. Matched endpoint
slopes make the analytic peak affine in the plan, so two LPs provide
an independent oracle for the signed SOCP. The comparisons cover all
three signs, terminal contact, the bounds above for synthetic first-stage
improvements and 300,000 direct peak versus cone checks. They do not
measure the benefit of the kernel on a vehicle trajectory.

### A necessary actuator check for one trial design

The script combines the nominal 2,273 kg curb mass from
[mncavVehicleConfig](../src/config/mncavVehicleConfig.m) with
[simulation defaults](../src/config/collisionAvoidanceControllerConfig.m)
for tire friction, road load and sensor bounds. It takes only the
radar metric from [verifyInnovationTube](../scripts/verifyInnovationTube.m)
and uses \(\alpha_o=2\) per second. The trial domain includes matched
straight motion at 15 m/s and uses the acceleration and jerk magnitudes
of a uniform 50 m radius turn at this speed, 4.5 m/s² and 1.35 m/s³.
Assume 50 m sensing range and 4 m/s relative speed limit. These are
illustrative bounds, without vehicle calibration.

At the straight trim, project the shifted shape inequality onto
longitudinal relative position and speed. Write \(X\) for this
principal block of \(\Xi\), \(y\) for its cross column with the
force ratio and \(t=\Xi_{\beta_r\beta_r}\). With
\(k=(K_{o,1},K_{o,2})^\top\) and equal friction \(\mu\), set

\[
 L=\begin{bmatrix}0&1\\0&-F_d'(V)/m\end{bmatrix}
      +\alpha_o I/2,\qquad b=(0,\mu g_{\rm grav})^\top .
\]

The two rows receive rate feedback only through the actuator state.
Dropping positive semidefinite residual terms leaves the necessary
inequality \(LX+XL^\top-by^\top-yb^\top+kk^\top/\gamma\preceq0\).
Solve \(LG+GL^\top=bb^\top\) and take \(Q=G^{-1}\) for this positive
definite solution. Tracing against \(Q\) uses
\(L^\top Q+QL=Qbb^\top Q\). Positivity of the joint shape gives
\(t-2y^\top Qb+b^\top QXQb>0\). Combining yields

\[
 t>k^\top Qk/\gamma > (s_o/\alpha_o) k^\top Qk.
\]

For this trial the required force-ratio radius exceeds 1.0387.
The hard interval \([-1,1]\) permits a radius of at most one.
This excludes this metric and domain together, even before testing
the other vertices. The obstruction is independent of the signed
objective. For any replacement design verify the common LMI, observer
warmup and admission, actuator and operating margins, positive terminal
witness and \(F_0<0\) on one unchanged parameter set.

## Implementation boundary

The [MATLAB notes](../scripts/pcbfExperiments.md) describe an
unweighted objective and command admission for strictly certified
plans. The manuscript assumes continued execution of signed-objective
minimizers, including at positive values. Neither the numerical checks
nor the analytical derivation establish closed-loop vehicle performance.
