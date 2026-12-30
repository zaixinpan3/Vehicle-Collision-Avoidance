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
   and endpoint bounds. Up to four projection cones on an observed arc
   and two on each symmetric future or terminal arc bound the peaks
   by \(\xi_j-d\), in metres, even when the supporting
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

Among weight sequences with \(w_0=1\), the chosen weights are
componentwise minimal for the stated shift bound on every nonnegative
slack vector. Testing a unit slack at index \(j\ge1\) requires
\(w_j\ge\lambda w_{j-1}\). Summing these inequalities against the
slacks proves sufficiency.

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

Initialize both observers with certified priors at \(a\le0\). The broad
relative-velocity prior in Appendix B gives
\(\tau_o(a)(P_o^{-1})_{22}\ge U_s^2\), so it cannot satisfy the strict
sensing test at startup. Use the covered level at feedback admission
\(t_0=0\) to check \(\bar\tau_o\ge\max\{\tau_o(t_0),s_o/\alpha_o\}\).
Require valid readouts, sensing and operating bounds and a feasible
initial plan with the entrance inclusion. Earlier observation alone
does not guarantee admission.

For a cold start, take the first GNSS fix as origin and initialize the
three complex ego estimates to zero. Choose a positive definite shape
matrix and cover the initial errors using the position error, speed
cap and unit heading magnitude. Propagate the estimate, Riccati
matrix and scalar level through warmup and every feedback segment.
With ego observation factor \(J\) satisfying \(J^*J=H_m\), use
\(n=-Jz_E\), \(\nu=-J\hat z_E\) in the common lemma. The correction
has the positive sign in the ego error equation. Only radar innovation
power cancels in the joint tracking storage.

Write \(P_o\) for the radar metric throughout, \(\gamma\) for the
longitudinal command and \(\gamma_o\) for the radar storage weight.
The residual box uses positive diagonal multipliers \(\Lambda\), with
\(\sigma=\operatorname{tr}\Lambda\). The uniform choice
\(\Lambda=(\sigma/j)I\) recovers the earlier ball bound. Only the offline
matrix test changes.

## Assumptions and scope

- The radar metric \(P_o\) satisfies the strict dissipation inequality.
  The process weight \(P_o R_o^{-1}P_o\) gives an exact maximum over
  three independent complex disks. Physical errors can be correlated.
  Compute \(s_o=\epsilon_\rho^2+S_\sharp(b_{\max})\) once from
  the sensor and motion bounds. The radar level evolves as
  \(\dot\tau_o=-\alpha_o\tau_o+s_o-|\nu|^2\).
- In rotating axes the ego coordinates are position relative to a fixed
  origin, body velocity and conjugate heading. The measured GNSS
  position enters a homogeneous row. Its error bound must hold between
  fixes. The gyro error multiplies the estimated state in the error
  equation, giving a rank-one term in the Riccati flow.
- The exact velocity projection of the error ellipsoid has radius
  \(\sqrt{\tau_E(t)(\Sigma_E(t))_{22}}\). Coverage needs no fixed
  acceleration direction. With zero measured acceleration and a zero
  initial estimate, the estimate stays zero regardless of GNSS position.
- The optional \(\kappa>0\) term uses unit heading magnitude and may
  introduce bias. Its motion-independent upper bound in Appendix B
  exceeds the speed cap. That limitation applies to the bound alone.
  The alternative test uses the distance of elapsed time from the
  span of a constant and measured position on each window. This distance
  vanishes for exact constant nonzero inertial velocity. A uniform lower
  bound must account for all admissible sensor errors when using this test.
  Neither test requires a history buffer in the observer.
- Course feedback may use any causal angle readout with a certified
  error bound on the common lift throughout the horizon and terminal
  continuation. The direction of the current velocity disk center
  qualifies if the disk excludes zero and its tangent half-angle
  stays within that bound. Include both ego and radar uncertainty.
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

The same condition tests an online cone and a pair of corners.
For any signed \(C\), require \(x,y\ge0\) and
\([C-x-y]_+^2\le4xy\). Online, use the endpoint margins
\(x=\xi-d-u_{0,z}\), \(y=\xi-d-u_{1,z}\) and \(C=C_z\).
The cone bounds the absolute value of its auxiliary variable,
so the only linear row needed for it is \(\omega\ge C-x-y\).

To test whether \(w\) dominates \(z\), the common affine terms cancel.
Use \(x=T_{0,w}-T_{0,z}\), \(y=T_{1,w}-T_{1,z}\) and \(C=C_z-C_w\).
The pruning check converts the supplied coefficients to exact
fractions before subtraction to preserve tangencies. Keep one copy
of ties. For full arcs centered at angle zero and
symmetric sideslip intervals, take the sign of the imaginary part
of \(-n\) for each fixed longitudinal coordinate. Either sign works
at zero. If \(\operatorname{Re}(-n)\ge0\) the front corner alone
suffices. Reflection symmetry of a disconnected set does not give
this rule. Recompute dominance after each update. The shift proof
compares all original corners.

With one arc per segment, the total including the terminal self-loop
is at most \(2N+4\) projection cones, at most 24 for \(N=10\) versus
44 without pruning. This count excludes the hard constraints.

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
of \(\sqrt{1-\gamma_o\tau_o(0)}\) and
\(\sqrt{a_o(\tau)\tau_o(0)+b_o(\tau)}\).
It is concave in the entrance level. Evaluating both ends of its
certified level interval for each tested direction and time gives
an offline upper bound on \(g\). Changing the observer, model or
terminal constraints requires a separate comparison.

## Reproducible checks

### Ego observer

Run `python -W error scripts/verifyEgoDisk.py` with NumPy and SciPy.
The script checks the dissipation identity, a change of origin and
attainment of the velocity projection on 3,000 random states. It then
integrates the continuous equations with DOP853, changing origin at
each second and preserving Hermitian symmetry to roundoff.

These illustrative inputs are separate from the MATLAB configuration.
Continuous position, acceleration and yaw rate have error bounds of
0.025 m, 0.035 m/s² and 0.002 rad/s. The speed cap is 23 m/s. The
initial shape is diagonal with entries 0.01, 1000 and 3 in SI units.
The decay rate is 0.5 s⁻¹ and the weights are 0.5 s⁴ and 100 m² s².
Each entry below gives the body-velocity error and projected radius
in m/s at 12 s from a cold start.

| Synthetic motion | \(\kappa=0\) | \(\kappa=0.001\) m² |
|---|---:|---:|
| Straight at 15 m/s with zero measured acceleration | 15.000 / 30.040 | 15.000 / 22.423 |
| Turn at 15 m/s and 0.20 rad/s | 0.164 / 0.486 | 0.158 / 0.483 |
| Reversing lateral acceleration with 15 m/s longitudinal inertial speed | 0.170 / 0.818 | 0.158 / 0.816 |

All 7,200 sampled states at 0.01 s intervals satisfied the level and
velocity inequalities within 1e-8 in SI units. For a 4 s window the
regularized uniform bound was 668.8 m/s. The script also checks the
motion-dependent moment conditions and bound on 36 individual windows
from the turn and reversal using numerical quadrature. These examples
do not establish a common excitation margin, continuous course accuracy,
sampled sensor performance, Fiala compatibility or PCBF feasibility.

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
slopes in the original 640 solves make the analytic peak affine in the plan, so two LPs provide
an independent oracle for the signed SOCP. The comparisons cover all
three signs, terminal contact, the bounds above for synthetic first-stage
improvements and 300,000 comparisons of the criterion, peak and
cone with positive, zero and negative curvature. All agreed. The
maximum objective discrepancy in the LP comparison was below 2e-11 m.

The symmetry reduction preserved the full peak on 15,000 arcs,
including axis normals and full circles. The 80 paired SOCP tests
share both endpoint maps across corners and check the returned plans
against all original rows. With Clarabel 0.11.1 all 160 solves returned
`Solved`. The largest discrepancy in value, weighted slack or gap was
below 1.4e-10 m, and the largest original-row violation was below
3.5e-11 m. Independent scalar minimization of the full value agreed
within 6e-10 m. These checks use synthetic scalar plans.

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
force ratio and \(t=\Xi_{\gamma\gamma}\). With
\(k=(K_{o,1},K_{o,2})^\top\) and equal friction \(\mu\), set

\[
 L=\begin{bmatrix}0&1\\0&-F_d'(V)/m\end{bmatrix}
      +\alpha_o I/2,\qquad b=(0,\mu g_{\rm grav})^\top .
\]

The two rows receive rate feedback only through the actuator state.
Dropping positive semidefinite residual terms leaves the necessary
inequality \(LX+XL^\top-by^\top-yb^\top+kk^\top/\gamma_o\preceq0\).
Solve \(LG+GL^\top=bb^\top\) and take \(Q=G^{-1}\) for this positive
definite solution. Tracing against \(Q\) uses
\(L^\top Q+QL=Qbb^\top Q\). Positivity of the joint shape gives
\(t-2y^\top Qb+b^\top QXQb>0\). Combining yields

\[
 t>k^\top Qk/\gamma_o > (s_o/\alpha_o) k^\top Qk.
\]

For this trial the required force-ratio radius exceeds 1.0387.
The hard interval \([-1,1]\) permits a radius of at most one.
This excludes this metric and domain together, even before testing
the other vertices. The obstruction is independent of the signed
objective. For any replacement design verify the common LMI, observer
warmup and admission, actuator and operating margins, positive terminal
witness and \(F_0<0\) on one unchanged parameter set.

The [steady-turn check](../scripts/verifyJointWitness.md) and
[standalone script](../scripts/verifyJointWitness.py) document the
separate fixed-policy feasibility test and its limitations.

## Implementation boundary

The [MATLAB notes](../scripts/pcbfExperiments.md) describe an
unweighted objective and command admission for strictly certified
plans. The manuscript assumes continued execution of signed-objective
minimizers, including at positive values. Neither the numerical checks
nor the analytical derivation establish closed-loop vehicle performance.
