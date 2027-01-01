# State Estimation and Predictive Control Barrier Functions for Vehicle Collision Avoidance

The [manuscript](manuscript.tex) derives an output-feedback predictive
control barrier function (PCBF) for two moving vehicles. Each update
plans \(N\) continuous feedback segments of duration \(T\) seconds and
executes the first. The horizon always spans \(NT\) seconds.

## Three steps in the argument

1. **Innovation dissipation.** For independent complex error, innovation
   and disturbance vectors, the largest innovation weight is \(1/R\).
   At this weight the gain must be \(L=\Sigma C^{\mathsf H}/R\).
   The Riccati equation gives the least instantaneous shape derivative
   for fixed coefficients and current shape. Since the gyro channel
   depends on the estimate, future velocity radii have no such ordering.
   The ego metric evolves with the measurements. The radar metric is fixed.
   Only radar innovation power enters tracking and estimation with opposite signs.
2. **Continuous projection.** The four corners share the same endpoint
   position bounds. Their largest peak depends on \(L_0-L_1\) and a
   common affine term. Linear rows and at most one rotated cone per
   arc enforce the complete bound.
3. **Fixed clearance.** Choose \(d>0\) in metres and require the same
   gap on the terminal extension. Minimize the weighted stage slacks
   \(B_N(Z)=\min\sum_{j=0}^{N-1}\lambda^j\xi_j\), with \(\lambda=2^{1/N}\).
   The stage slacks follow
   [Huang et al. (2025), Eq. (8)](https://doi.org/10.23919/ECC65951.2025.11187291).

A shift gives \(B_N(Z_{k+1})\le\lambda^{-1}(B_N(Z_k)-\xi_{0|k}^{\rm opt})\).
Every executed arc has projected clearance at least
\(d-\xi_{0|k}^{\rm opt}\ge d-B_N(Z_k)\). For \(0<\varepsilon<d\),
the sublevel \(B_N\le d-\varepsilon\) is invariant under the coverage
and terminal assumptions. Admission in this sublevel certifies at least
\(\varepsilon\) metres from the first segment. With \(B_N(Z_0)>d-\varepsilon\),
continued feasibility and coverage give entry within
\(\lceil N\log_2(B_N(Z_0)/(d-\varepsilon))\rceil\) updates. The bound
does not guarantee clearance before entry. Exact zero slack can take
infinitely many updates. A zero projected gap permits contact.

Among weight sequences with \(w_0=1\), the chosen weights are
componentwise minimal for the stated shift bound on every nonnegative
slack vector. Testing a unit slack at index \(j\ge1\) requires
\(w_j\ge\lambda w_{j-1}\). Summing these inequalities against the
slacks proves sufficiency.

## Recentering after a measurement

Use the observed radar level to fix \(R^2=1-\gamma_o\tau_o\). At
each vertex \(v\) of the observation box impose
\(\|v-c_0\|_P^2\le R^2+\eta(\|v-c^-\|_P^2-R^2)\) with a common
\(\eta\in[0,1]\). Each row uses one rotated cone. The difference is
convex in the physical state, so the constraint covers the intersection of the
box and prior ellipsoid. Use \(\eta=0\) at startup. Later \(\eta=1\)
admits the previously predicted center. This sufficient test includes
all centers from the triangle test and may include more.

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
With unit output weight and ego observation factor \(J\) satisfying \(J^*J=H_m\), use
\(n=-Jz_E\), \(y=-J\hat z_E\) and \(G=G_EW^{-1/2}\) in the common lemma. The correction
has the positive sign in the ego error equation. Only radar innovation
power cancels in the joint tracking storage.

Write \(P_o\) for the radar metric throughout, \(\gamma\) for the
longitudinal command and \(\gamma_o\) for the radar storage weight.

## Offline feedback gain

Fix the observer parameters and cap, the readout box \(\mathcal N\),
the operating and nominal domains, the increment vertices and the
generators for the model residual. Use \(P=\Xi^{-1}\) and \(Y=K\Xi\).
For a state and input vertex pair \((J_x,J_u)\), use the same input
matrix in \(J_x\Xi+J_uY\) and the readout block \(J_uY\).
The latter acts on \(P n_b\), recovering \(J_u K n_b\).
For a fixed input map, take \(J_u=G\) at every vertex.

Choose \(\mu_b>0\) before solving. The readout block has diagonal
weight \(\mu_b\Xi\). The Schur complement at every readout vertex
ensures
\[
 \operatorname{tr}\Lambda+\mu_b\max_{n\in\mathcal N}n^\top P n\le\sigma .
\]
Here the diagonal multiplier \(\Lambda\) covers only residuals
independent of \(K\). The metric bound on the readout may be
conservative. Making \(\mu_b\) a decision variable would introduce
a bilinear product. For fixed data the LMIs give a sufficient storage
certificate. Recover \(K=Y\Xi^{-1}\) and check the domain, hard
constraints and terminal extension with that gain and metric.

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
- The velocity readout uses the intersection of the full ellipsoid
  with unit heading. Its minimum enclosing disk has radius at most
  \(\sqrt{\tau_E(t)(\Sigma_E(t))_{22}}\). Keep the corrected center and
  radius together for target velocity, sideslip and course. The center
  can move, so directional bounds can change in either direction.
  Leave the observer state unchanged. Coverage needs no fixed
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
- Terminal membership for the chosen gap must have a conic description
  in the center. A zero-slack extension at that same gap must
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

## One cone for all corners

Set \(x=L_0-L_1\). For each corner the maximizing fraction is
the projection of \((x+T_{1,z}-T_{0,z}+C_z)/(2C_z)\) onto \([0,1]\)
when \(C_z>0\). For zero curvature, compare the two endpoints.
Split at branch boundaries and intersections. Keep one uppermost
polynomial per interval and merge adjacent intervals with identical
polynomials. Removing a dominated corner in advance saves candidate
branches and can avoid redundant intersection tests. It leaves the
envelope and its breakpoints unchanged.
Represent each upward slope jump by a positive part. On a curved
piece of length \(\ell\) starting at \(a\), the contribution per
unit of curvature is
\(\min\{u^2/2+\ell v : u+v\ge x-a,\ v\ge0\}\).
Combine all weighted squares in one rotated cone. An entirely
piecewise linear envelope needs only linear rows. Recompute the
pieces when the geometric data change and compare all original
corners in the shift proof.

One arc per segment plus a terminal self-loop needs at most \(N+1\)
projection cones. The count excludes the entrance and hard constraints.
The cone dimension and number of linear rows vary with the pieces.
This count alone gives no solve-time comparison.

### Optional preprocessing

To test whether \(w\) dominates \(z\), the common affine terms cancel.
Let \(x=T_{0,w}-T_{0,z}\), \(y=T_{1,w}-T_{1,z}\) and \(C=C_z-C_w\).
Discard \(z\) if \(x,y\ge0\) and \([C-x-y]_+^2\le4xy\).
The pruning check converts the supplied coefficients to exact
fractions before subtraction to preserve tangencies. Keep one copy
of ties. For full arcs centered at angle zero and
symmetric sideslip intervals, take the sign of the imaginary part
of \(-n\) for each fixed longitudinal coordinate. Either sign works
at zero. If \(\operatorname{Re}(-n)\ge0\) the front corner alone
suffices. Reflection symmetry of a disconnected set does not give
this rule. Recompute dominance after each update. The shift proof
compares all original corners.

## Comparing projection bounds

To compare projection bounds, fix the design gap, information state,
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
Conversely every U plan works for C. Consequently the corresponding
minimum weighted slacks satisfy \(0\le B_U-B_C\le g\). If
\(B_C+g\le d-\varepsilon\), both tests certify the requested clearance.
At fixed model data the kernel
loss at the planning instant is a constant plus nonnegative multiples
of \(\sqrt{1-\gamma_o\tau_o(0)}\) and
\(\sqrt{a_o(\tau)\tau_o(0)+b_o(\tau)}\).
It is concave in the entrance level. Evaluating both ends of its
certified level interval for each tested direction and time gives
an offline upper bound on \(g\). Changing the observer, model or
terminal constraints requires a separate comparison.

## Reproducible checks

### Gain and storage

Run `python -B -W error scripts/verifyGainCertificate.py` with NumPy,
SciPy, CVXPY and Clarabel. The [check](../scripts/verifyGainCertificate.py)
solves two synthetic SDPs with normalized coordinates, recovers the
gains, rebuilds the matrices and checks their quadratic forms against
the error dynamics for convex mixtures of vertices. It tests the
algebra independently of any vehicle parameters.

### Fixed-gap formulation

Run `python -B -W error scripts/verifyArcCertificate.py` with Python 3.13,
NumPy, SciPy, CVXPY and Clarabel. The [check](../scripts/verifyArcCertificate.py)
differentiates both storage functions and tests entrance inclusion,
strict improvement, the full arc envelope and the clearance recurrence.
It compares the left tail, slope jumps and curved intervals before
and after pruning. It solves paired conic programs with the same affine
data, first with one cone per corner and then with the combined
representation. Every returned plan is checked against the unmerged peaks.

The remaining checks use separate assumptions or an earlier objective.
They do not verify the complete fixed-gap vehicle controller.

### Ego observer

Run `python -B -W error scripts/verifyUnitHeadingDisk.py` with NumPy.
The reference function `velocity_disk` takes the estimated body velocity in
m/s, the estimated inertial-to-body rotation, the unscaled trailing
shape block in that order, and the error level. Its first two outputs
are the center and radius in m/s. The third is \(t=1/s\) for verification.
An empty intersection signals inconsistent data.

For \(h>0\) the reference code bisects the equivalent increasing equation
\[
 (t-h)\big[a_\perp(t+h)+2\beta h/t\big]=\beta\Delta,\qquad
 \beta=|b|^2/c,\quad
 h\le t\le\sqrt{h^2+\beta\Delta/a_\perp}.
\]
It evaluates the symmetric case \(h=0\) directly. The checks reconstruct
a diameter in the full complex ellipsoid and compare whole conditional
disks over sampled heading angles. They cover 3,000 random shapes, 22
special cases, two empty intersections and 3,000 independent tests of
the dissipation identity. These floating-point checks use no directed
rounding.

Run `python -B -W error scripts/verifyEgoDisk.py` with NumPy and SciPy.
It checks dissipation, covariance under changes of origin and the raw
linear projection on 3,000 random states. It integrates the continuous
equations with DOP853, recenters once per second and checks both velocity
disks at intervals of 0.01 s. All 10,800 sampled states passed the level
and velocity checks at tolerance \(10^{-8}\) in SI units.

The script uses synthetic kinematics and continuous position, acceleration
and yaw rate with error bounds of 0.025 m, 0.035 m/s² and 0.002 rad/s.
The speed cap is 23 m/s and decay rate is 0.5 s⁻¹. In the script's
unit-output convention, the initial shape is diagonal with entries
0.01, 1000 and 3 in SI units. The original runs use IMU weights of
0.5 s⁴ and 100 m² s² with and without regularization. A second check
uses \(\kappa=0\) and weights \(R_E/\epsilon_a^2,R_E/\epsilon_{\dot\psi}^2\)
for \(R_E=\epsilon_p^2\). Multiplying the shape by \(R_E\) and dividing
the level by \(R_E\) recovers the sensor-normalized equations with total
supply 3 and the same disk.

The script prints each matched error and radius in m/s at 12 s. Its
window checks bound the original radius, which also bounds the new one.
They establish no common excitation margin, continuous course accuracy,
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
the other vertices. The obstruction is independent of the objective. For any replacement design verify the common LMI, observer
warmup and admission, actuator and operating margins, positive terminal
witness and \(B_N(Z_0)\le d-\varepsilon\) on one unchanged parameter set.

The [steady-turn check](../scripts/verifyJointWitness.md) and
[standalone script](../scripts/verifyJointWitness.py) document the
separate fixed-policy feasibility test and its limitations.

## Implementation boundary

The [MATLAB notes](../scripts/pcbfExperiments.md) describe an
unweighted objective and command admission for strictly certified
plans. The manuscript assumes continued execution of fixed-gap
weighted-slack minimizers under the stated coverage conditions. Neither the numerical checks
nor the analytical derivation establish closed-loop vehicle performance.
