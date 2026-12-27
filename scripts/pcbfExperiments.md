# Fixed-horizon PCBF implementation

[Sections IV and V](../paper/manuscript.tex) give the relative-coordinate
construction used at the [sensor entry](../src/controller/collisionAvoidanceController.m).
The [setup and field definitions](../README.md#controller-entry) describe
how to pass an observer prior and continue one stream. The horizon is
fixed by `contract.steps` for that stream. The terminal condition is
part of every optimization. At each decision the controller issues
the first feedback policy for evaluation at live readings.

## Design before the first decision

[designPcbfSegment](designPcbfSegment.m) uses the observer estimates
of relative position and velocity, the true relative target course,
ego yaw rate, and both actuator states. The eight real coordinates
are deviations from a straight, speed-matched trim. Course and yaw
rate are measured with bounded error. A position translation changes
neither the nominal trim nor the two actuator rates.

The speed band, sensing bounds, local operating box, course error,
target motion model, tire uncertainty and separating direction apply
to every segment including any appended extension. A finite forecast
alone cannot justify their validity on an unbounded run. The band must
contain the true target speed at all times. The observer must remain
able to resolve the course and certify forward motion. The local
existence proof with a zero course column in Appendix F is analytical.
The runtime still checks the course at every reading.

[Observer design](../src/estimator/nrmmContinuousDesign.m) applies
one projection LMI to the three radar coordinates and the two ego
translation coordinates. It selects a metric for each observer before
admission. In the rotating axes the target acceleration has zero
nominal covariant derivative. The jerk bound enters the error supply
on every interval. The correction, its Gramian and the uncorrected
reference all use the same third-order chain. Removing the local
acceleration model can increase the uncertainty on turns. Regenerate
the observer design before starting a stream. With constant sideslip,
use the bound on \(|\dot A_C|\) in m/s³ from `tangentialJerkMaxMps3`.
A zero value requires constant tangential acceleration. The inertial
jerk bound is \(\operatorname{hypot}(J_A+V_+\Omega_+^2,3A_+\Omega_+)\).
The separate constant-acceleration forecast in `arcDisk` still assumes
that model. The rolling feedback uses the jerk bound.

The [affine enclosure](../src/estimator/nrmmJointEnclosure.m) bounds the
nonlinear tire forces with common uncertainty generators. Preserve the
eight state columns, charge the remaining terms to the residual, and use
block exponentials for the state, actuator-rate input and discounted
innovation Gramian. The [radar observer](../src/estimator/nrmmContinuousObserver.m)
charges \(\chi|\nu|^2\) to its level. Thus the disturbance in the
segment model is \(\sqrt\chi\,\nu\), and its injection is divided by
\(\sqrt\chi\). With this normalization the source is bounded by \(\alpha\)
and \(b_o(T)=1-e^{-\alpha T}\).

The radar metric and dissipation matrix share the scale \(\chi\), so
the generalized eigenvalue in 1/s is unchanged. The design reduces
its numerical value slightly and checks the resulting lower bound
by Cholesky factorization. The observer subtracts
\([\sqrt{m_o\tau_o}-\sqrt{s_d}]_+^2\) in the same scaled coordinates.
Only the process supply enters this square. The innovation and the
measurement noise allowance stay separate. Forecasts can drop this
nonnegative loss before the measurements arrive.

Regenerate prepared observer designs to store the process metric.
For the stored metric \(W\) and scaled dissipation matrix \(R_o\),
the design forms \(M=W R_o^{-1}W\) by a triangular solve, adds
a small diagonal allowance for roundoff and checks the block matrix
with diagonal blocks \(R_o,M\) and off-diagonal blocks \(W\).
The original diagonal cap still applies on the active channel subspace.
The process bound uses the smaller valid supply over the physical and
estimated boxes in both the level derivative and its nonlinear square.
Forecasts use the physical box alone.

The LMI can leave a residual of any rank. For a real positive definite
\(M\), the complex box maximum occurs at \(|d_i|=b_i\).
The three signed products \(M_{ij}b_i b_j\) for \(i<j\) can all align
if their product is nonnegative. Otherwise let \(p\le q\le r\) be
their magnitudes. The off-diagonal entries of the scaled form
\(\mathrm{diag}(b)M\mathrm{diag}(b)\) are those of \(-uu^\top\).
The absolute entries of \(u\) have pairwise products \(p,q,r\),
so the longest side has square \(qr/p\) and the two shorter sides
have relative lengths \(p/q,p/r\). The best collinear alignment gives
the entrywise absolute bound minus \(4p\). Closing the triangle adds
\((qr/p)[p/q+p/r-1]_+^2\) to that value. The code evaluates the
correction using only bounded ratios. This is the same phase calculation
as in the rank-one formula in the manuscript.

The MATLAB ego translation filter and heading estimate retain their
existing dynamics. The closed-form three-state ego schedule and joint
gain refinement in the paper are analytical results. The rolling
implementation designs the radar and feedback gains sequentially.

In [the segment design](designPcbfSegment.m) a continuous LMI
selects \(K\) so that \(F+\alpha I/2\) is Hurwitz, where
\(F=A+GK\). Actuator-rate correction uses the current readout
\(x_m(t)\) throughout the trajectory. The pointwise uncertainty
contains the nonlinear residual and \(GK\mathcal N\), with the course
and gyro errors bounded at every time. A continuous Lyapunov equation
gives the shape \(\Xi\) for this same gain. The implementation checks
the matrix inequality in physical coordinates.

With the normalized radar supply and a unit entrance bound, integration
gives \(S(t)=e^{-\alpha t}+(1-e^{-\alpha t})(\gamma+\sigma/\alpha)\).
The end of this same estimate permits a center shift of
\(\delta=1-\sqrt{S(T)}\) in the joint metric. Each segment uses one
second-order cone \(\|L(c'-z(T))\|_2\le\delta\), where \(L^\top L=P\).
The solver checks the same norm for every transition and the extension.
Hard state rows use the same tube on every subinterval with a derivative
reserve to first contact. The nominal actuator path is affine. Bound
it at both ends with the tube margin. The actual input is subject to
the feedback correction throughout. Tight domains and large uncertainty
can make the design infeasible.

### Terminal set with a common successor

The [terminal design](../src/controller/terminalSafeSet.m) solves one
additional SOCP at setup using the full enclosure and zero slack.
It maximizes a dimensionless radius around a common center \(b\).
The center and all sixteen vertices have separate nominal rate
decisions and the same exit center \(b\). The design computes
the symmetric \(P^{1/2}\) from the singular value decomposition of
the joint metric factor. The vertex directions are its inverse
applied to the signed coordinate vectors.

To reduce exposure to rounding at active constraints, the code uses
the average of the seventeen profiles at the center and moves each
vertex and its profile toward that pair by a fraction \(10^{-5}\).
It requires a positive radius and checks all seventeen transitions
again against the original bounds, including each corner peak.
A failed check stops setup. These floating-point checks do not
constitute interval certification. Start a new stream with a fresh
prior for `rollingPcbf-v7`.

## One optimization per decision

[solvePredictiveControl](../src/controller/solvePredictiveControl.m)
chooses \(N+1\) enclosure centers, \(N\) nominal rate vectors and
\(N\) nonnegative projection slacks in metres. It minimizes the
unweighted sum of the slacks as in Huang et al. (2025). The entrance test
uses the four vertices of the course and gyro intervals. After the
first decision a scalar weight permits recentering. Weight one
recovers the predicted successor even if the new measured box extends
beyond it. An empty intersection of the box and the predicted
enclosure is an inconsistency. The check
projects onto the two-dimensional box in the joint metric.

The observed arc uses the measured left projection, the nominal
endpoint \(z(T)\) and the observed radar level. The initial error
propagates under \(e^{FT}\). One adjoint Gramian gives the innovation
term and the projected contribution of each residual column \(B_l\).
For \(I_T=(1-e^{-\alpha T})/\alpha\) the residual loss in metres is
\(\sqrt{I_T}\sum_l\sqrt{B_l^\top Z_a B_l}\). The storage inequality
covers the resulting projection after the allowed center translation.
Future arcs use the full entrance enclosure. Their right projections
use \(z(T)\) with loss \(\sqrt{S(T)}\) times the entrance projection
radius, plus the rotation loss. They are independent of the chosen
successor center.

The position error disk is rotation invariant. For the estimated
center, maximize the projection loss over the vertices of its
operating box and the permitted yaw interval. At each vertex the
largest loss occurs at the allowed orientation closest to opposition
with the fixed normal. [pcbfHoldCone](pcbfHoldCone.m) enforces one
inequality per target corner, with at most four second-order cones
per arc. The four corners share the slack of their segment.

At the final center the solver enforces
\(\|P^{1/2}(c_N-b)\|_1\le\rho_f\) with eight auxiliary variables
and seventeen linear inequalities. All eight center coordinates
remain free within this set. The explicit terminal profile combines
the signed vertex weights and assigns the remaining weight to the
center. The solver verifies the extension to \(b\) and the repeated
transition at \(b\). These two segments serve only as witnesses.
The applied rate always comes from the first predicted policy.

For each corner \(z\), [pcbfProjectionRequirement](pcbfProjectionRequirement.m)
takes its two endpoint deficits \(u,v\) and its coefficient \(C_z\)
in metres. The peak over the arc is
\(\max(u,v)+[C_z-|u-v|]_+^2/(4C_z)\), with zero correction for
\(C_z=0\). The two terminal transitions use the same
peak formula, stored in the columns of `prediction.certificate.terminalPeakM`.

The solver records signed peaks in `prediction.certificate.cornerPeakM`.
Each column corresponds to one arc. The positive part of its largest
entry gives `prediction.arcSlackM` for that arc. With one arc per segment,
`prediction.pcbfValue` is the sum of these entries in metres. The
solver checks each entry against the corresponding decision variable
with a numerical tolerance that plays no role in separation.

After checking the transitions and hard rows, the controller releases a
command only if every signed peak is strictly negative, including on
the extension. A zero optimum alone can permit contact.
For a non-strict solution the caller receives the diagnostic slack
values and no command. A numerical solver may return a boundary point
even if strict minimizers exist. The proof assumes exact feasibility
and a minimizer for the optimal-value claim.

## Execution and scope

The [sensor entry](../src/controller/collisionAvoidanceController.m)
returns `initialRate` and a `rateAt` evaluator for the first policy.
Every synchronized reading advances the observer over the elapsed time
since the preceding reading. The nominal profile uses \(e^{At}\) and
its input integral. The evaluator subtracts this nominal state from
the current readout and applies the same \(K\) used in the certificate.
At the next boundary the controller replays this history from the
entrance observer. It checks the reported rates, the actuator increments
and the measured actuator tube at the supplied times.

The continuous proof assumes the feedback is realized throughout the
trajectory. Finite sensor records cannot establish that condition by
themselves. A deployment must bound reconstruction, timing, integration
and actuation errors. The [offline gain study](verifyInnovationTube.m)
compares local matrices only. It provides no vehicle feasibility or
runtime results for this controller. Computations use floating-point
arithmetic without directed rounding. No vehicle-specific validation
or timing guarantee is asserted here.

## Observer and geometry utilities

The [ego schedule](./egoLmiSchedule.m) evaluates the closed form using
the current information matrix, level, IMU error bounds and rate limits.
The [observer test](../tests/egoLmiObserverTest.m) integrates the error
and information flows with and without acceleration.

The [body velocity disk](./egoBodyVelocityDisk.m) accepts the estimated
inertial velocity in m/s, the unnormalized complex heading estimate and
the velocity and heading block of the scaled shape. For the ego state
ordered as position, inertial velocity and phasor, use

```matlab
shape = level*(metric\eye(3));
[centerMps,radiusMps,tBracket] = egoBodyVelocityDisk(cHatMps,qHat,shape(2:3,2:3));
```

The calculation uses the unit modulus of the true phasor. It bisects
in \(t=1-x\) to retain small angular differences. A Cholesky factor in
heading and velocity order supplies the conditional radius. The final
allowance includes the shift from the ideal center to the bracket midpoint.
An empty heading intersection raises an error. With zero level the
heading estimate must be unit length.

The [disk checks](../tests/egoBodyVelocityDiskTest.m) cover conditional
slices, diameter endpoints, and inconsistent data.
These are floating-point checks. Formal enclosure needs a verified
bracket, outward rounding and an allowance for numerical center error.
The guarantee of a minimum radius concerns the stated ellipsoid and unit
heading. Additional physical constraints may restrict the set further.

The [algebraic heading calculation](./pcbfTargetHeading.m) uses the target
model in Sharma et al. (2026), equations (2), (17) and (59). At the same
sample, supply the ego body velocity disk in m/s, relative velocity in m/s,
target inertial acceleration in m/s², the scaled relative observer shape
\(\Sigma_k\) in the order \((\rho,s,a_C)\), and the target center of mass
to rear axle distance in metres. The vectors use ego axes. Use inertial
acceleration in these axes, including the rotation term. Inputs 7 and 8
are the optional ego phasor estimate and its error radius. Use 0 and 1
to omit the inertial heading when specifying further inputs.

For velocity center \(Z\) and acceleration center \(A\), the complex
ratio \(\lambda=A/Z\) cancels the center in \(a_C-\lambda w\).
The ellipsoid projection and ego velocity disk give a residual radius
\(r_\lambda\) in m/s². With reciprocal speed \(t\), the curvature
interval has endpoints \(t\,\mathrm{Im}(\lambda)\pm r_\lambda t^2\).
The lower endpoint is concave and the upper endpoint is convex
in reciprocal speed. Evaluating both at the two extreme speeds
therefore bounds the full range. The target
velocity uncertainty must exclude zero. An unresolved course or
inconsistent sideslip bounds raise an error.

The optional last two inputs are `rearSlipBoundMps` and
`sideslipRateBoundRadps`. Their defaults are zero. With positive
bounds the routine widens the sine interval before clipping to
\([-1,1]\) and taking the inverse sine. Use the same bounds and
rear axle distance in the hold calculation. These routines use
floating-point arithmetic without directed rounding.

The [heading checks](../tests/pcbfTargetHeadingTest.m) cover algebraic
inversion on accelerating and braking turns, joint uncertainty and
inconsistent data.

## Rectangular body projections

The [geometry routine](./pcbfTargetHold.m) uses the two endpoint
course intervals in the entrance axes. Input 3 is a two-by-two matrix
in radians, with lower and upper bounds in the rows and the start
and end times in the columns. Input 4 is the ordered sideslip interval
in radians. Inputs 5 and 6 bound the negative projected ego acceleration
and the target center acceleration magnitude in m/s².

For the common design, add the maximum accumulated ego yaw to the
bound on relative course at the right endpoint. On the observed
segment, expand the measured course interval by \(h\bar a_C/V_{\min}\)
on both sides at the right endpoint. This bounds the integral of
the absolute course rate in the entrance axes because speed is at
least \(V_{\min}>0\) throughout the segment. Subtract the sideslip
interval to obtain each target heading interval.

[pcbfFootprintSupport](pcbfFootprintSupport.m) projects the ego
rectangle over its yaw range and the target rectangle at each
endpoint along the opposite normal. Each row of `cornerSupportM`
contains one target corner's left and right projections in metres.
The corresponding entry of `cornerCurvatureM` uses that corner's
maximum acceleration scale over the signed sideslip interval.
`egoSupportM` bounds the ego support over the entire arc.

The first arc uses the smaller of the uniform and observed bounds
for each endpoint and coefficient of the same corner. The corner
order is fixed by `pcbfFootprintSupport`. A tighter bound for one
corner cannot increase its peak or change another corner's row.
At zero curvature the two endpoint inequalities suffice.

For the bounded deviations of Appendix A, pass the lead to the arc
start in seconds followed by the rear lateral speed bound in m/s and
the sideslip rate bound in rad/s. The later expanded sideslip interval
covers the entire arc. A positive rate bound requires `c.speedBoundMps`
to cover the target speed over that arc. The center acceleration and
jerk bounds must remain valid under the deviations.
