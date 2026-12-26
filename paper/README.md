# State Estimation and Predictive Control Barrier Functions for Vehicle Collision Avoidance

The [manuscript](manuscript.tex) studies a predictive control barrier
function (PCBF) under partial observation. At admission choose the
handoff time \(t_J\). At each sample \(m<J\), solve one second-order
cone program for the \(J-m\) remaining holds. Its optimal clearance
shortfall \(h_m\) is the barrier value in metres. Every possible terminal
information state must belong to \(\mathcal Z_f\), even for positive slack.

## Reading guide

- Section II-B considers moving targets with \(V_C(t)\ge V_{\min}>0\).
  The bicycle model of Sharma et al. (2026), equations (2) and (17),
  assumes constant tangential acceleration and sideslip at the center
  of mass on the modeled interval. The yaw rate depends on speed.
  Appendix A derives a jerk bound from this model.
- Section II-D measures separation from the target center of mass to the
  rotating ego rectangle. A single disk centered there covers the target
  through handoff and throughout the coast. Subtract the relative position
  from the ego footprint at the same time on each compatible history.
  The closed convex hull of this union plus the target disk gives the
  collision body. Requiring a common normal can exclude safe plans.
- Sections II and III bound relative motion and ego velocity. The ego
  observer discounts past GNSS fixes at a rate given by a two-channel
  LMI. Its closed form minimizes the instantaneous growth of every
  squared projection radius within this family. Coverage at a sample
  requires an admissible prior and bounded errors. Appendix C gives an
  excitation condition for a uniform bound in state coordinates.
  Equation (26) gives the smallest body velocity disk implied by the ego
  ellipsoid and unit heading alone. Each pair of reflected heading slices
  supplies a diameter lower bound. Maximizing it gives the disk center
  and radius. Equation (27) bounds the target velocity over
  the prediction horizon. Its projected speed during the entire coast
  requires a separate guarantee.
- Equation (28) recovers relative body heading from velocity and inertial
  acceleration in ego axes. The bicycle yaw law and a known distance from
  the target center of mass to the rear axle determine sideslip on the
  forward branch. The angular error bound requires \(R_k(0)<|\widehat V_k(0)|\)
  and retains the velocity and acceleration cross term. An ego phasor
  bound also gives inertial heading.
  The disk clearance does not require these estimates.
- Lemma 2 integrates the relative observer dissipation over a hold. The
  energy used by the radar correction and the remaining error level share
  one bound. The Gramian also bounds the correction for an arbitrary lead.
- Section IV subtracts uniform ego motion and transports the relative
  observer by the measured yaw. The measured acceleration terms cancel.
  The corrected displacement and velocity are available directly from the
  initial forecast and the live observer. Only yaw needs an extra integral.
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
- Section IV conditions every position and velocity row on the current
  tracking error and observer level. Equations (50)–(52) allocate the
  innovation budget across the remaining holds and the endpoint error.
  Each projection is at least as tight as the joint tube bound and
  recovers the live observer bound at its own node. Lemma 3 minimizes
  the quadratic interpolation bound between two projections along the
  same direction. The result is sharp for the scalar data and
  nondecreasing in each endpoint, which preserves the shifted plan.
- Section IV-F constructs a convex cover of the collision body. It
  preserves the factor \(s(1-s)\) in the acceleration allowance at
  fractional time \(s\). With the acceleration support in the chosen
  direction, (55) is the negative support of this cover. Conditioning
  shrinks the cover for a fixed future interval and the same retained
  plan. The argument imposes no nesting on consecutive observer ellipsoids.
- Section V assumes a terminal policy that preserves its safe set under
  every admissible successor and guarantees the prescribed clearance.
  The information state includes the previous input, so the switch must
  respect slew limits. Fix \(0<\vartheta<1\) at admission and allow
  shortfall \(\vartheta^{i-m}\xi\) on hold \(i\) in (61).
- Section VI proves \(h_{m+1}\le\vartheta h_m\) and entry at \(J\).
  For \(h_k<d_{\rm s}\), the gap on hold \(m\) is at least
  \(d_{\rm s}-\vartheta^{m-k}h_k>0\). From handoff onward it is at
  least \(d_{\rm s}\). Decrease alone cannot exclude contact from an
  arbitrary initial value.
- Section VII requires \(\langle n_f,V_F\rangle\ge\chi V_+\) throughout
  the zero-input continuation. Here \(V_+\) bounds ego energy speed and
  \(\chi\) bounds the positive projection of the ego body axis. Target
  speed alone cannot certify this directional condition. Appendix B
  shows that ego energy cannot increase. Transverse decay bounds the
  change in yaw by \(d_\perp/d_c\) and the loss of projected separation
  by \(\sqrt{1-\chi^2}\,d_\perp\), with \(d_\perp=v_\perp/\lambda_\perp\).
  For \(\chi=1\) the projected separation cannot decrease.

## Reoptimization and shift

For a covering rectangle centered at the target center of mass with
half-length \(a\) and half-width \(b\), use \(R_C=\sqrt{a^2+b^2}\).
The radar error budget must include errors in locating this center.
Equation (17) projects the observer ellipsoid to a separate position disk.
Appendix A adds the two radii at the current sample. The path projections
already include position error, so (54) adds only \(R_C\) to the swept
ego support. The same convention applies at terminal entry.

At a future node the joint tube coefficient is the support of a Firey
\(L_2\) sum. The path calculation retains the budget at each intermediate
node and gives a subset of this tube cover. If the hold cover before
adding the disk excludes zero, the direction from its closest point to
zero maximizes certified separation for that reference plan. Subtracting
\(R_C\) preserves the maximizing direction. Freeze it before solving.

Choose the admission axes, initial observer data, ego velocity disk,
model regions, ego yaw intervals, target radius, directions, tube
matrices and terminal tests once for the maneuver. Each physical hold
keeps its data until execution. At \(m\), update the corrected feedback
signal, observer level and previous input.
The initial center at \(m\) is free. The square root of the joint level
makes both its initial inclusion and its propagation second-order cones.
For each endpoint, propagate its row backwards through the fixed feedback
matrices. Appendix D merges adjacent blocks to evaluate the innovation
allowance in \(O(j-m)\) work for node \(j\). With a bounded number of rows
per node the preprocessing costs \(O((J-m)^2)\). The endpoint projections
are affine in the nominal decisions. The terminal row (69) uses the
fixed transverse allowance \(\sqrt{1-\chi^2}\,\bar v_\perp/\lambda_\perp\).

For \(C=M_i h^2/2\) the interpolation loss in (55) ranges from zero
when the endpoint difference in magnitude reaches \(C\) to \(C/4\)
at equal endpoints. After subtracting the footprint and required
clearance and adding the weighted slack, the two endpoint margins
\(x,y\) must satisfy \(x,y\ge0\) and \(\sqrt{x}+\sqrt{y}\ge\sqrt C\).
Equation (63) uses one auxiliary scalar and one cone per active hold
with \(C>0\). At \(C=0\) two affine inequalities suffice.

The [solver](../scripts/solvePcbfSuffix.m) reoptimizes the remaining
commands and initial center at every sample. The joint dissipation
inequality gives the next initial cone. Prepending the observed
transition to any admissible suffix gives a path allowed by the previous
budgets. Thus the old suffix passes the hard tests and each of its
clearance bounds holds or improves. Every surviving term in (62) loses
a factor \(\vartheta\). At \(J\) the maximum is zero and the terminal
policy takes over. The solver never needs the previous plan. The proof
requires the same handoff time throughout the maneuver.

For a fixed decision time and design data, the innovation budget is
convex and nondecreasing in the square root of the observer level.
The optimal slack is jointly convex in this parameter, the corrected
feedback signal and the last input under the stated terminal tests.
Local Lipschitz continuity holds on the relative interior of its finite
domain. The result gives no regularity guarantee at arbitrary boundaries.

## Verification

The [handoff tests](../tests/deadlinePcbfTest.m) verify one and four
holds, the shifted slack bound, hard terminal entry and convexity in
the live data. The [synthesis tests](../tests/jointSynthesisTest.m)
compare the gains with the constrained SDP, exercise both fallback
conditions and check slack decrease on two holds.
The [heading tests](../tests/pcbfTargetHeadingTest.m) check the
[algebraic estimate](../scripts/pcbfTargetHeading.m), its error bounds
and the jerk formula. The
[disk tests](../tests/pcbfTargetDiskTest.m) verify the
[combined support](../scripts/pcbfDiskSupport.m) for different target sizes,
position error, signed clearance and terminal entry. The
[collision body tests](../tests/pcbfCollisionBodyTest.m) check the
[swept rectangle](../scripts/pcbfFootprintSupport.m),
the shared energy budget, conditioning and the [hold support](../scripts/pcbfCollisionSupport.m)
against the scalar formula. The [hold tests](../tests/pcbfHoldTest.m) compare the
[closed form](../scripts/pcbfHoldClearance.m) with the minimizing time,
solve the [cone constraints](../scripts/pcbfHoldCone.m) and check
when the interpolation loss vanishes.
The [conditional prediction tests](../tests/conditionalPcbfTest.m)
check geometric weights and the first prediction.
The [path tests](../tests/innovationPathTest.m)
compare the [block algorithm](../scripts/innovationPathBudget.m) with the
original conic budgets and check [projection updates](../scripts/innovationPathProjection.m)
at each prefix, including terminal entry.
The [joint tests](../tests/innovationTubeTest.m) check the Gramian,
joint support, vehicle LMI, corrected nonlinear feedback and feasibility
of the next initial cone. The [certificate tests](../tests/pcbfCertificateTest.m)
check directional coefficients, next-observation bounds, the shift and
[conditional terminal entry](../scripts/verifyTerminalEntry.m).
The [ego tests](../tests/egoLmiObserverTest.m) check the ego LMI and
error flow. The [body velocity tests](../tests/egoBodyVelocityDiskTest.m)
check the [disk calculation](../scripts/egoBodyVelocityDisk.m) against
conditional disks and lift both ends of a diameter to the full ellipsoid.
The [directional tests](../tests/directionalCertificateTest.m) check
the support calculation and terminal inequalities independently.
The companion calculations are separate from the runtime controller.
Run from the repository root with MATLAB and Optimization Toolbox.
Put YALMIP and SeDuMi on the MATLAB path or under `solver/YALMIP`
and `solver/sedumi`.

```matlab
results = runtests({'tests/conditionalPcbfTest.m','tests/pcbfCertificateTest.m', ...
    'tests/innovationTubeTest.m','tests/innovationPathTest.m','tests/pcbfHoldTest.m', ...
    'tests/pcbfTargetHeadingTest.m','tests/pcbfTargetDiskTest.m', ...
    'tests/pcbfCollisionBodyTest.m','tests/jointSynthesisTest.m', ...
    'tests/egoLmiObserverTest.m','tests/egoBodyVelocityDiskTest.m', ...
    'tests/deadlinePcbfTest.m','tests/directionalCertificateTest.m'});
assertSuccess(results)
```

The [verification notes](../scripts/pcbfExperiments.md) document the
separate numerical checks and their assumptions.

## Build

Run from the paper directory with the required LaTeX packages installed.

```bash
(cd figures && latexmk -pdf -interaction=nonstopmode -halt-on-error ego_target_disk.tex)
latexmk -pdf -interaction=nonstopmode -halt-on-error manuscript.tex
latexmk -c manuscript.tex
```
