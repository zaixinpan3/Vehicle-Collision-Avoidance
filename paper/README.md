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
- Section II-D defines signed clearance between two centered rectangles.
  Appendix A relates the exact distance over all compatible histories
  to the sufficient condition of one normal per physical hold.
- Sections II and III bound relative motion and ego velocity. The ego
  observer discounts past GNSS fixes at a rate given by a two-channel
  LMI. Its closed form minimizes the instantaneous growth of every
  squared projection radius within this family. Coverage at a sample
  requires an admissible prior and bounded errors. Appendix C gives an
  excitation condition for a uniform bound in state coordinates.
  Equation (27) gives the smallest body velocity disk implied by the ego
  ellipsoid and unit heading alone. Each pair of reflected heading slices
  supplies a diameter lower bound. Maximizing it gives the disk center
  and radius. Equation (28) bounds the target velocity over
  the prediction horizon. Its projected speed during the entire coast
  requires a separate guarantee.
- Equation (29) recovers body heading from the target course and sideslip.
  When \(R_k(0)<|\widehat V_k(0)|\), the [heading calculation](../scripts/pcbfTargetHeading.m)
  projects the joint velocity and acceleration errors along
  \(L_\lambda=(0,-\lambda,1)\) with \(\lambda=\hat a_{C,k}/\widehat V_k(0)\).
  The real relative shape gives the same radius for the conjugate row.
  Intersecting the ratio and cross product bounds can only narrow the
  curvature interval. Both need just the two extreme speeds. The course
  bound is exact for its disk. The resulting heading interval can be
  conservative because course and sideslip share the same velocity.
  Equation (30) applies at admission and every prediction node in the
  original ego axes. An ego phasor bound also gives inertial heading.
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
  tracking error and observer level. Equations (52)–(54) allocate the
  innovation budget across the remaining holds and the endpoint error.
  The projections for any fixed suffix improve or stay the same.
- Section IV-F bounds each target point acceleration in Lemma 3 and
  evaluates the support of a rectangle over a heading arc in Lemma 4.
  Theorem 3 interpolates a fixed body point before taking the minimum
  over points. The closest corner may change during a hold. Equation
  (59) combines this bound with the disk bound using Sion's theorem.
- Section V assumes a terminal policy that preserves its safe set under
  every admissible successor and guarantees the prescribed clearance.
  The information state includes the previous input, so the switch must
  respect slew limits. Fix \(0<\vartheta<1\) at admission and allow
  shortfall \(\vartheta^{i-m}\xi\) on hold \(i\) in (66).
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

For a hold with unit normal \(n_i\), subtract the target supports
\(T_i(-n_i)\) and \(T_{i+1}(-n_i)\) from the respective center
projections. Equation (53) already includes position uncertainty.
Use the ego yaw interval over the entire hold for the ego support.
The target point acceleration bound uses the maximum over the
certified sideslip interval in (56).

Let \(d_0,d_1\) be the savings relative to the target disk and
\(\delta C\) the increase in the quadratic coefficient. If
\(\delta C\le(\sqrt{d_0}+\sqrt{d_1})^2\), the rectangle bound dominates
throughout the hold. If both savings vanish, the disk suffices.
Otherwise one continuous mixing variable gives the exact minimum
of the pointwise maximum of the two bounds. The \(h^2\) estimate
limits the cost of increasing the acceleration bound with endpoints
fixed. Changing the endpoint supports also changes their difference.

Appendix A also covers known bounds on rear lateral speed and sideslip
rate. Expand the sine interval before applying the inverse sine, then
expand the angular interval with elapsed time. Equation (85) accounts
for both the acceleration of the smooth part of point motion and the
remaining velocity error. The latter contributes a term linear in
the hold length. This extension needs independent acceleration and
jerk bounds for translation. If neither yaw model is justified, use
the disk with valid translation bounds. After handoff use the disk
and the separate directional velocity condition in Section VII.

Choose the admission axes, initial observer data, ego velocity disk,
model regions, yaw intervals, target supports, acceleration bounds,
directions, tube matrices and terminal tests once for the maneuver. Each physical hold
keeps its data until execution. At \(m\), update the corrected feedback
signal, observer level and previous input.
The initial center at \(m\) is free. The square root of the joint level
makes both its initial inclusion and its propagation second-order cones.
For each endpoint, propagate its row backwards through the fixed feedback
matrices. Appendix D merges adjacent blocks to evaluate the innovation
allowance in \(O(j-m)\) work for node \(j\). With a bounded number of rows
per node the preprocessing costs \(O((J-m)^2)\). The endpoint projections
are affine in the nominal decisions. The terminal row (74) uses the
fixed transverse allowance \(\sqrt{1-\chi^2}\,\bar v_\perp/\lambda_\perp\).

The [hold coefficients](../scripts/pcbfTargetHold.m) are prepared once
for each absolute interval. In (68), the two endpoint margins \(x,y\)
and the combined coefficient \(C\) are affine. The requirement
\(x,y\ge0,\ \sqrt{x}+\sqrt{y}\ge\sqrt C\) needs one clearance cone.
If \(C\) is identically zero, the two endpoint inequalities suffice.

The [solver](../scripts/solvePcbfSuffix.m) reoptimizes the remaining
commands and initial center at every sample. The joint dissipation
inequality gives the next initial cone. Prepending the observed
transition to any admissible suffix gives a path allowed by the previous
budgets. Thus the old suffix passes the hard tests and each of its
clearance bounds holds or improves. The previous mixing coefficient
remains admissible. Every surviving shortfall in (67) is multiplied by
\(\vartheta\). At \(J\) the maximum is zero and the terminal
policy takes over. The solver never needs the previous plan. The proof
requires the same handoff time throughout the maneuver.

For a fixed decision time and design data, the innovation budget is
convex and nondecreasing in the square root of the observer level.
The optimal slack is jointly convex in this parameter, the corrected
feedback signal and the last input under the stated terminal tests.
Local Lipschitz continuity holds on the relative interior of its finite
domain. The result gives no regularity guarantee at arbitrary boundaries.

## Verification

The existing MATLAB suites below cover the observer, disk baseline,
cone for a single quadratic and control recursion. The geometric
extension is described in the [companion notes](../scripts/pcbfExperiments.md).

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
the shared energy budget, conditioning and the [disk hold support](../scripts/pcbfCollisionSupport.m)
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
