# State Estimation and Predictive Control Barrier Functions for Vehicle Collision Avoidance

The [manuscript](manuscript.tex) studies a fixed-horizon predictive control
barrier function (PCBF) under partial observation. At each update, minimize
one nonnegative slack \(\xi\) with stage weights \(1-j/N\). The policy must
satisfy the hard constraints and place **every** terminal information state
in \(\mathcal Z_f\). The terminal test has no slack.

## Reading guide

- Sections II and III bound relative motion and ego velocity. The ego
  observer discounts past GNSS fixes at a rate given by a two-channel
  LMI. Its closed form minimizes the instantaneous growth of every
  squared projection radius within this family. Coverage at a sample
  requires an admissible prior and bounded errors. Appendix C gives an
  excitation condition for a uniform bound in state coordinates.
  A velocity disk restricts target heading under a tracked-point geometry
  and a rear-slip bound. Otherwise all headings are allowed.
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
  Theorem 3 charges the current correction against exactly the energy
  deducted by the relative observer. Time-varying metrics allow a finite
  sequence of feasible LMIs even when an input matrix loses rank. The
  resulting ellipsoids can grow and the hard tests can still fail.
- The joint storage bounds relative position and velocity in each required
  direction. A separate rotation allowance accounts for integrated gyro
  error. Two endpoint projections in the same direction, swept footprints
  and a physical acceleration bound certify the whole hold.
- Section V assumes an admissible terminal policy that meets the stage
  requirement without slack and preserves its information set for every
  successor. The information state includes the previous input, so slew
  into the terminal law is part of admissibility.
- Section VI proves recursive feasibility and
  \(h_{m+1}\le (1-1/N)h_m\). The zero set is robustly invariant.
  If \(h_0<d_{\rm s}\) the gap is at least \(d_{\rm s}-h_0>0\).
  Decay from larger initial values alone cannot exclude contact.
- Section VII constructs a terminal set for zero input. For an ego yaw
  interval \(\Theta\) and unit normal \(n_f\), set
  \(\chi=\max_{\theta\in\Theta}[\langle n_f,e^{\mathrm i\theta}\rangle]_+\). If the target maintains
  projected speed at least \(\chi V_+\), the remaining approach is bounded
  by \(\sqrt{1-\chi^2}\,v_\perp/\lambda\). It vanishes when \(\chi=1\).
  Alternatively, projected target speed at least \(E(T)\) on every
  continuation guarantees nondecreasing projected separation. Both tests
  retain the operating, footprint, yaw and input switching conditions.
  Appendix B proves the energy and transverse velocity bounds.

## Reoptimization and shift

The decision node is \(m\). A frame initialized at \(k\) fixes the axes,
initial observer data, velocity disk, model regions, heading forecasts,
directions, tube matrices and terminal tests through \(J=k+N\).
The initial center at \(m\) is free. The square root of the joint level
makes both its initial inclusion and its propagation second-order cones.
All margins are affine in that root for the selected frame.

Solve in the inherited frame and, when available, in a fresh frame
with \(k=m\). Compare the feasible optima. Each program has one slack
and \(N\) stages. The inherited frame uses the invariant terminal policy
from \(J\) through \(m+N\). Adopting a fresh frame can defer handoff.
At most two SOCPs are needed for affine entry tests, with the feedback
LMIs already certified. The independent runtime controller is unchanged.

The shifted centers satisfy the next initial cone for every covered
observation. Preserve the selected frame, yaw integral, observer state
and last applied input. The shifted sequence proves feasibility and
can be discarded after applying the first law. Resetting the frame
unconditionally has no such guarantee.

Conditional on continuous optima in the two frames and a relatively
closed fresh domain, continuity across its boundary requires and
suffices that the inherited optimum be no greater than the fresh one
there. Decrease and clearance are independent of this regularity test.

## Verification

The [joint tests](../tests/innovationTubeTest.m) check the Gramian,
joint support, vehicle LMI, corrected nonlinear feedback and feasibility
of the next initial cone. The [ego tests](../tests/egoLmiObserverTest.m)
check its separate LMI and error flow. The
[barrier tests](../tests/fixedHorizonPcbfTest.m) and
[directional tests](../tests/directionalCertificateTest.m) also check
the slack weights, boundary and terminal inequalities independently.
Run from the repository root with MATLAB and Optimization Toolbox.
Put YALMIP and SeDuMi on the MATLAB path or under `solver/YALMIP`
and `solver/sedumi`.

```matlab
results = runtests({'tests/innovationTubeTest.m','tests/egoLmiObserverTest.m', ...
    'tests/fixedHorizonPcbfTest.m','tests/directionalCertificateTest.m'});
assertSuccess(results)
```

The [verification notes](../scripts/pcbfExperiments.md) document the
separate numerical checks and their assumptions.

## Build

Run from the paper directory with the required LaTeX packages installed.

```bash
(cd figures && latexmk -pdf -interaction=nonstopmode -halt-on-error ego_obstacle_dynamics_v04.tex)
latexmk -pdf -interaction=nonstopmode -halt-on-error manuscript.tex
latexmk -c manuscript.tex
```
