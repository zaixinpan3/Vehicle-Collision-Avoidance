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
- For each position and velocity row, project the sum of the residual
  sets directly. The forecast is a lower bound on the next observer's
  own lower bound in the same frame. It uses the same gyro allowance
  and can only improve on projecting the enclosing ellipsoid. Two
  endpoints in the same direction, swept footprints and a physical
  acceleration bound certify the entire hold.
- Section V assumes an admissible terminal policy that meets the stage
  requirement without slack and preserves its information set for every
  successor. The information state includes the previous input, so slew
  into the terminal law is part of admissibility.
- Section VI separates the controller optimum \(V_m^\star\) from the
  certificate \(h_{c,m}\). With \(q_N=1-1/N\), every successor satisfies
  \(V_{m+1}^\star\le h_{c,m+1}\le q_N V_m^\star\le q_N h_{c,m}\).
  Both zero sets are robustly invariant. A zero controller optimum
  gives a zero certificate within one step. If \(h_{c,0}<d_{\rm s}\),
  the gap is at least \(d_{\rm s}-h_{c,0}>0\). Decay from larger
  initial values alone cannot exclude contact.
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

Preserve the selected frame, yaw integral, observer state and last
applied input. The next observation satisfies the shifted initial
cone. Its position and velocity bounds can replace the previous
forecast in both sensing and clearance tests. Later rows retain their
original data. The shifted decisions serve only to prove feasibility.

Use the fresh optimum at initialization, the inherited optimum during
feedback and zero at handoff. These values are already available.
With discrete mode and frame age, continuity of the relevant optimum
on each part of the domain suffices for certificate continuity. The
controller optimum can jump when a fresh frame becomes infeasible.

## Verification

The [joint tests](../tests/innovationTubeTest.m) check the Gramian,
joint support, vehicle LMI, corrected nonlinear feedback and feasibility
of the next initial cone. The [certificate tests](../tests/pcbfCertificateTest.m)
check directional coefficients, next-observation bounds, the shift and
[conditional terminal entry](../scripts/verifyTerminalEntry.m).
The [ego tests](../tests/egoLmiObserverTest.m) check the ego LMI and
error flow. The
[barrier tests](../tests/fixedHorizonPcbfTest.m) and
[directional tests](../tests/directionalCertificateTest.m) also check
the slack weights, controller value at a feasibility boundary and
terminal inequalities independently.
Run from the repository root with MATLAB and Optimization Toolbox.
Put YALMIP and SeDuMi on the MATLAB path or under `solver/YALMIP`
and `solver/sedumi`.

```matlab
results = runtests({'tests/pcbfCertificateTest.m','tests/innovationTubeTest.m', ...
    'tests/egoLmiObserverTest.m', ...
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
