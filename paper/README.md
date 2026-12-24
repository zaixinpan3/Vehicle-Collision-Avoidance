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
- Section IV fixes axes at the start of a plan and subtracts the ego
  displacement at constant initial velocity. The initial velocity cancels
  from the relative position forecast. It still affects the tire model,
  speed limits and target heading. IMU integration from zero supplies the
  subsequent displacement, velocity and angle increments.
- At the start of a fresh plan the measured and nominal states coincide.
  Set \(K_k=0\) there. For each constraint, propagate its row backward and sum
  the readout, disturbance and initial yaw-rate supports. The same rule
  covers the first hold, all subsequent holds and mixed state and input
  constraints. Proposition 2 establishes exactness over the Cartesian
  product of the specified error sets. Physical errors may be correlated.
  Appendix D collects the coefficients of the shared initial velocity
  error before taking its disk support.
- For a prescribed sequence of models and rows, design the other gains
  offline. Each LMI changes one gain and reduces or preserves the weighted
  sum of directional margins for the design sets. This guarantee concerns
  the aggregate cost. Individual margins may grow. Recompute each support
  with the actual error bounds before accepting a policy.
- All margins can be evaluated before solving the linear program. One
  direction, two endpoint projections, swept footprints and an acceleration
  bound certify separation throughout each hold.
- Section V assumes an admissible terminal policy that meets the stage
  requirement without slack and preserves its information set for every
  successor. The information state includes the previous input, so slew
  into the terminal law is part of admissibility.
- Section VI proves recursive feasibility and
  \(h_{k+1}\le (1-1/N)h_k\). The zero set is robustly invariant.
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

## Why the stored policy matters

With fixed hold data and polyhedral entry tests the controller solves
one LP for a new policy. It compares the result with the stored value
\(\max_{j<N}[c_{j|k}]_+/(1-j/N)\), favoring the stored policy on ties.
After a step, drop the executed law and row, append the terminal law
and append zero. The suffix keeps its original axes, elapsed time, IMU
integrals, nominal states, gains and projected bounds.
The convention \(K_k=0\) applies only when a plan is first created. The
first remaining law of a stored suffix still acts on the original IMU
integrals with its original gain. This preserves the stored policy even
if the new LP is infeasible.

Assume the new optimum \(v\) is continuous on its relatively closed
feasible domain and the stored value \(V_-\) is continuous. Then the
original PCBF is continuous in feedback operation exactly when
\(V_-\le v\) on the relative boundary where fresh plans can disappear.
Feasibility, decrease and clearance hold independently of this condition.
Continuity with respect to raw sensor inputs additionally requires
continuous preprocessing.

## Verification

The [algebraic tests](../tests/directionalCertificateTest.m) independently
expand the error sets forward and compare them with the backward support
recursion. They also check the projected speed inequality. The
[barrier tests](../tests/fixedHorizonPcbfTest.m) check the shift and the
boundary condition. The [ego tests](../tests/egoLmiObserverTest.m)
compare the closed form against an independent semidefinite program
and integrate the error dynamics with and without excitation. The
[tracking tests](../tests/lmiTrackingTest.m) check the gain updates,
supports and resulting constraints. Run these from the repository root
with MATLAB and Optimization Toolbox. Put YALMIP and SeDuMi on the
MATLAB path or under `solver/YALMIP` and `solver/sedumi`.

```matlab
results = runtests({'tests/directionalCertificateTest.m', ...
    'tests/fixedHorizonPcbfTest.m','tests/egoLmiObserverTest.m', ...
    'tests/lmiTrackingTest.m'});
assertSuccess(results)
```

The [experiment notes](../scripts/pcbfExperiments.md) document separate
MATLAB calculations and their assumptions.

## Build

Run from the paper directory with the required LaTeX packages installed.

```bash
(cd figures && latexmk -pdf -interaction=nonstopmode -halt-on-error ego_obstacle_dynamics_v04.tex)
latexmk -pdf -interaction=nonstopmode -halt-on-error manuscript.tex
latexmk -c manuscript.tex
```
