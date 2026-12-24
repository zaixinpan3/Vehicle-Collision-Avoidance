# State Estimation and Predictive Control Barrier Functions for Vehicle Collision Avoidance

The [manuscript](manuscript.tex) studies a fixed-horizon predictive control
barrier function (PCBF) under partial observation. At each update, minimize
one nonnegative slack \(\xi\) with stage weights \(1-j/N\). The policy must
satisfy the hard constraints and place **every** terminal information state
in \(\mathcal Z_f\). The terminal test has no slack.

## Reading guide

- Sections II and III bound relative motion and ego velocity. The ego
  observer propagates its Riccati matrix forward to the current sample.
  A velocity disk restricts target heading under a tracked-point geometry
  and a rear-slip bound. Otherwise all headings are allowed.
- Section IV fixes axes at the start of a plan and subtracts the ego
  displacement at constant initial velocity. The initial velocity cancels
  from the relative position forecast. It still affects the tire model,
  speed limits and target heading. IMU integration from zero supplies the
  subsequent displacement, velocity and angle increments.
- A backward Riccati recursion sets the feedback gains for each new
  maneuver. The first command has zero tracking correction. For later
  holds, propagate each constraint row backward through the feedback
  dynamics and add the supports of the readout and model errors.
  Proposition 2 gives the exact support over the Cartesian product of
  the specified outer sets. Physical errors can be coupled across time.
  Appendix E collects all coefficients of the same initial velocity
  error before taking its disk support.
- Appendix D compares the full recursion with a projection of the last
  transition and with a tracking ellipsoid. For the same gains and error
  sets the full recursion gives the smallest of these three bounds.
  All margins can be evaluated before the linear program. One direction,
  two endpoint projections, swept footprints and an acceleration bound
  certify separation throughout a hold.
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
Starting new integrals or redesigning its gains at a later terminal node
could change the commands. A fresh plan starts its own integrals. This
distinction preserves the stored policy even if the new LP is infeasible.

Continuity is a separate question. In feedback operation the stored
value must be no larger than the new value at points where new policies
can disappear, provided both values are continuous on their domains
and the new feasible domain is relatively closed. Section VI also gives
an optional conservative modification when this boundary condition fails.
It can shrink the zero set. The continuity result concerns the information
coordinates in the paper. Continuity of sensor preprocessing requires
its own justification.

## Verification

The [algebraic tests](../tests/directionalCertificateTest.m) independently
expand the error sets forward and compare them with the backward support
recursion. They also check the projected speed inequality. Run them from
the repository root with MATLAB.

```matlab
results = runtests('tests/directionalCertificateTest.m');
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
