# State Estimation and Predictive Control Barrier Functions for Vehicle Collision Avoidance

The [manuscript](manuscript.tex) derives a continuous clearance guarantee
for two rectangular vehicles under output feedback. Admission requires a
certified policy with \(N\ge1\) holds and a continuation. For a policy
selected at \(t_k\), Theorem 2 preserves its suffix bound \(G_i(\pi_k)\)
for every \(t\ge t_k+ih\), with integer \(i\ge0\).

## Reading guide

- Sections II and III derive two dynamic-size invariant ellipsoidal
  observers. A common Schur complement certifies one linear scalar
  equation per observer. Filtered acceleration drives the ego heading
  feedback. A linear third-order chain uses radar, acceleration and yaw
  rate in parallel. Both bounds allow equality at initialization.
- Section IV subtracts the common tangent and projects the target
  ellipsoid directly onto displacement. Lemma 2 collects the effects
  of shared inertial errors in one backward pass per constraint.
  Lemma 3 bounds the second derivative of the prediction radius from
  below. Lemma 4 uses that curvature to reduce the interpolation
  allowance in a common separation direction.
- Section V uses a single quadratic program with \(2N+1\) clearance
  rows plus hard constraints. The required vector starts at
  \(g_{\min}\mathbf 1\) and shifts the selected profile with the last
  entry repeated. The filter compares a new policy with the inherited
  suffix when available. Any minimizer may be selected.
- Section VI proves containment on each hold, robust entry at the end
  of a policy and recursive feasibility under shifts. Proposition 2
  uses a scalar level \(d\) only to analyze deadlines and cumulative
  shortfall.
- Appendix A illustrates footprint and finite-horizon motion bounds.
  Appendix B gives one neutral continuation with zero remaining
  approach. Appendix C covers initialization. Appendices D and E
  give the held dynamics, domain checks and interpolation bounds.

## Scope

Sensor accuracy is conditional on range, relative speed and true ego
acceleration. A valid history is needed through the admission sample.
The filter checks acceleration from the vehicle model on each local
region. It verifies containment and uses start-of-hold position and
velocity margins to maintain sensing validity up to the next node.

Both observers use fixed Gramians and linear scalar level equations.
The ego heading error may persist without excitation. The target
observer is input-to-state stable with respect to sensor errors and
jerk. Zero nominal jerk minimizes the worst instantaneous forcing
for a fixed estimate and the symmetric disturbance set. It does not
guarantee zero error when true jerk is nonzero.

The clearance rows require certified footprint bounds \(H_i\) and a
uniform approach bound \(C_f\) on the continuation entry set. A finite
jerk limit alone cannot supply the latter. A missing certificate rules
out a new policy. A previously verified suffix remains available.
Executing the last hold starts the continuation and ends online
optimization. Its profile stays constant for the analysis.

Recursive feasibility concerns the policy set. The new quadratic
program may be infeasible. The guarantee preserves the profile from
each grid time onward and can stay flat. It does not extend to arbitrary
stronger bounds beginning inside a hold. Replacements can postpone
handoff indefinitely. No solver performance, admission rate or vehicle
trial is claimed.

## Build

Run from the paper directory with the required LaTeX packages installed.

```bash
(cd figures && latexmk -pdf -interaction=nonstopmode -halt-on-error ego_obstacle_dynamics_v04.tex)
latexmk -pdf -interaction=nonstopmode -halt-on-error manuscript.tex
latexmk -c manuscript.tex
```
