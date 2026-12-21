# State Estimation and Predictive Control Barrier Functions for Vehicle Collision Avoidance

The [manuscript](manuscript.tex) derives a continuous clearance guarantee
for two rectangular vehicles under output feedback. Admission uses one
minimum clearance \(g_{\min}>0\). For a policy selected at \(t_k\), Theorem 2
guarantees \(g(t)\ge G_i(\pi_k)\) for every \(t\ge t_k+ih\), even
if the filter replans at every decision.

## Reading guide

- Sections II and III derive two dynamic-size invariant ellipsoidal
  observers. A common Schur complement certifies one linear scalar
  equation per observer. The filtered acceleration drives heading
  feedback. The nonlinear target model retains the physical jerk law.
  Both estimation error bounds allow equality at initialization.
- Section IV subtracts the common tangent and projects the target
  ellipsoid directly onto displacement. Lemma 2 collects the effects
  of shared inertial errors in one backward pass per constraint.
  Lemma 3 bounds the second derivative of the prediction radius from
  below. Lemma 4 uses that curvature to reduce the interpolation
  allowance in a common separation direction.
- Section V uses one affine projection for both endpoints of each
  hold and for handoff. The quadratic program has \(2N+1\) clearance
  rows in addition to hard operating constraints. Admission uses
  \(g_{\min}\). The barrier \(G_i\) takes the minimum over all
  remaining rows. Replacements inherit every \(G_i\) of the shifted
  policy, including the terminal guarantee.
- Section VI proves recursive feasibility and preservation of all future
  clearance guarantees. For any fixed level \(d\) between \(g_{\min}\) and
  the policy's terminal bound, Proposition 2 relates the integral of the
  deadlines to the least storage for the specified decrease and bounds
  cumulative shortfall. The choice of \(d\) affects only this analysis.
- Appendix A gives directional bounds for inertial errors and rotating
  rectangles. Appendix B verifies a directional approach bound for a
  neutral continuation. Appendix C gives a common initialization and
  a local target ISS condition. Appendices D and E cover held dynamics
  and interpolation.

## Scope

The observation interval starts at \(a\le0\) and ends at handoff.
Both vehicles maneuver. Uniform straight travel is excluded. Straight
acceleration, braking and steady turning remain in scope. The target
has positive speed and constant tangential acceleration and curvature
across policy updates. Nonzero motion excitation on individual
intervals does not imply a uniform lower bound on filtered acceleration
energy. Section III states the extra window condition used for ego
input-to-state stability (ISS). Coverage does not require that condition.

The Gramian matrices and bandwidths are fixed offline. The ego metric
is fixed in transformed translation and heading coordinates. The heading
gain uses the measured acceleration filter. Both observers update their
levels by the same linear equation, with no online matrix optimization.
Only the velocity estimate passes from the ego to the target observer.
The target bound combines acceleration and jerk errors in one weighted
norm. Coverage also holds at zero estimated target speed. The local ISS
condition is used only in the analysis.

The filter uses the ego velocity radius in the ego response and in the
bounds on target heading and curvature in Appendices A and B. Subtracting
the common tangent removes the separate \(tR_v\) term. Projection
uses the same jerk limit as the observer. Separating the initial
ellipsoid, future jerk and footprint orientations can give conservative
bounds even with exact inputs. The cubic jerk allowance grows with
the horizon. Handoff requires an independent bound on future approach.

Theorem 2 requires an initially verified policy, timely execution,
coverage of every retained suffix and a certified continuation.
The policy's terminal
bound is guaranteed permanently by the end of its remaining horizon.
A flat sequence of bounds need not improve. Preserving a
large terminal bound may rule out a new policy that improves near-term
clearance. Recursive feasibility applies to the policy set including
the inherited policy. A new quadratic program can be infeasible.
The paper gives theoretical bounds. It makes no claim about numerical
solver performance, admission rates or vehicle trials.

## Build

Run from the paper directory with the required LaTeX packages installed.

```bash
(cd figures && latexmk -pdf -interaction=nonstopmode -halt-on-error ego_obstacle_dynamics_v04.tex)
latexmk -pdf -interaction=nonstopmode -halt-on-error manuscript.tex
latexmk -c manuscript.tex
```
