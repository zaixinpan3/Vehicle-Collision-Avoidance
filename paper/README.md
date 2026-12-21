# State Estimation and Predictive Control Barrier Functions for Vehicle Collision Avoidance

The [manuscript](manuscript.tex) derives a continuous clearance guarantee
for two rectangular vehicles under output feedback. Admission uses one
minimum clearance \(g_{\min}>0\). For a policy selected at \(t_k\), Theorem 2
guarantees \(g(t)\ge G_i(\pi_k)\) for every \(t\ge t_k+ih\), even
if the filter replans at every decision.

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
  rectangles, including a constant-curvature example. Appendix B verifies
  a neutral continuation under additional motion conditions. Appendix C
  gives initial levels. Appendices D and E cover held dynamics and
  interpolation.

## Scope

Observation starts at \(a\le0\) and ends at handoff. The Gramian
matrices and bandwidths are fixed offline. Both observers use a linear
scalar equation to update the error level. Coverage allows uniform
straight travel. The ego heading error can persist without excitation.
The quantitative window condition in Section III.B is used only for
stability of the ego observer.

The target observer needs no ego velocity estimate, target speed floor
or curvature model. It is input-to-state stable with respect to sensor
errors and target jerk. Zero nominal jerk minimizes the instantaneous
worst-case disturbance norm for a fixed estimate and the symmetric
uncertainty set. This does not rank the levels along different observer
trajectories. True jerk can drive the error even with exact sensors.
With exact sensors and zero true jerk the error decays exponentially.

Observation and prediction share the same target jerk bound. The
filter combines the two observer outputs for directional footprint
and approach bounds when the extra geometry is known. Without a target
heading bound the maximum corner radius suffices on each hold. The
cubic jerk allowance can be conservative at long horizons. Handoff
requires an independent bound on future approach.

Theorem 2 requires an initially verified policy, timely execution,
coverage of every retained suffix and a certified continuation.
The policy's terminal bound holds permanently by the end of its
remaining horizon.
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
