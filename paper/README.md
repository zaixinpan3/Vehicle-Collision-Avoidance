# State Estimation and Predictive Control Barrier Functions for Vehicle Collision Avoidance

The [manuscript](manuscript.tex) derives a continuous clearance guarantee
for two rectangular vehicles under output feedback. Admission requires a
certified policy with \(N\ge1\) holds and a continuation. The target \(d\) is at least
the hard minimum \(g_{\min}\). Admission limits the initial concession
to \(d-g_{\min}\) meters. Theorem 2 gives a continuous lower bound
that reaches \(d\) by \(Nh\) seconds even under repeated replanning.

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
  allowance in a common separation direction. A new trial can reuse
  the previous forecast via two measured inertial moments and a
  rotation bound. Mixed forecasts require the physical chord bound.
- Section V minimizes one initial concession over verified policies.
  The two endpoint inequalities of each hold use different weights.
  The terminal collision cone covers all future relative displacements.
  Its rows and all rows on or after the deadline must meet the full
  target. A zero reserve permits an immediate
  projection QP without the admission LP.
- Section VI proves containment, terminal entry and recursive feasibility.
  With \(m>0\) holds to the deadline, a shift scales the required
  concession by at most \((m-1)/m\). Only the number of remaining
  planned holds can reset to \(N\) on replacement.
- Appendix A illustrates footprint and finite-horizon motion bounds.
  Appendix B integrates dissipation to bound neutral travel, proves
  that every face reserve is nondecreasing under zero input and
  constructs the separating faces for turns. Appendix C covers
  initialization. Appendices D and E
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

The terminal proof uses a zero-input coast and a target that keeps
curvature and sideslip from its anchor, with arbitrary positive speed.
A finite jerk limit alone cannot supply this assumption. A straight
target gives a forward ray. For turns, a signed distance monotone in
curvature covers both turn signs and the zero-curvature limit. Its
affine inner regions are sufficient. A missing certificate rules
out a new policy. A previously verified suffix remains available.
Executing the last hold starts the continuation and ends online
optimization. Its score is zero.

Recursive feasibility concerns the policy family including the retained
suffix. A fresh QP may fail. The bound protects one schedule. Incidental
larger gaps carry no future guarantee. A selected policy provides an
upper bound on the optimal value. Continuity of that optimum across
changing feasible branches is unproved.

The MATLAB controller uses a scheduled observer, a target arc, a physical
corner interpolation bound and the terminal faces in Appendix B. The
manuscript derives the finite-horizon observer bounds with a jerk disk.
Verification of numerical enclosures, execution time and model validity
remains separate from the shift argument.

## Build

Run from the paper directory with the required LaTeX packages installed.

```bash
(cd figures && latexmk -pdf -interaction=nonstopmode -halt-on-error ego_obstacle_dynamics_v04.tex)
latexmk -pdf -interaction=nonstopmode -halt-on-error manuscript.tex
latexmk -c manuscript.tex
```
