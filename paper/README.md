# State Estimation and Predictive Control Barrier Functions for Vehicle Collision Avoidance

The [manuscript](manuscript.tex) derives a continuous clearance guarantee
for two rectangular vehicles under output feedback. Admission uses one
minimum clearance \(g_{\min}>0\). For a policy selected at \(t_k\), Theorem 2
guarantees \(g(t)\ge G_i(\pi_k)\) for every \(t\ge t_k+ih\), even
if the filter replans at every decision.

## Reading guide

- Sections II and III give the motion assumptions and the common
  observer storage identity. Proposition 2 gives the smallest velocity
  disk implied by the joint translation and heading bound. The target
  observer uses the ratio of acceleration to velocity to reproduce
  target jerk. Theorem 1 separates ellipsoid coverage from the gain
  condition for exponential convergence with exact inputs.
- Section IV subtracts the common tangent and integrates the target
  arc. Lemma 2 propagates each constraint backward through feedback
  to the shared inertial errors. Lemmas 3 and 4 combine target and ego
  projections and extend the clearance certificate over each hold.
- Section V uses the minimum of the remaining clearance bounds
  \(G_i(\pi)=\inf_{j\ge i}g_j^\pi\). At admission the same floor applies
  to every hold and the continuation. At replacement the same quadratic
  program uses the shifted \(G_i\) for every clearance row, including the
  terminal row.
- Section VI proves recursive feasibility and preservation of all future
  clearance guarantees. For any fixed level \(d\) between \(g_{\min}\) and
  the policy's terminal bound, Proposition 3 relates the integral of the
  deadlines to the least storage for the specified decrease and bounds
  cumulative shortfall. The choice of \(d\) affects only this analysis.
- Appendix A compares joint and separate error bounds. Appendix B
  bounds ego course rotation and the target footprint for a neutral
  continuation. Appendix C derives the bounded jerk extension and
  increment bound, proves Theorem 1 and initializes both observers.
  Appendices D and E cover held dynamics and interpolation.

## Scope

During observation the target acceleration and jerk must satisfy
the kinematic identities in Section II. The scalar certificate starts
strictly above the initial error energy and covers zero estimated
target speed. The convergence condition uses a nonzero estimated
target velocity and a positive decay rate. Theorem 2 requires
an initially verified policy, timely execution, coverage of every
retained suffix and a certified continuation. The policy's terminal
bound is guaranteed permanently by the end of its remaining horizon.
A flat sequence of bounds need not improve. Preserving a
large terminal bound may rule out a new policy that improves near-term
clearance. Recursive feasibility applies to the policy set including
the inherited policy. A new quadratic program can be infeasible.
The theory assumes certified bounds on the joint projections. It makes
no claim about the numerical solver, admission rates or vehicle trials.

## Build

Run from the paper directory with the required LaTeX packages installed.

```bash
(cd figures && latexmk -pdf -interaction=nonstopmode -halt-on-error ego_obstacle_dynamics_v04.tex)
latexmk -pdf -interaction=nonstopmode -halt-on-error manuscript.tex
latexmk -c manuscript.tex
```
