# State Estimation and Predictive Control Barrier Functions for Vehicle Collision Avoidance

The [manuscript](manuscript.tex) derives a continuous clearance guarantee
for two rectangular vehicles under output feedback. Admission uses one
minimum clearance \(g_{\min}>0\). For a policy selected at \(t_k\), Theorem 2
guarantees \(g(t)\ge G_i(\pi_k)\) for every \(t\ge t_k+ih\), even
if the filter replans at every decision.

## Reading guide

- Sections II and III certify the full ego and relative-motion states.
  Proposition 1 embeds the filtered heading information in a fixed
  quadratic metric with a dynamic level. Proposition 2 gives the
  ego velocity estimate and radius by weighted Cauchy–Schwarz using
  the same offline weight. Theorem 1 separates target coverage
  from conditional convergence.
- Section IV projects these bounds and propagates shared inertial
  errors through the feedback law in Lemma 2. Lemmas 3 and 4 certify
  clearance over each hold.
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
- Appendix A gives explicit bounds for each signed control row and
  for inertial and model errors. A cubic equation characterizes the
  smallest radius for comparison. The complex S-procedure provides
  an independent theoretical characterization. Appendix B
  bounds ego course rotation and the target footprint for a neutral
  continuation. Appendix C derives the bounded jerk extension, proves
  Theorem 1, compares the ellipsoids obtained with \(|\Psi(c)|\) and
  \(\Gamma\), and initializes both observers.
  Appendices D and E cover held dynamics and interpolation.

## Scope

From observer initialization at \(a\le 0\) through handoff, the target
has positive speed and the same tangential acceleration and path
curvature across all policy updates. Section II shows why the jerk
law implies these constants at positive speed. Initial equality is
allowed for the ego certificate. The target certificate requires
strict initial coverage. The heading weight \(\sigma>0\) cancels from
the physical set under the unit heading constraint. It still affects the
explicit velocity estimate and radius. The auxiliary heading center
need not have unit modulus or converge to the physical heading.

## Computation

The bandwidths, heading weight, Gramian metrics and observer gains are
fixed offline. Both observers use differential equations and explicit
algebraic outputs. Neither requires an online matrix optimization,
root search or heading normalization. The fixed-weight radius may
exceed the smallest radius compatible with the joint certificate.

For the explicit safety filter, the held model enclosures, their
validity domains and a bound on remaining approach are certified
offline. At each decision the filter forms the margins algebraically
and solves at most one command QP. A retained command is compared
directly with the new one. The exact joint infimum is a benchmark.
Conservative bounds can exclude otherwise certifiable policies.

Target coverage includes zero estimated target speed. Its exponential
convergence condition uses a nonzero estimated velocity and a positive
decay rate with exact inputs. Theorem 2 requires
an initially verified policy, timely execution, coverage of every
retained suffix and a certified continuation. The policy's terminal
bound is guaranteed permanently by the end of its remaining horizon.
A flat sequence of bounds need not improve. Preserving a
large terminal bound may rule out a new policy that improves near-term
clearance. Recursive feasibility applies to the policy set including
the inherited policy. A new quadratic program can be infeasible.
These results concern the continuous-time theory. They give no
runtime, admission rate or vehicle trial results.

## Build

Run from the paper directory with the required LaTeX packages installed.

```bash
(cd figures && latexmk -pdf -interaction=nonstopmode -halt-on-error ego_obstacle_dynamics_v04.tex)
latexmk -pdf -interaction=nonstopmode -halt-on-error manuscript.tex
latexmk -c manuscript.tex
```
