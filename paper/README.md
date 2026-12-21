# State Estimation and Predictive Control Barrier Functions for Vehicle Collision Avoidance

The [manuscript](manuscript.tex) derives a continuous clearance guarantee
for two rectangular vehicles under output feedback. Admission uses one
minimum clearance \(g_{\min}>0\). For a policy selected at \(t_k\), Theorem 2
guarantees \(g(t)\ge G_i(\pi_k)\) for every \(t\ge t_k+ih\), even
if the filter replans at every decision.

## Reading guide

- Sections II and III derive dynamic-size invariant ellipsoidal observers.
  Each uses a fixed metric in its error coordinates and one scalar level
  driven by the measured innovation. Lemma 1 proves the common identity
  and comparison bound. Proposition 1 gives the ego velocity disk.
  Proposition 2 characterizes exponential stability of the homogeneous
  ego error via excitation of the filtered acceleration. A window
  bound also gives input-to-state stability under bounded forcing. Theorem 1
  separates target coverage from conditional exponential convergence.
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
  continuation. Appendix C derives the bounded jerk extension, proves
  Theorem 1, compares the ellipsoids obtained with \(|\Psi(c)|\) and
  \(\Gamma\), and initializes both observers.
  Appendices D and E cover held dynamics and interpolation.

## Scope

From observer initialization at \(a\le 0\) through handoff, the target
has positive speed and the same tangential acceleration and path
curvature across all policy updates. Section II shows why the jerk
law implies these constants at positive speed. The scalar certificate starts
strictly above the initial error energy for each observer. The ego
metric is fixed in the transformed translation and heading coordinates.
The heading gain varies with the filtered input. A lack of excitation
can prevent heading convergence while the bound remains valid.
Appendix C quantifies the initial cost of the direct velocity bound
and gives an offline heading weight for a prescribed initial range.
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
The theory assumes certified bounds on the joint projections. It makes
no claim about the numerical solver, admission rates or vehicle trials.

## Build

Run from the paper directory with the required LaTeX packages installed.

```bash
(cd figures && latexmk -pdf -interaction=nonstopmode -halt-on-error ego_obstacle_dynamics_v04.tex)
latexmk -pdf -interaction=nonstopmode -halt-on-error manuscript.tex
latexmk -c manuscript.tex
```
