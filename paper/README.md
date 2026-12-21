# State Estimation and Predictive Control Barrier Functions for Vehicle Collision Avoidance

The [manuscript](manuscript.tex) derives a continuous clearance guarantee
for two rectangular vehicles under output feedback. Theorem 1 states
when each distance from the minimum \(g_{\min}>0\) to the desired
clearance \(d_*\) is guaranteed permanently, even after replanning.

## Reading guide

- Sections II and III give the motion assumptions and the common
  observer storage inequality. Proposition 2 derives the smallest
  velocity disk implied by the joint translation and heading bound.
- Section IV subtracts the common tangent and integrates the target
  arc. Lemma 2 propagates each constraint backward through feedback
  to the shared inertial errors. Lemmas 3 and 4 combine target and ego
  projections and extend the clearance certificate over each hold.
- Section V uses one quadratic program for new policies at admission
  and replacement. Each replacement preserves the shifted minimum and
  the deadline for every clearance level up to \(d_*\). Proposition 3
  expresses the least storage for the specified decrease as the
  integral of these deadlines.
- Section VI uses the retained policy to prove recursive feasibility,
  continuous separation, finite recovery and a cumulative shortfall bound.
- Appendix A compares joint and separate error bounds. Appendix B
  bounds ego course rotation and the target footprint for a neutral
  continuation. Appendices C through E cover observer initialization,
  the held dynamics and interpolation.

## Scope

The result requires an initially verified policy, timely execution,
coverage of every retained suffix and a continuation certified at
\(d_*\). Recursive feasibility applies to the policy set including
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
