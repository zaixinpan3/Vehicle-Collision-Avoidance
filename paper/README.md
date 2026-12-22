# State Estimation and Predictive Control Barrier Functions for Vehicle Collision Avoidance

The [manuscript](manuscript.tex) derives an output-feedback safety
filter for two rectangular vehicles. The handoff time \(T=Nh\) is
fixed at admission. The filter enforces a continuous clearance bound
that rises from at least \(g_{\min}>0\) to \(d\ge g_{\min}\) by \(T\).
A displacement collision cone certifies the subsequent coast.

## Reading guide

- Sections II and III give the physical domains and the two invariant
  ellipsoidal observers. Each fixed metric has one scalar error level.
  The ego observer uses position and inertial data. The target observer
  uses radar and inertial data in parallel.
- Section IV constructs a feedback gain by minimizing incremental
  Lyapunov energy. The nominal tracking error and the injected readout
  error are orthogonal in this metric. Lemma 2 constructs a fixed
  robust positively invariant (RPI) tracking set. Section IV-C
  combines measured and predicted face bounds to allow
  a new nominal initial state while admitting the predicted point.
- The two observer ellipsoids project into a common inertial target
  forecast. The joint ego row combines the effects of the same heading
  error before taking support. Each forecast yields an affine clearance
  bound over a whole hold. Lemmas 3 and 4 use the
  curvature of the prediction radius and combine these bounds by an
  upper envelope. Its endpoints and breakpoints suffice for the QP.
- Section V uses the shifted feasible solution in the spirit of
  Didier and Zeilinger (Automatica, 2026, Algorithm 2). One admission
  LP initializes the concession. At each sample the filter solves one
  QP over the remaining holds. The preceding solution supplies a
  nominal successor and a bound on the next concession. The QP
  optimizes the input actually applied, including its feedback term.
- Section VI proves recursive feasibility of this QP. The shift
  preserves all constraints, including the new initial tube, the
  slew limit from the applied command and the updated forecasts.
  There are \(N-k\) free holds at sample \(k\). At \(N\), neutral
  continuation starts without another optimization.
- Appendices A to E give footprint and motion bounds, the invariant
  terminal cone and its faces, observer initialization, local held
  dynamics, sensing checks and interpolation inequalities.

## Scope

Fix the held model regions, actuator limits, normals and terminal
faces at admission. The tube requires a common contraction, uniform
disturbance bounds and a bounded feedback readout. The GNSS example
uses a preceding fix, a positive speed floor above the velocity
error, a sideslip bound and a valid lifted heading interval.
The filter verifies local containment and sensing validity over
each controlled hold. The observer coverage proof itself needs no
excitation test.

The RPI bound is independent of prediction length on the certified
domain. Target forecast error still grows with lead time. A large
tube or a restrictive entry region can preclude admission.
The terminal model assumes a target moving along a line or circle
with fixed sideslip from its anchor and arbitrary positive speed.
A finite jerk bound alone does not justify this continuation.

The MATLAB implementation uses a scheduled observer, arc forecasts
and finite-horizon feedback propagation. The fixed tube, forecast
envelope and single remaining-horizon QP in the manuscript are a
theoretical design. The manuscript makes no claim about solver
time, admission rate or experimental performance for that design.

## Build

Run from the paper directory with the required LaTeX packages installed.

```bash
(cd figures && latexmk -pdf -interaction=nonstopmode -halt-on-error ego_obstacle_dynamics_v04.tex)
latexmk -pdf -interaction=nonstopmode -halt-on-error manuscript.tex
latexmk -c manuscript.tex
```
