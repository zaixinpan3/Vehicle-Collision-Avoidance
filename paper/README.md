# State Estimation and Predictive Control Barrier Functions for Vehicle Collision Avoidance

The [manuscript](manuscript.tex) derives an output-feedback predictive
control barrier function (PCBF) for two moving vehicles. Each update
plans \(N\) continuous feedback segments of duration \(T\) seconds and
executes the first. The horizon always spans \(NT\) seconds.

## The three steps in the argument

1. **Innovation and joint storage.** The ego observer uses an exact
   complex linear time-varying model, a closed-form discount rate and
   the unit heading constraint to bound body velocity. The radar
   observer tracks relative position, relative velocity and target
   acceleration. The same innovation power that drives the tracking
   error bound reduces the radar error budget. Its cancellation in
   joint storage certifies both continuous motion and the next
   enclosure. Conditioning preserves each fixed directional lower bound.
2. **Rotating rectangles.** Interpolating the same target corner
   across an arc preserves its own acceleration and endpoint bounds.
   At most four second-order cones per arc share the segment slack
   \(\xi_j\ge0\), measured in metres. A change of supporting corner
   does not require a new control law.
3. **Weighted shift.** The formulation keeps the stage slacks of
   [Huang et al. (2025), Eq. (8)](https://doi.org/10.23919/ECC65951.2025.11187291)
   and weights them by \(\lambda^j\) with \(\lambda=2^{1/N}\).
   Reweighting a fixed problem preserves its feasible plans and zero
   set. It can increase the first slack. The optimal unweighted sum
   has no corresponding monotonicity guarantee from this argument.

With an admissible successor at the observed entrance and robust
terminal invariance, shifting any optimizer and appending a
zero-slack segment gives

\[
 H_N(Z_{k+1})\le 2^{-1/N}(H_N(Z_k)-\xi_{0|k}^\star),
 \qquad H_N(Z_{k+N})\le H_N(Z_k)/2 .
\]

The value contracts even when only future segments need relaxation.
On a compact invariant feasible domain with a continuous value and
successors, the information state approaches the zero set uniformly.
The distance to that set need not halve every horizon.

## Observer startup and feedback admission

Initialize both observers with error coverage at \(a\le0\). The broad
relative-velocity prior in Appendix B gives
\(\tau_o(a)(P_o)_{22}\ge U_s^2\), so it cannot satisfy the strict
sensing test at startup. Use the covered level at feedback admission
\(t_0=0\) to check \(\bar\tau_o\ge\max\{\tau_o(t_0),s_o/\alpha_o\}\).
Require valid readouts, sensing and operating bounds and a feasible
initial plan with the entrance inclusion. Earlier observation alone
does not guarantee admission.

## Assumptions and scope

- The radar metric \(W_o\) satisfies the strict dissipation inequality.
  The process weight \(W_oR_o^{-1}W_o\) gives an exact maximum over
  three independent complex disks. Physical errors can be correlated.
  The nonlinear dissipation remainder is retained.
- The target follows the kinematic bicycle yaw law with positive
  speed and absolutely continuous sideslip. Bound the sideslip
  rate by \(B_\beta\) in rad/s. Expand the sideslip interval to
  each endpoint for heading and over the entire arc for corner
  acceleration. The additional bound is
  \(|z|V_{i,+}B_\beta/l_{r,C}\) in \(\mathrm{m/s^2}\).
  Inferring course from a velocity disk requires it to exclude zero.
  The independent total jerk bound in \(\mathrm{m/s^3}\) includes
  rotation of centripetal acceleration. The constant-gain observer
  can have persistent tracking error during a uniform turn.
- The physical vehicle uses the modified Fiala law. For the error
  dynamics, a tangent extension retains coupled slip and capacity
  slopes and bounds the force discrepancy beyond the cut. The
  capacity secant stays finite at full braking if the nominal
  command stays uniformly inside its limits. Certify one gain and
  metric at every increment vertex with the same residual bounds.
  The fixed reference transition needs a separate projection bound
  for \((J-A)e\). With fixed data this adds a scalar loss and
  preserves the online cone structure. Feasibility and the relative
  conservatism of these bounds depend on the vehicle and domain.
- The primary terminal condition is \(c_N\in\mathcal C_f\). The terminal
  law must cover every compatible exit using a common successor.
  Appendix D gives a repeatable transition test for a fixed compact
  convex graph. It requires feasibility for the actual data and can
  exclude centers with other viable successors. There is no deadline
  for reaching a terminal enclosure.

## Strict separation at zero slack

Zero slack permits contact. When the weighted optimum is zero,
a second SOCP maximizes a common gap \(d\ge0\) in metres over
zero-cost plans. Bound each signed corner peak by \(-d\), including
the peaks of the full-enclosure terminal witness. No positive gap
is prescribed. The same witness can be appended and used again
under the fixed tests in Appendix D. This gives
\(d_{k+1}^\star\ge d_k^\star\) from any zero-value update.
A positive optimum certifies strict separation from that update
onward. Neither a zero gap nor convergence from positive slack
guarantees strict separation.

## Implementation boundary

The [MATLAB notes](../scripts/pcbfExperiments.md) describe an
unweighted objective and command admission for strictly certified
plans. The derivation above assumes continued execution of weighted
minimizers, including at positive value. The additional solve at zero
value is part of the manuscript design. This revision
does not establish that behavior in MATLAB or report a closed-loop
performance comparison.
