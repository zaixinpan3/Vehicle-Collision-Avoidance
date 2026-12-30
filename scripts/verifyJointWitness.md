# Steady-turn feasibility check

This separate test checks whether the observer, feedback and terminal
bounds can hold together on a narrow operating domain. It fixes the
policy and uses enclosing disks. It cannot establish a performance
advantage for state estimation, predictive replanning or rectangular
geometry.

Run from the project root with assertions enabled. The first two commands
check the arc geometry and conic formulation independently. The third
runs the complete steady-turn check on its own. The checks used
Python 3.13, NumPy 2.6.0, SciPy 1.18.1, CVXPY 1.10.0 and Clarabel 0.11.1.

```sh
python -W error scripts/verifyCornerSupport.py
python -W error scripts/verifySingleSocp.py
python -W error scripts/verifyJointWitness.py
```

The [joint check](verifyJointWitness.py) constructs one
feasible operating point for the continuous theory. The fixed center
and nominal zero rates leave the same nonzero feedback active at every
stage. The target maintains its speed and course rate of 0.005 rad/s
throughout warmup, the horizon and the terminal continuation. Its
constant sideslip satisfies the bicycle yaw equation. The true relative
position at trim is 6.5 m ahead. The ego trim has longitudinal speed
10 m/s, lateral speed 0.004941 m/s and steering angle 0.001688 rad.
The target speed is about 10.00007 m/s.

- Mass, geometry, inertia and axle stiffnesses use the nominal
  [MnCAV parameters](../src/config/mncavVehicleConfig.m). Friction is
  0.85. Both footprints are centered rectangles. The ego dimensions
  are 5.189 by 2.022 m and target dimensions are 4.8 by 1.9 m.
- Only the **synthetic** sensor and slew bounds come from
  [retainedPcbfConfig](../src/config/retainedPcbfConfig.m).
  The noise caps are 5 micrometres for GNSS, 0.001 m/s² for the
  accelerometer, 0.00001 rad/s for the gyro and 0.0001 m for radar.
  Position bounds apply continuously. The 10 m range and 1 m/s
  relative speed limits apply throughout the tube.
- The initial target course in ego axes and radar state are known
  at the start of a 20 s noiseless trim history. The radar level
  starts at its cap \(s_o/\alpha_o\). Propagate the actual jerk
  through the constant-rate error dynamics by a matrix exponential.
  At admission the course interval includes the full integrated gyro
  error of 0.0002 rad. The ego observer starts at zero with
  \(\alpha_E=1/h\), \(h=20\) s, \(\kappa=0\) and a diagonal shape
  covering the broad prior. All stated noise bounds apply after admission.

The ego weights are \(s_a=0.5773502692\) s⁴ and
\(s_r=929.5160354\) m² s² for the acceleration and gyro channels.
The initial level is \(1.340653745\times10^{-5}\) m² s. The script uses
\(\Sigma_E(t_a)=3.01\,\mathrm{diag}(\epsilon_p^2,\bar v_E^2,1)/\tau_E(t_a)\)
with \(\bar v_E=11\) m/s. It computes the weights at full precision
and prints them with the initial level and shape.

The operating half-widths in state order are
\((0.025,0.012,0.04,0.046,0.0015,0.006,0.0018,0.014)\) in SI units.
Take the constant nominal field at the center to be zero. The measured
state has a course error allowance of 0.55 rad. The script verifies this
allowance on every window using the reference
\(p_C-6.5\,e^{\mathrm i(\chi_C-\alpha_0)}\) in metres, where
\(\alpha_0\) is the target course in ego axes at trim.
Before any first exit, the operating box and radar coverage keep measured
position within 0.04 m of this reference, including on windows crossing
admission. Subtract the window mean and use the distance between the two
line projectors to obtain a lower bound of 0.31 s\(^{3/2}\) in the
motion-dependent test. The code prints the offset bound and both
distances before rounding.

The course half-width also certifies the constant readout
\(\alpha_m=\alpha_0\) within 0.0015 rad. The disk-based bound is
0.488046 rad. Both fit the same 0.55 rad allowance, so the existing
gain, generators and metric cover either readout on this box. These
are bounds on two readouts. The script does not compare trajectories.

The tire inputs stay inside the tangent cut at 0.1. Shared front and
rear force rows map into both relative acceleration and yaw acceleration.
At the center, the two hidden relative-velocity errors use correlated
columns plus independent interval remainders. The other columns cover
sensor errors, target acceleration, course and trim residuals. Holding
hidden data fixed in the increment, the Jacobian has 24 independent
scalar intervals. The SDP bounds all \(2^{24}\) sign choices by Young's
inequality without enumerating them. It scales state coordinates by box
half-widths and normalizes generator columns. The reported eigenvalue
refers to this scaled sufficient test. A separate Schur calculation
checks the returned metric and multipliers. The center remains fixed,
so the support tests hold over the full segment without time sampling.

| Check | Numerical result | Required |
|---|---:|---:|
| Scaled matrix and Schur margins | ≥ 0.024 | > 0 |
| Joint supply | 1.164 /s | < 1.2 /s |
| Largest tube radius relative to its half-width | 0.8501 or less | < 1 |
| Steering and force-ratio rate magnitudes | ≤ 0.01767 rad/s and 0.04877 /s | ≤ 0.04 rad/s and 0.5 /s |
| Ego velocity and course error caps | 3.189 m/s and 0.489 rad | Course ≤ 0.55 rad |
| Entrance level at zero bridge weight | ≤ 0.586 | ≤ 1 |
| Successor reserve | > 0.00087 | ≥ 0 for the repeated center |
| Uniform projection gap | > 1.11 m | ≥ 0.5 m |

For ten 0.05 s segments and one repeatable terminal transition,
the script uses a common forward normal and enclosing circles for
both vehicles. This stronger test gives one distinct cone per segment.
With every peak nonpositive and all other constraints fixed, the
largest common gap is \(d^\star=-\max_{j,i,z}m_{jiz}\), including
the terminal transition. The script checks the restricted SOCP
against this value. It obtains 1.113668 m and an objective of −0.556834 m.
The explicit feasible plan at \(d=0.5\) m gives \(F_N\le-0.25\) m
for any formulation admitting that plan and its bounds. Equality
with the unrestricted optimum is unnecessary. This is floating-point
evidence for a narrow motion class. It assumes a tight prior and
continuous synthetic signals. Sensor calibration, sampled operation,
a full maneuvering target class and closed-loop performance remain open.
