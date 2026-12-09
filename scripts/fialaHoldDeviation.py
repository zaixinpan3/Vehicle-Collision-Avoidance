"""Rational comparison bound for paired steered trajectories on the pure Fiala branch.

The two vehicles share the repository default chassis, road load and physical tire
parameters. A supplied box bounds the common initial velocities. Entry, wheel-slip
domain and continuous residence are checked before a bound is returned. Commands
are physical (steering radians, longitudinal force ratio) held for the whole segment.
"""
from dataclasses import dataclass
from fractions import Fraction as Q
from math import isqrt

MASS, INERTIA = Q(1650), Q(1700)
FRONT, REAR = Q("1.4"), Q("1.65")
GRAVITY = Q("9.81")
ROLLING = GRAVITY/100
DRAG = Q("1.225")*Q(".30")*Q("2.2")/(2*MASS)
YAW_SCALE = Q("0.4")  # rad/s for a unit normalized body-velocity error.
NANO = 10**9


@dataclass(frozen=True)
class VelocityBox:
    forward_min: Q
    forward_max: Q
    lateral_abs: Q
    yaw_rate_abs: Q


@dataclass(frozen=True)
class Difference:
    velocity: Q = Q(0)  # max(|dvx|, |dvy|, |dr|/YAW_SCALE) in normalized units
    heading: Q = Q(0)
    position: Q = Q(0)

    def vertex(self):
        # Default centered 4.8 by 1.9 m rectangle. Circumradius < 2.582 m.
        return self.position + Q("2.582") * min(2, self.heading)


def _capacity_change(b, c):
    if b == c:
        return Q(0)

    def interval(beta):
        q = 1-beta**2
        lower = isqrt((q.numerator * NANO**2)//q.denominator)
        if lower**2*q.denominator == q.numerator*NANO**2:
            return Q(lower, NANO), Q(lower, NANO)
        return Q(lower, NANO), Q(lower+1, NANO)

    lo, hi = interval(b)
    other_lo, other_hi = interval(c)
    return max(hi-other_lo, other_hi-lo)


def _up(value):
    """Round a nonnegative rational upward after each segment."""
    return Q(-(-value.numerator*NANO//value.denominator), NANO)


def bound_hold(entry, region, previous, trial, duration, mu_max, stiffness_max, error=Difference()):
    """Enclose a segment for a common physical root and common tire parameters.

    For a subsequent segment, supply upper bounds on all paired entrance errors.
    The entry box must contain both entrance sets, in the same inertial frame.
    """
    v, V, y, r = region.forward_min, region.forward_max, region.lateral_abs, region.yaw_rate_abs
    steer, beta = previous
    new_steer, new_beta = trial
    values = (*vars(entry).values(), *vars(region).values(), *previous, *trial,
              duration, mu_max, stiffness_max, *vars(error).values())
    if not all(isinstance(x, Q) for x in values):
        raise TypeError("Use exact rational bounds")
    angle = max(abs(steer), abs(new_steer))
    if (min(vars(error).values()) < 0 or v <= 4 or V <= v or min(y, r) <= 0 or
            entry.forward_min > entry.forward_max or min(entry.lateral_abs, entry.yaw_rate_abs) < 0 or
            duration <= 0 or min(mu_max, stiffness_max) <= 0 or angle >= 1 or
            max(abs(beta), abs(new_beta)) > 1):
        raise ValueError("Invalid Fiala segment domain")
    front = MASS*GRAVITY*mu_max*REAR/(FRONT+REAR)
    rear = MASS*GRAVITY*mu_max*FRONT/(FRONT+REAR)
    sx = (front*(1+angle)+rear)/MASS + ROLLING + DRAG*V**2 + y*r
    sy = (front*(1+angle)+rear)/MASS + V*r
    sr = (FRONT*front*(1+angle)+REAR*rear)/INERTIA
    if (entry.forward_min-duration*sx <= v or entry.forward_max+duration*sx >= V or
            entry.lateral_abs+duration*sy >= y or entry.yaw_rate_abs+duration*sr >= r):
        raise ValueError("Cannot establish residence in the smooth velocity box")
    side = y+FRONT*r
    along = v*(1-angle**2/2)-side*angle
    if along <= 0:
        raise ValueError("Front-wheel longitudinal velocity not bounded away from zero")
    tangent = (side+V*angle)/along
    delta_angle = abs(steer-new_steer)
    delta_beta = abs(beta-new_beta)
    delta_capacity = _capacity_change(beta, new_beta)
    # |d tan(atan(w/v)-steer)|. For the rear wheel the tangent is exactly w/v.
    front_gain = stiffness_max*(1+tangent**2)*((1+FRONT*YAW_SCALE)/v+side/v**2)
    front_input = stiffness_max*(1+tangent**2)*delta_angle + front*delta_capacity
    rear_gain = stiffness_max*((1+REAR*YAW_SCALE)/v+(y+REAR*r)/v**2)
    rear_input = rear*delta_capacity
    rotation = 2*front*delta_angle
    x_input = front*delta_beta + angle*front_input + rotation
    y_input = angle*front*delta_beta + front_input + rotation
    gain = max((angle*front_gain)/MASS + 2*DRAG*V+2*ROLLING+r+y*YAW_SCALE,
               (front_gain+rear_gain)/MASS+r+V*YAW_SCALE,
               (FRONT*front_gain+REAR*rear_gain)/(INERTIA*YAW_SCALE))
    forcing = max((x_input+rear*delta_beta)/MASS, (y_input+rear_input)/MASS,
                  (FRONT*y_input+REAR*rear_input)/(INERTIA*YAW_SCALE))
    # Substeps satisfy gain*dt <= 1/2. Integrating D+e <= gain*e+forcing
    # bounds the supremum by the positive exponential comparison solution.
    product = 2*gain*duration
    parts = max(1, -(-product.numerator//product.denominator))
    if parts > 32:
        raise ValueError("Local comparison exceeds its fixed subdivision budget")
    dt = duration/parts
    z = gain*dt
    # Upper bound on phi_1(z) by a Taylor polynomial and geometric tail.
    phi = 1+z/2+z**2/6+z**3/24+z**4/(120*(1-z/6))
    body, heading, position = error.velocity, error.heading, error.position
    for _ in range(parts):
        body = _up(body + dt*phi*(gain*body+forcing))
        heading = _up(heading+dt*YAW_SCALE*body)
        position = _up(position+dt*(Q("1.415")*body+(V+y)*min(2,heading)))
    return Difference(body, heading, position)
