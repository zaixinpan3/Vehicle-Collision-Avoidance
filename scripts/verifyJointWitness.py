"""Check a continuous-time, conditional PCBF witness in SI units.

Run with NumPy, SciPy, CVXPY and Clarabel. The SDP uses one scaled metric
for the whole Jacobian box. All numerical tests use floating point.
"""
from itertools import product

import cvxpy as cp
import numpy as np
from scipy.linalg import expm
from scipy.optimize import root

# MnCAV configuration, static axle loads, modified Fiala and road load.
M, IZ = 2273., 4485.72224015285  # kg, kg m^2
LF, LR = 1.374605, 1.714395  # m
CF, CR = 124178.82898505156, 139550.58470228594  # N/rad
FF, FR = .85 * M * 9.81 * np.array([LR, LF]) / (LF + LR)  # N
DRAG = .5 * 1.225 * .3 * 2.2
ROLL = .01 * M * 9.81
# Synthetic sensor and slew bounds from retainedPcbfConfig.m.
EP, EA, ER, EO = 5e-6, .001, 1e-5, .0001  # m, m/s^2, rad/s, m
SLEW = np.array([.04, .5])  # rad/s, 1/s
OMEGA, RANGE, SPEED = .005, 6.5, 10.  # rad/s, m, m/s
ALPHA, T, N = 1.2, .05, 10  # 1/s, s, segments
DIST, REL, EGO_ACC = 10., 1., 1.8  # m, m/s, m/s^2
COURSE = .55  # rad
# State order: estimated position (m), relative velocity (m/s),
# target course (rad), ego yaw rate (rad/s), steer (rad), force ratio.
WIDTH = np.array([.025, .012, .04, .046, .0015, .006, .0018, .014])
G = np.eye(8)[:, 6:]
K = np.array([
    [-.00480, 4.07555, .00183, 1.23625, .0005, -2.23112, -18.88819, -.00418],
    [4.80886, .01180, 3.46519, .01186, 0., .00381, -.00651, -8.29084],
])


def lateral(y, capacity):
    return -y * (1 - abs(y) / (3 * capacity) + y**2 / (27 * capacity**2))


def trim():
    def balance(params):
        vy, steer, ratio = params
        u = (vy + LF * OMEGA) / SPEED
        yf = CF * (u - np.tan(steer)) / (1 + u * np.tan(steer))
        yr = CR * (vy - LR * OMEGA) / SPEED
        cap = np.sqrt(1 - ratio**2)
        fy = lateral(yf, FF * cap)
        rear = lateral(yr, FR * cap)
        front = np.sin(steer) * FF * ratio + np.cos(steer) * fy
        load = ROLL * np.tanh(SPEED / .5) + DRAG * SPEED**2
        fx = np.cos(steer) * FF * ratio - np.sin(steer) * fy + FR * ratio
        return np.array([(fx - load) / M + OMEGA * vy,
                         (front + rear) / M - OMEGA * SPEED,
                         (LF * front - LR * rear) / IZ])

    sol = root(balance, [0., 0., .012])
    assert sol.success and np.max(abs(sol.fun)) < 1e-10
    vy, steer, ratio = sol.x
    target = complex(SPEED, vy + OMEGA * RANGE)
    c = np.array([RANGE, 0., 0., OMEGA * RANGE, np.angle(target), OMEGA, steer, ratio])
    return c, abs(target)


def radar(speed):
    a = np.diag([1., 1.], 1)
    scale = np.diag([1., 2 / ALPHA, (2 / ALPHA)**2])
    p = scale @ np.array([[64., -16., 4.], [-16., 8., -3.],
                          [4., -3., 1.5]]) @ scale / (128 * ALPHA)
    q = np.diag([1, 0, 0]) - a.T @ p - p @ a - ALPHA * p
    inv = np.linalg.inv(p)
    weight = p @ np.linalg.solve(q, p)
    acc = OMEGA * speed
    bounds = np.array([ER * DIST, EA + ER * REL, OMEGA * acc + ER * acc])
    supply = EO**2 + bounds @ abs(weight) @ bounds
    assert min(np.linalg.eigvalsh(mat)[0] for mat in (p, q)) > 1e-5
    assert weight[0, 1] * weight[0, 2] * weight[1, 2] >= 0
    return inv, supply, np.sqrt(np.diag(inv) * supply / ALPHA)


class Box:
    """Component intervals represented by midpoint and nonnegative radius."""
    __array_priority__ = 1000

    def __init__(self, mid, rad=0.):
        self.mid = np.asarray(mid)
        self.rad = np.asarray(rad)

    def __neg__(self):
        return Box(-self.mid, self.rad)

    def __add__(self, other):
        if isinstance(other, Box):
            return Box(self.mid + other.mid, self.rad + other.rad)
        return Box(self.mid + other, self.rad)

    __radd__ = __add__

    def __sub__(self, other):
        return self + (-other)

    def __rsub__(self, other):
        return -self + other

    def bound(self):
        return abs(self.mid) + self.rad

    def __mul__(self, other):
        if isinstance(other, Box):
            return Box(self.mid * other.mid, abs(self.mid) * other.rad + self.rad * other.bound())
        return Box(self.mid * other, self.rad * abs(other))

    __rmul__ = __mul__

    def inverse(self):
        assert self.mid > self.rad
        scale = self.mid**2 - self.rad**2
        return Box(self.mid / scale, self.rad / scale)

    def trig(self):
        assert self.bound() < .2
        return Box(np.cos(self.mid), self.bound() * self.rad), Box(np.sin(self.mid), self.rad)


def tire(y, dy, load, ratio, db):
    # The h=0.1 extension equals the physical force on this domain.
    # Enclose the offset from (mid(y),load), including the path from
    # zero ratio to the current ratio, then bound both derivative rows.
    cap = np.sqrt(1 - ratio.bound()**2)
    u = y.bound() / (3 * load * cap)
    assert u < .1
    slope = (1 - u)**2
    capacity_term = u**2 * (3 - 2 * u) * load * ratio.bound() / cap
    force = Box(lateral(y.mid, load), y.rad + capacity_term * ratio.bound())
    return force, Box(-(1 + slope) / 2, (1 - slope) / 2) * dy + Box(0., capacity_term) * db


def jacobian(c, speed, width, radar_radius, gyro):
    """Bound the extended force derivatives before assembling shared rows."""
    dx, dy, ds, dt, da, dr, dd, db = np.eye(8)
    x, y, s, t, a, r, d, b = [Box(z, h) for z, h in zip(c, width)]
    ca, sa = a.trig()
    cd, sd = d.trig()
    vx = speed * ca - s + Box(0., radar_radius)
    vy = speed * sa - t + Box(0., radar_radius)
    assert vx.mid - vx.rad > 4 and np.hypot(vx.bound(), vy.bound()) < 11
    dvx = -speed * sa * da - ds
    dvy = speed * ca * da - dt
    u = (vy + LF * r) * vx.inverse()
    w = (vy - LR * r) * vx.inverse()
    du = (dvy + LF * dr - u * dvx) * vx.inverse()
    dw = (dvy - LR * dr - w * dvx) * vx.inverse()
    tangent = sd * cd.inverse()
    den = (1 + u * tangent).inverse()
    yf = CF * (u - tangent) * den
    dyf = CF * (1 + tangent * tangent) * den * den * (du - (1 + u * u) * dd)
    front, df = tire(yf, dyf, FF, b, db)
    rear, dbk = tire(CR * w, CR * dw, FR, b, db)
    fy = sd * FF * b + cd * front
    fx = cd * FF * b - sd * front
    dfy = (cd * df + sd * FF * db + fx * dd) * (1 / M)
    # The derivative of ROLL*tanh(2*vx) is bounded by 8*ROLL*exp(-4*vx).
    load_slope = 2 * DRAG * vx + Box(0., 8 * ROLL * np.exp(-4 * (vx.mid - vx.rad)))
    dfx = ((cd * FF + FR) * db - sd * df - fy * dd - load_slope * dvx) * (1 / M)
    roll_error = 2 * ROLL * np.exp(-4 * (vx.mid - vx.rad))
    assert np.hypot((fx + b * FR - ROLL - DRAG * vx * vx).bound() + roll_error,
                    (fy + rear).bound()) < M * EGO_ACC
    # Separate the two lateral forces so their rows in dot(s_y), dot(r) agree.
    rm = r + Box(0., gyro)
    rows = [ds + rm * dy + y * dr, dt - rm * dx - x * dr,
            -dfx + rm * dt + t * dr, -rm * ds - s * dr,
            Box(-dr, 2 * OMEGA * width[4] * da), dfy, dbk * (1 / M)]
    left = np.column_stack([dx, dy, ds, dt, da, -dt + M * LF / IZ * dr, -dt - M * LR / IZ * dr])
    return left, np.stack([row.mid for row in rows]), np.stack([row.rad for row in rows])


def generators(c, speed, rad):
    # At z=c the hidden relative velocity perturbs only the two tire inputs.
    left, mid, radius = jacobian(c, speed, np.zeros(8), rad[1], 0.)
    mid[2, 3] -= OMEGA
    mid[[0, 1, 3, 4]] = 0.
    # Preserve the common velocity error in the two midpoint columns.
    # Additional independent columns enclose their interval remainders,
    # gyro and accelerometer errors and the variations of a_C and hat(a_C).
    # The 1e-9 allowances absorb the residual of the numerical trim.
    defects = (abs(left) @ radius[:, 2:4]).sum(axis=1) * rad[1]
    defects[:4] += ER * abs(c[[1, 0, 3, 2]])
    defects[2:4] += rad[2] + EA + OMEGA * speed * WIDTH[4] + 1e-9
    defects[4] += OMEGA * WIDTH[4]**2 / 2 + 1e-10
    defects[5] += 1e-9
    return np.column_stack([np.diag(defects)[:, 1:6], (left @ mid[:, 2:4]) * rad[1],
                            G @ K[:, [4, 5]] * [COURSE, ER]])


def solve(c, speed, p_inv, supply, rad):
    left, mid, radius = jacobian(c, speed, WIDTH, rad[1], ER)
    scale = np.diag(1 / WIDTH)
    B = scale @ generators(c, speed, rad)
    norm = np.linalg.norm(B, axis=0)
    assert np.all(norm > 0)
    B = B / norm
    F = scale @ (left @ mid + G @ K) @ np.diag(WIDTH) + np.eye(8) * (ALPHA / 2)
    D = np.zeros((8, 2))
    D[:4] = np.kron(p_inv[:2, 0, None], np.eye(2))
    gamma = .55 * ALPHA / supply
    D = scale @ D / np.sqrt(gamma)
    X = cp.Variable((8, 8), symmetric=True)
    weights = cp.Variable(len(norm))
    # Each scalar interval delta_ik in [-1,1] adds a*b' to the scaled
    # Jacobian. Young's inequality bounds the symmetric part for all signs.
    i, k = np.nonzero(radius)
    col = (scale @ left)[:, i]
    factor = np.linalg.norm(col, axis=0)
    col /= factor
    rad_j = radius[i, k] * WIDTH[k] * factor
    u = cp.Variable(len(i))
    Y = X[:, k] @ np.diag(rad_j)
    W = -F @ X - X @ F.T - D @ D.T - col @ cp.diag(u) @ col.T
    robust = cp.bmat([[W, B, Y], [B.T, cp.diag(weights), np.zeros((len(norm), len(i)))],
                      [Y.T, np.zeros((len(i), len(norm))), cp.diag(u)]])
    sigma = weights @ norm**2
    t = cp.Variable()
    rates = np.diag(1 / (SLEW - abs(K[:, [4, 5]]) @ [COURSE, ER])) @ K @ np.diag(WIDTH)
    # Seek a strict reserve in scaled coordinates, including the
    # uncertainty columns. Scaling B divides its multiplier by norm^2.
    assert np.all(SLEW > abs(K[:, [4, 5]]) @ [COURSE, ER])
    prob = cp.Problem(cp.Maximize(t), [robust >> t * np.eye(robust.shape[0]),
                      X >> np.eye(8) * t, cp.diag(X) <= .85**2, sigma <= .42 * ALPHA,
                      cp.diag(rates @ X @ rates.T) <= .85**2])
    prob.solve(solver="CLARABEL")
    assert prob.status == cp.OPTIMAL
    # Rebuild the worst-case Schur bound outside the modeling system.
    metric = X.value
    slack = -F @ metric - metric @ F.T - D @ D.T
    slack -= (B / weights.value) @ B.T
    slack -= (col * u.value) @ col.T
    response = metric[:, k] * rad_j
    slack -= (response / u.value) @ response.T
    eigen = min(np.linalg.eigvalsh(mat)[0] for mat in (metric, slack, robust.value))
    assert eigen > .02 and np.min(weights.value) > 0 and np.min(u.value) > 0
    assert gamma * supply + sigma.value < 1.165 < ALPHA
    print(f"{2**len(i):,} sign vertices covered, scaled margin {eigen:.4g}, "
          f"trace {sigma.value:.6g}/s, joint supply {gamma*supply+sigma.value:.6g}/s")
    return metric * np.outer(WIDTH, WIDTH), gamma, sigma.value


def readout(c, speed, rad, h):
    # In every length-h window, use p_C - R exp(i(chi_C-alpha_0))
    # as a reference circle. Translation disappears after centering.
    z = OMEGA * h / 2
    sinc = np.sin(z) / z
    norm_t = h**1.5 / np.sqrt(12)
    v_ref = abs(speed * np.exp(1j * c[4]) - 1j * OMEGA * RANGE)
    norm_ref = v_ref / OMEGA * np.sqrt(h * (1 - sinc**2))
    cosine = h**1.5 * (sinc - np.cos(z)) / (2 * z * norm_t * np.sqrt(1 - sinc**2))
    distance = np.hypot(*WIDTH[:2]) + rad[0] + RANGE * WIDTH[4] + EP
    # The norm of the difference of the two complex line projections
    # is the sine of their principal angle, at most ||error||/||ref||.
    assert rad[0] < .00113 and distance <= .04
    delta = norm_t * (np.sqrt(1 - cosine**2) - np.sqrt(h) * .04 / norm_ref)
    assert delta > .31
    print(f"Reference offset <= {distance:.9f} m, reference distance "
          f"{norm_t*np.sqrt(1-cosine**2):.9f} s^(3/2), perturbed bound {delta:.9f} s^(3/2)")
    delta = .31  # round the lower bound down, s^(3/2)
    j = EP**2 * h**2 / 2 + EP * EGO_ACC * h**4 / 12 + EGO_ACC**2 * h**6 / 120
    sa = h**2 * EP / (np.sqrt(12) * EA)
    sr = np.sqrt(2 * j) * EP / ER
    tau = h * (EP**2 + sa * EA**2 + sr * ER**2)  # alpha_E=1/h, kappa=0
    # The zero estimate and diagonal shape enclose the cold start.
    prior = np.array([EP, 11., 1.])
    shape = 3.01 * prior**2 / tau
    assert (prior**2 / shape).sum() < tau
    print(f"Ego alpha {1/h:.6g}/s, kappa 0, sa {sa:.10g} s^4, sr {sr:.10g} m^2 s^2, "
          f"initial level {tau:.10g}, initial shape diagonal {shape} in SI units")
    rv = np.sqrt(tau * np.exp(1 + 2 * tau * h / sr) *
                 (1 + h**4 / (12 * sa) + 2 * j / sr)) / delta
    combined = rv + rad[1]
    assert combined < (speed - combined) * np.sin(COURSE)
    angle = np.arcsin(combined / (speed - combined))
    assert rv < 3.19 and angle < .489
    # A constant course readout at trim also fits the very same readout
    # box and generator bounds. Keep the original K, Xi and noise budget.
    assert WIDTH[4] <= COURSE
    print(f"Constant course readout cap from the operating box {WIDTH[4]} rad")
    print(f"Window distance >= {delta} s^(3/2), ego cap {rv:.6f} m/s, "
          f"course cap {angle:.6f} rad < {COURSE} rad")


def admission(c, speed, p_inv, tau, rad, xi, gamma, h):
    # One compatible steady turn with exact initial radar state and
    # noiseless warmup. Include target jerk during warmup.
    chain = np.diag([1., 1.], 1).astype(complex)
    chain[:, 0] -= p_inv[:, 0]
    chain -= 1j * OMEGA * np.eye(3)
    jerk = -OMEGA**2 * speed * np.exp(1j * c[4])
    error = np.linalg.solve(chain, (expm(h * chain) - np.eye(3)) @ [0., 0., jerk])
    assert np.all(abs(error) <= rad)
    assert rad[0] < min(WIDTH[:2]) and rad[1] < min(WIDTH[2:4])
    # The initial course is known at -h. The target rate is fixed, so
    # integrating the measured ego rate to admission costs at most h*ER.
    # Cover readings within ER of trim and a further ER of uncertainty.
    offset = np.zeros(8)
    offset[:4] = -np.array([error[0].real, error[0].imag, error[1].real, error[1].imag])
    level = 0.
    for da, dr in product([-1., 1.], repeat=2):
        offset[4:6] = [da * h * ER, dr * 2 * ER]
        level = max(level, offset @ np.linalg.solve(xi, offset) + gamma * tau)
    print(f"Initial bridge level <= {level:.6f} at eta=0")
    assert level < .586


def check_segment(c, speed, p_inv, supply, rad, xi, gamma, sigma):
    tau = supply / ALPHA
    assert gamma * tau < 1
    assert np.hypot(*((abs(c) + WIDTH)[:2])) + rad[0] < DIST
    assert np.hypot(*((abs(c) + WIDTH)[2:4])) + rad[1] < REL
    assert np.all(abs(c[6:]) + WIDTH[6:] < [np.deg2rad(35.), 1.])
    slew = np.sqrt(np.diag(K @ xi @ K.T)) + abs(K[:, [4, 5]]) @ [COURSE, ER]
    assert np.all(slew < SLEW) and np.all(slew < [.018, .049])
    # z=c and nominal rate zero throughout. The tube covers the whole
    # interval directly, including any first exit from the operating box.
    use = np.sqrt(xi.diagonal()) / WIDTH
    assert use.max() < .86
    print(f"Max box use {use.max():.6f}, rate bounds {slew[0]:.6f} rad/s, {slew[1]:.6f}/s")
    decay = np.exp(-ALPHA * T)
    end = decay + (1 - decay) * (sigma + gamma * supply) / ALPHA
    assert 1 - np.sqrt(end) > .00087
    # n=+1. Use enclosing circles for support and uniform endpoint bounds
    # at both ends, even for the observed segment. Every corner obeys them.
    ego_radius = np.hypot(5.189, 2.022) / 2
    target_radius = np.hypot(4.8, 1.9) / 2
    yaw_loss = DIST * (OMEGA + WIDTH[5]) * T
    position_loss = np.sqrt(xi[0, 0] + p_inv[0, 0] / gamma)
    slip = np.arcsin(1.6 * OMEGA / speed)
    assert 0 < slip < .01
    corner_acc = (1 + np.sin(.01) * target_radius / 1.6) * OMEGA * speed
    chord = T**2 * (EGO_ACC + corner_acc) / 8
    clearance = RANGE - yaw_loss - position_loss - ego_radius - target_radius - chord
    gap = .5  # m
    assert clearance > 1.11 > gap
    print(f"Successor reserve {1-np.sqrt(end):.7f}, uniform clearance >= {clearance:.6f} m, "
          f"{N}+1 identical transitions, F_N <= {-gap/2:.2f} m")

    # Solve the restricted problem too. With c fixed and equal support
    # bounds at all four corners, there is one distinct cone per segment.
    # Both endpoint deficits use the looser bound at T. The analytic peak
    # is therefore -clearance, attained at the arc midpoint.
    slack = cp.Variable(N, nonneg=True)
    d = cp.Variable(nonneg=True)
    aux = cp.Variable(N + 1)
    x = cp.hstack([slack, 0.]) - d + clearance + chord
    constraints = [aux >= 4 * chord - 2 * x]
    constraints += [cp.SOC(2 * x[j], cp.hstack([0., aux[j]])) for j in range(N + 1)]
    weights = 2.**(np.arange(N) / N)
    problem = cp.Problem(cp.Minimize(weights @ slack - d / 2), constraints)
    problem.solve(solver="CLARABEL")
    assert problem.status == cp.OPTIMAL
    assert abs(d.value - clearance) < 1e-7 and weights @ slack.value < 1e-7
    assert abs(problem.value + clearance / 2) < 1e-7
    print(f"Restricted SOCP gap {d.value:.6f} m, value {problem.value:.6f} m")


if __name__ == "__main__":
    center, speed = trim()
    print(f"Trim {center}, target speed {speed:.8f} m/s")
    p_inv, supply, rad = radar(speed)
    print(f"Radar cap {supply/ALPHA:.8g}, radii {rad} in SI units")
    xi, gamma, sigma = solve(center, speed, p_inv, supply, rad)
    h = 20.  # s
    readout(center, speed, rad, h)
    admission(center, speed, p_inv, supply / ALPHA, rad, xi, gamma, h)
    check_segment(center, speed, p_inv, supply, rad, xi, gamma, sigma)
