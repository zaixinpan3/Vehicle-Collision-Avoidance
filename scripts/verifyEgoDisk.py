"""Check the conditional ego observer in the manuscript using synthetic data.

Run with Python 3, NumPy, SciPy, CVXPY and Clarabel. Units are m, s and rad.
The filter uses a continuously available position signal. GNSS cuts are
discrete. The numerical checks do not certify a sampled implementation.
"""

from dataclasses import dataclass

import cvxpy as cp
import numpy as np
from scipy.linalg import expm


A = np.array([[0., 1.], [0., 0.]])
B = np.array([[0.], [1.]])
H = np.array([[1., 0.]])
# Position, accelerometer, gyro and physical acceleration bounds in SI units.
BOUNDS = (0.04, 0.03, 0.0015, 3.)
V0 = 20.
TOL = 1e-9


@dataclass
class Design:
    rate: float
    metric: np.ndarray
    gain: np.ndarray
    weights: tuple
    cost: float
    minimum_slack: float


def supply(rate, bounds):
    ep, ea, er, limit = bounds
    drift = limit * er / rate
    return np.array([ep**2, ea**2 + 2 * ea * drift + 2 * drift**2])


def synthesize(rates, bounds):
    """Solve scaled SDPs, then check the original inequalities independently."""
    scale = 100.
    p = cp.Variable((2, 2), symmetric=True)
    sp, sa, cost = cp.Variable(3)
    rate = cp.Parameter(nonneg=True)
    noise = cp.Parameter(2, nonneg=True)
    margin = 1e-6
    q = sp * (H.T @ H) - A.T @ p - p @ A - rate * p
    first = cp.bmat([[q, p @ B], [B.T @ p, cp.reshape(sa, (1, 1), order='C')]])
    second = cp.bmat([[p, B], [B.T, cp.reshape(cost, (1, 1), order='C')]])
    problem = cp.Problem(cp.Minimize(cost), [
        p >> margin * np.eye(2), sp >= margin, sa >= margin,
        first >> margin * np.eye(3), second >> margin * np.eye(3),
        scale * (noise[0] * sp + noise[1] * sa) <= rate - margin])
    designs = []
    for lam in rates:
        rate.value = lam
        noise.value = supply(lam, bounds)
        problem.solve(solver='CLARABEL', tol_gap_abs=1e-9, tol_feas=1e-9,
                      tol_gap_rel=1e-9, warm_start=False)
        if problem.status != cp.OPTIMAL:
            raise RuntimeError((lam, problem.status))
        metric = scale * p.value
        pos, acc = scale * sp.value, scale * sa.value
        tc = cost.value / scale
        gain = pos * np.linalg.solve(metric, H.T)
        residual = pos * H.T @ H - A.T @ metric - metric @ A - lam * metric
        blocks = [metric, np.block([[residual, metric @ B], [B.T @ metric, np.array([[acc]])]]),
                  np.block([[metric, B], [B.T, np.array([[tc]])]])]
        slacks = [pos, acc, lam - noise.value @ [pos, acc]]
        slacks.extend(np.linalg.eigvalsh(block)[0] for block in blocks)
        if not np.all(np.asarray(slacks) > 0):
            raise ValueError((lam, slacks))
        np.testing.assert_allclose(metric @ gain, pos * H.T, atol=1e-10)
        designs.append(Design(lam, metric, gain, (pos, acc), tc, min(slacks)))
    return min(designs, key=lambda d: d.cost)


def levels(design, times, bounds):
    ep = bounds[0]
    initial = np.array([ep, V0])
    start = initial @ abs(design.metric) @ initial
    steady = supply(design.rate, bounds) @ design.weights / design.rate
    return steady + (start - steady) * np.exp(-design.rate * times)


def correct(midpoint, half, y, b, radius):
    """Enclose the prior arc intersected with |y - q b| <= radius."""
    # All angles are local to the prior midpoint. Work on three lifts to
    # preserve both components of disconnected intersections.
    mag = abs(y) * abs(b)
    if abs(abs(y) - abs(b)) > radius + 1e-12:
        raise ValueError("Empty heading cut")
    if mag == 0 or radius >= abs(y) + abs(b):
        return midpoint, half
    # 1 - cos(width) avoids subtracting two large squared norms.
    gap = (radius**2 - (abs(y) - abs(b))**2) / (2 * mag)
    width = 2 * np.arcsin(np.sqrt(np.clip(gap / 2, 0, 1)))
    angle = np.angle(y * np.conj(b * midpoint))
    pieces = []
    for center in (angle - 2*np.pi, angle, angle + 2*np.pi):
        left, right = max(-half, center - width), min(half, center + width)
        if left <= right + 1e-12:
            pieces.append((left, max(left, right)))
    if not pieces:
        raise ValueError("Empty heading intersection")
    # First consider the gap that contains the cut of the prior lift.
    lo, hi = pieces[0][0], pieces[-1][1]
    for first, second in zip(pieces, pieces[1:]):
        if second[0] - first[1] > 2*np.pi - (hi - lo):
            lo, hi = second[0], first[1] + 2*np.pi
    return midpoint * np.exp(0.5j * (lo + hi)), (hi - lo) / 2


def check_dissipation(design):
    """Test the full innovation inequality and the integrated supply envelope."""
    from scipy.integrate import quad

    rng = np.random.default_rng(614)
    errors = rng.normal(size=(2, 4096)) + 1j * rng.normal(size=(2, 4096))
    noise, drift = rng.normal(size=(2, 4096)) + 1j * rng.normal(size=(2, 4096))
    innovation = (H @ errors).ravel() + noise
    derivative = A @ errors - design.gain * innovation + B * drift
    weighted = (design.metric @ errors).conj()
    energy = np.sum(weighted * errors, axis=0).real
    change = 2 * np.sum(weighted * derivative, axis=0).real
    sp, sa = design.weights
    demand = change + design.rate * energy + sp * abs(innovation)**2
    assert np.all(demand <= sp * abs(noise)**2 + sa * abs(drift)**2 + TOL)
    ep, ea, er, limit = BOUNDS
    steady = levels(design, np.inf, BOUNDS)

    def integrand(s):
        return np.exp(-design.rate * s) * (sp * ep**2 + sa * (ea + er * limit * s)**2)

    np.testing.assert_allclose(quad(integrand, 0, np.inf)[0], steady, rtol=TOL)
    for h in (0., 0.02, 1., 6., 20.):
        assert quad(integrand, 0, h)[0] <= -np.expm1(-design.rate * h) * steady + TOL


def check_arcs():
    def cut(prior, angle, half):
        return correct(1., prior, np.exp(1j * angle), 1., 2 * np.sin(half / 2))

    # Two components on opposite sides of the prior midpoint.
    mid, half = cut(2., np.pi, 2.)
    np.testing.assert_allclose([mid, half], [1., 2.], atol=TOL)
    mid, half = cut(3., np.pi, 1.)
    np.testing.assert_allclose([mid, half], [-1., 1.], atol=TOL)
    np.testing.assert_allclose(cut(np.pi, np.pi, 0.), [-1., 0.], atol=TOL)
    assert correct(1j, 1., 0j, 0j, 0.) == (1j, 1.)
    for y, b in [(1., 0.), (-1., 1.)]:
        try:
            correct(1., 0.1, y, b, 0.2)
        except ValueError:
            continue
        raise AssertionError("Inconsistent data accepted")


def transitions(design, yaw, measured_yaw, dt):
    """Exact linear flows for constant body acceleration, rates and sensor biases."""
    f = A - design.gain @ H
    # State order is x_p, x_c, p, c, q*a, n_p. The last two inputs are
    # reset from the physical state and current bias at every step.
    flow = np.zeros((6, 6), complex)
    flow[:2, :2] = f
    flow[:2, [2, 5]] = design.gain
    flow[2, 3] = flow[3, 4] = 1
    flow[4, 4] = 1j * yaw
    body = np.zeros((3, 3), complex)
    body[:2, :2] = f - 1j * measured_yaw * np.eye(2)
    body[:2, 2:] = B
    return expm(flow * dt)[:4], expm(body * dt)[:2]


def replay(design, yaw, count, bounds, seed, uniform=False):
    """Check both sides of corrections every 100 ms over a 20 s interval."""
    rng = np.random.default_rng(seed)
    ep, ea, er, limit = bounds
    dt, steps = 0.02, 1000
    time = np.arange(steps + 1) * dt
    tau = levels(design, time, bounds)
    rp, rc = np.sqrt(np.diag(np.linalg.inv(design.metric))[:, None] * tau)
    q = np.ones(count, complex)
    state = np.zeros((count, 4), complex)
    state[:, 3] = 15 if uniform else rng.uniform(5., V0, count)
    body = np.zeros((count, 2), complex)
    mid, half = q.copy(), np.full(count, np.pi)
    flows = {s: transitions(design, yaw, yaw + s * er, dt) for s in [-1, 1]}

    def phases():
        return np.exp(1j * rng.uniform(-np.pi, np.pi, count))

    def readout(k):
        assert np.all(abs(np.angle(q * mid.conj())) <= half + TOL)
        m = np.maximum(np.cos(half), 0) * mid
        center = body[:, 1] + np.conj(m) * state[:, 1]
        size = rc[k] + abs(state[:, 1]) * np.sqrt(np.maximum(0, 1 - abs(m)**2))
        assert np.all(abs(np.conj(q) * state[:, 3] - center) <= size + TOL)
        return size

    for k in range(1, steps + 1):
        if uniform:
            a = np.full(count, 15j * yaw)
            noise, bias, sign = 1j * ep, ea, 1
        elif k % 25 == 1:
            a, noise, bias = limit * phases(), ep * phases(), ea * phases()
            sign = rng.choice([-1, 1])
        if k == 1:
            state[:, 0] = noise
        flow, body_flow = flows[sign]
        state = np.column_stack((state, q * a, np.broadcast_to(noise, count))) @ flow.T
        body = np.column_stack((body, a + bias)) @ body_flow.T
        q *= np.exp(1j * yaw * dt)
        mid *= np.exp(1j * (yaw + sign * er) * dt)
        half = np.minimum(np.pi, half + er * dt)
        error = state[:, 2:] - state[:, :2] - q[:, None] * body
        energy = np.sum((error @ design.metric) * error.conj(), axis=1).real
        assert np.all(energy <= tau[k] * (1 + TOL) + TOL)
        assert np.all(abs(error[:, 0]) <= rp[k] + TOL)
        assert np.all(abs(error[:, 1]) <= rc[k] + TOL)
        size = readout(k)
        if k % 5 == 0:
            y = state[:, 2] + noise - state[:, 0]
            for j in range(count):
                mid[j], half[j] = correct(mid[j], half[j], y[j], body[j, 0], rp[k] + ep)
            revised = readout(k)
            assert np.all(revised <= size + TOL)
            if uniform and k in (300, 1000):
                # For a uniform turn the physical speed stays exactly 15 m/s.
                np.testing.assert_allclose(state[:, 3], 15 * q, atol=1e-10, rtol=0)
                print(f"Yaw {yaw:g} rad/s at {time[k]:g} s, position {rp[k]:.6f} m, "
                      f"conditional {rc[k]:.6f} + heading {revised[0]-rc[k]:.6f} "
                      f"= body radius {revised[0]:.6f} m/s")
    return count * steps


if __name__ == "__main__":
    check_arcs()
    rates = np.arange(25, 401) / 100
    design = synthesize(rates, BOUNDS)
    check_dissipation(design)
    print(f"{len(rates)} SDPs, grid choice {design.rate:g} 1/s")
    print("P =", design.metric, "L =", design.gain.ravel())
    print("Weights =", *design.weights, "minimum residual =", design.minimum_slack)
    radii = np.sqrt(levels(design, np.inf, BOUNDS) * np.diag(np.linalg.inv(design.metric)))
    print(f"Conditional radii {radii[0]:.6f} m and {radii[1]:.6f} m/s")
    total = 0
    for j, yaw in enumerate((0., 0.02, 0.2, -0.45)):
        for exact in (False, True):
            bounds = (0., 0., 0., BOUNDS[3]) if exact else BOUNDS
            total += replay(design, yaw, 16, bounds, 20261228 + 2*j + exact)
    print(f"{total} time samples, {total//5} corrections, tolerance {TOL:g}")
    for yaw in (0., 0.02, 0.2):
        replay(design, yaw, 1, BOUNDS, 0, uniform=True)
