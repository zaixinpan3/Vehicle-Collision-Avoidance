"""Check the ego disk with synthetic GNSS triples and piecewise constant IMU data.

Use Python 3 and NumPy. Units are metres, seconds and radians. These checks
exercise the mathematics in Section III, without modeling sampling delays.
"""

import numpy as np


# Simulation bounds for position, body acceleration and angular rate.
BOUNDS = (0.04, 0.03, 0.0015)
TOL = 1e-9


def integrals(rate, h):
    """Integrate exp(-i rate s) with weights 1 and 1-s/h on [0,h]."""
    x = -1j * rate * h
    if np.max(abs(x)) > 4:
        raise ValueError("Outside the test series domain")
    # Descending Taylor sums avoid cancellation near zero angular rate.
    plain = ramp = 0.
    for k in range(36, -1, -1):
        plain = (1 + x * plain) / (k + 1)
        ramp = (1 + x * ramp) / (k + 2)
    return h * plain, h * ramp


def arc_disk(d, a, eta):
    """Enclose unit z with |z d - a| <= eta, allowing roundoff in test inputs."""
    da = abs(d) * abs(a)
    discrepancy = abs(abs(d) - abs(a))
    if np.any(discrepancy > eta + 1e-12):
        raise ValueError("Inconsistent triple")
    # Compute 1-cos(half width) directly for nearly singleton arcs.
    gap = np.divide((eta - discrepancy) * (eta + discrepancy), 2 * da,
                    out=np.ones_like(da), where=da > 0)
    gap = np.clip(gap, 0, 1)
    axis = np.divide(np.conj(d) * a + 0j, da, out=np.zeros_like(da, complex), where=da > 0)
    return (1 - gap) * axis, np.sqrt(gap * (2 - gap))


def correction(h, y1, y2, b1, b2, bounds, accel_limit):
    """Return the disk and the two window residual bounds in m/s."""
    ep, ea, er = bounds
    common = 2 * ep / h + ea * h / 2
    gyro = accel_limit * er * h**2
    radius, eta = common + gyro / 6, common + gyro / 2
    m, rho = arc_disk(y1 - y2, b2 - b1, eta)
    return b1 + m * y1, radius + abs(y1) * rho, radius, eta


def propagate(center, radius, rate, accel, h, bounds):
    """Evaluate the prediction by 16-point quadrature of the center speed."""
    def velocity(t):
        return center * np.exp(-1j * rate * t) + accel * integrals(rate, t)[0]

    _, ea, er = bounds
    nodes, weights = np.polynomial.legendre.leggauss(16)
    distance = h / 2 * sum(w * abs(velocity(h * (1 + x) / 2))
                           for x, w in zip(nodes, weights))
    return velocity(h), radius + ea * h + er * distance


def check_windows(rng, count, exact, coast):
    bounds = (0., 0., 0.) if exact else BOUNDS
    ep, ea, er = bounds

    def phases():
        return np.exp(1j * rng.uniform(-np.pi, np.pi, count))

    h = rng.uniform(0.1, 2., count)
    # Build true positions forward in inertial axes. Each half of a
    # triple has its own constant body acceleration, yaw rate and bias.
    q = phases()
    v = rng.uniform(5, 25, count) + 1j * rng.uniform(-2, 2, count)
    center, radius = v + 0.2 * phases(), 0.2
    p = np.zeros(count, complex)
    fixes = [p + ep * phases()]
    history = []
    for _ in range(2):
        r = rng.uniform(-0.8, 0.8, count)
        a = np.zeros(count) if coast else rng.uniform(0.5, 4, count) * phases()
        rm, am = r + er * rng.uniform(-1, 1, count), a + ea * phases()
        plain, ramp = integrals(-r, h)
        p = p + q * h * (v + a * ramp)
        v = (v + a * plain) * np.exp(-1j * r * h)
        q = q * np.exp(1j * r * h)
        center, radius = propagate(center, radius, rm, am, h, bounds)
        assert np.all(abs(v - center) <= radius + TOL)
        fixes.append(p + ep * phases())
        history.append((rm, am))

    (r0, a0), (r1, a1) = history
    y1 = (fixes[2] - fixes[1]) / h
    y2 = (fixes[2] - fixes[0]) / (2 * h)
    plain, ramp = integrals(r1, h)
    b1 = a1 * ramp
    b2 = (a1 * (plain + ramp) + np.exp(-1j * r1 * h) * a0 * integrals(r0, h)[1]) / 2
    estimate, size, bound, eta = correction(h, y1, y2, b1, b2, bounds, 4.)
    assert np.all(abs(v - b1 - np.conj(q) * y1) <= bound + TOL)
    assert np.all(abs(np.conj(q) * (y1 - y2) - (b2 - b1)) <= eta + TOL)
    assert np.all(abs(v - estimate) <= size + TOL)
    if exact and not coast:
        assert np.all(abs(y1 - y2) > 1e-8)
        assert np.all(size == 0)
    if exact and coast:
        assert np.all(radius == 0.2)
    return np.max(abs(v - estimate) - size)


def example(rate):
    """Six seconds at 15 m/s with constant biases and 10 Hz GNSS fixes."""
    ep, ea, er = BOUNDS
    step = 0.1
    rm, am = rate + er, 15j * rate + ea
    center, radius = 0j, 20.
    fixes = 15 * integrals(-rate, np.arange(61) * step)[0] + 1j * ep
    for k in range(1, len(fixes)):
        center, radius = propagate(center, radius, rm, am, step, BOUNDS)
        # Prediction first, then increasing lag. Keep the first minimum.
        if k >= 2:
            offsets = np.arange(1, k // 2 + 1)
            h = offsets * step
            y1 = (fixes[k] - fixes[k - offsets]) / h
            y2 = (fixes[k] - fixes[k - 2 * offsets]) / (2 * h)
            candidates, sizes, _, _ = correction(
                h, y1, y2, am * integrals(rm, h)[1],
                am * integrals(rm, 2 * h)[1], BOUNDS, 3.)
            j = np.argmin(sizes)
            if sizes[j] < radius:
                center, radius = candidates[j], sizes[j]
        assert abs(center - 15) <= radius + TOL
    print(f"Yaw rate {rate:.2f} rad/s at 6 s: radius {radius:.6f} m/s, "
          f"error {abs(center - 15):.6f} m/s")


if __name__ == "__main__":
    np.testing.assert_allclose(arc_disk(0., 0., 0.), (0., 1.))
    np.testing.assert_allclose(arc_disk(1., 1j, 0.), (1j, 0.))
    np.testing.assert_allclose(arc_disk(1., 1., 1.), (0.5, np.sqrt(0.75)))
    try:
        arc_disk(1., 0., 0.)
    except ValueError:
        pass
    else:
        raise AssertionError("An empty arc was accepted")
    rng = np.random.default_rng(20261228)
    n = 16000
    excess = max(check_windows(rng, n, exact, coast)
                 for exact in (False, True) for coast in (False, True))
    print(f"{4*n} triples, {8*n} prediction steps, maximum candidate "
          f"excess {excess:.3g} m/s, tolerance {TOL:g} m/s")
    for rate in (0., 0.02, 0.2):
        example(rate)
