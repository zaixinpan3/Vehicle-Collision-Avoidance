"""Check the manuscript's unit-circle endpoint geometry with synthetic data.

Speeds are in m/s, angles in radians and body coordinates in metres.
Run with Python 3 and NumPy. No vehicle or observer simulation is involved.
"""

from fractions import Fraction

import numpy as np


def speed_arc(w, radius, low, high):
    """Return the disk direction arc as a center and a half-width (-1 if empty)."""
    offset = abs(w)**2 - radius**2
    speed = np.clip(np.sqrt(np.maximum(offset, 0)), low, high)
    threshold = (speed + offset / speed) / 2
    ratio = np.divide(threshold, abs(w), out=np.zeros_like(radius), where=w != 0)
    width = np.arccos(np.clip(ratio, -1, 1))
    width = np.where(threshold <= -abs(w), np.pi, width)
    return np.angle(w), np.where(threshold > abs(w), -1, width)


def support(normal, corner, domain, center, width, mu, half):
    """Measure circular distance using membership and the four arc endpoints."""
    def unit(angle):
        return np.exp(1j * angle)

    def distance(a, b):
        return abs(np.angle(a.conj() * b))

    query = -normal * corner.conjugate() / abs(corner) * unit(mu)
    origin = unit(center)

    def inside(q):
        return (abs(np.angle(q)) <= domain + 1e-13) & (
            distance(origin, q) <= width + 1e-13)

    # An empty intersection has no defined support. Return -inf for the test.
    gap = np.where(inside(query), 0., np.inf)
    for angle in (-domain, domain, center - width, center + width):
        q = unit(angle)
        gap = np.minimum(gap, np.where(inside(q), distance(query, q), np.inf))
    residual = np.maximum(np.minimum(gap, np.pi) - half, 0)
    return np.where(np.isfinite(gap), abs(corner) * np.cos(residual), -np.inf)


def reference_width(w, radius, low, high):
    """Bisect the angle using distance to the radial speed segment."""
    left, right = np.zeros_like(radius), np.full_like(radius, np.pi)
    for _ in range(55):
        mid = (left + right) / 2
        speed = np.clip(abs(w) * np.cos(mid), low, high)
        ok = abs(speed * np.exp(1j * mid) - abs(w)) <= radius
        left, right = np.where(ok, mid, left), np.where(ok, right, mid)
    # Resolve exact tangency and full coverage without trigonometric roundoff.
    minimum = abs(np.clip(abs(w), low, high) - abs(w))
    left = np.where(radius == minimum, 0, left)
    left = np.where(radius >= low + abs(w), np.pi, left)
    return np.where(minimum <= radius, left, -1)


def reference_support(normal, corner, domain, center, width, mu, half):
    """Intersect lifted intervals and maximize the physical projection on each."""
    peak = np.full_like(domain, -np.inf)
    for turn in (-2*np.pi, 0., 2*np.pi):
        a = np.maximum(-domain, center + turn - width)
        b = np.minimum(domain, center + turn + width)
        lo, hi = a - mu - half, b - mu + half
        coefficient = -normal.conj() * corner
        aligned = -np.angle(coefficient)
        aligned += 2*np.pi * np.ceil((lo - aligned) / (2*np.pi))
        ends = np.maximum((coefficient * np.exp(1j * lo)).real,
                          (coefficient * np.exp(1j * hi)).real)
        value = np.where(aligned <= hi, abs(corner), ends)
        peak = np.maximum(peak, np.where(a <= b, value, -np.inf))
    return peak


def symmetric_rows(rng, count):
    """Full centered arcs, symmetric slip and the corresponding chord data."""
    u = np.exp(1j * rng.uniform(-np.pi, np.pi, count))
    u[:4] = [1., -1., 1j, -1j]
    x, y, axle = rng.uniform(.2, 4., (3, count))
    angle = rng.uniform(0., np.pi, (count, 2))
    angle[:3] = [[0., 0.], [np.pi, np.pi], [0., np.pi]]
    slip = rng.uniform(0., 1.5, count)
    slip[::7] = 0.
    length = rng.uniform(.01, .6, count)
    ego = rng.uniform(-5., 3., count)
    acceleration = rng.uniform(.05, 8., count)
    speed_rate = rng.uniform(0., 2., count)
    ends, curvature, keep = [], [], []
    for sx, sy in ((1, 1), (1, -1), (-1, 1), (-1, -1)):
        z = sx * x + 1j * sy * y
        ends.append([reference_support(-u, z, arc, 0., np.pi, 0., slip) for arc in angle.T])
        d = 2 * z.real / axle + (abs(z) / axle)**2
        e = -z.imag / axle
        peak = np.clip(np.arctan2(2 * e, -d) / 2, -slip, slip)
        gain = np.sqrt(1 + d * np.sin(peak)**2 + e * np.sin(2 * peak))
        bound = gain * acceleration + abs(z) * speed_rate / axle
        curvature.append(length**2 / 2 * np.maximum(ego + bound, 0.))
        keep.append(((sy > 0) == (u.imag >= 0)) & ((sx > 0) | (u.real < 0)))
    return np.transpose(ends, (2, 0, 1)), np.array(curvature).T, np.array(keep).T


def arc_nonnegative(x, y, c):
    """Test (1-s)x + sy >= c*s*(1-s) for the entire unit interval."""
    excess = c - x - y
    return (x >= 0) & (y >= 0) & ((excess <= 0) | (excess**2 <= 4 * x * y))


def prune(ends, curvature):
    """Compare the supplied coefficients exactly and keep one copy of ties."""
    # Convert before subtraction so roundoff at tangency cannot discard a row.
    rows = [(Fraction(a), Fraction(b), Fraction(c))
            for (a, b), c in zip(ends, curvature)]
    keep = np.ones(len(rows), dtype=bool)
    for z, (a, b, c) in enumerate(rows):
        for w in np.flatnonzero(keep):
            u, v, k = rows[w]
            if w != z and arc_nonnegative(u - a, v - b, c - k):
                keep[z] = False
                break
    return keep


def check_dominance(rng):
    def envelope(ends, c):
        diff = abs(ends[:, :, 0] - ends[:, :, 1])
        excess = np.maximum(0., c - diff)**2
        return ends.max(axis=2) + np.divide(excess, 4 * c, out=np.zeros_like(c), where=c > 0)

    count = 15000
    ends, c, keep = symmetric_rows(rng, count)
    common = rng.uniform(-5., 5., (count, 1, 2))
    peaks = envelope(ends + common, c)
    full = peaks.max(axis=1)
    reduced = np.where(keep, peaks, -np.inf).max(axis=1)
    assert set(keep.sum(axis=1)) == {1, 2}
    error = np.max(abs(full - reduced))
    assert error < 1e-11
    # With unequal curvature, dominance at both endpoints can fail inside.
    assert prune(np.array([[0., 0.], [-1., -1.]]), np.array([0., 5.])).all()
    assert prune(np.zeros((4, 2)), np.zeros(4)).sum() == 1
    # Tangency at the boundary and in the interior. One upward floating
    # point step in the curvature makes the removed corner necessary.
    for a, b, limit in [(0., 1., 1.), (1., 0., 1.), (1., 4., 9.)]:
        rows = np.array([[a, b], [0., 0.]])
        np.testing.assert_array_equal(prune(rows, np.array([0., limit])), [True, False])
        assert prune(rows, np.array([0., np.nextafter(limit, np.inf)])).all()
    # A negative curvature difference still requires both endpoint tests.
    assert arc_nonnegative(0, 0, -1) and not arc_nonnegative(-1, 1, -10)
    # A reflection-symmetric arc centered at pi reverses x dominance.
    support_at_pi = [reference_support(np.float64(-1.), z, np.pi, np.pi, .1, 0., 0.)
                     for z in (2 + 1j, -2 + 1j)]
    assert support_at_pi[0] < support_at_pi[1]
    print(f"{count} symmetric arcs, max peak difference {error:.3g} m")


def main():
    rng = np.random.default_rng(162713)
    check_dominance(np.random.default_rng(32842))
    count = 30000
    low = rng.uniform(1, 15, count)
    high = low + rng.uniform(0, 25, count)
    w = rng.uniform(0, 35, count) * np.exp(1j * rng.uniform(-np.pi, np.pi, count))
    radius = rng.uniform(0, 40, count)
    domain = np.minimum(np.pi, rng.uniform(0, 4, count))

    # Include zero centers, an origin-touching disk, a singleton, a full
    # circle, a disconnected intersection, and tangency at either speed limit.
    low[:8], high[:8] = 10, 20
    w[:8] = [0, 0, 10, 15, 5, -10, 5, 25]
    radius[:8] = [10, 9, 10, 0, 25, 18, 5, 5]
    domain[:8] = np.pi
    domain[5] = 2.
    center, width = speed_arc(w, radius, low, high)
    np.testing.assert_allclose(width[:8], [np.pi, -1, np.pi/3, 0, np.pi,
                                           np.arccos(-0.62), 0, 0], atol=1e-13)
    oracle = reference_width(w, radius, low, high)
    np.testing.assert_allclose(width, oracle, rtol=0, atol=1e-10)

    for _ in range(4):
        q = np.exp(1j * rng.uniform(-np.pi, np.pi, count))
        nearest = np.clip((w.conj() * q).real, low, high)
        np.testing.assert_array_equal(abs(nearest - w * q.conj()) <= radius,
                                      abs(np.angle(q * np.exp(-1j * center))) <= width)

    mu = rng.uniform(-0.3, 0.3, count)
    half = rng.uniform(0, 0.4, count)
    normal = np.exp(1j * rng.uniform(-np.pi, np.pi, count))
    error, checked = 0., 0
    for corner in (2+1j, 2-1j, -2+1j, -2-1j):
        actual = support(normal, corner, domain, center, width, mu, half)
        expected = reference_support(normal, corner, domain, center, oracle, mu, half)
        valid = np.isfinite(expected)
        np.testing.assert_array_equal(np.isfinite(actual), valid)
        assert valid[5] and not valid[1]
        before = support(normal, corner, domain, 0., np.pi, 0., 0.7)
        assert np.all(actual <= before + 1e-12)
        checked += valid.sum()
        error = max(error, np.max(abs(actual[valid] - expected[valid])))
    assert error < 1e-10
    print(f"{4*count} direction tests, {checked} nonempty corner tests, "
          f"{4*count-checked} empty cases, max error {error:.3g} m")


if __name__ == "__main__":
    main()
