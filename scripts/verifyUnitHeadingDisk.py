"""Verify the sharp observer identity and the unit-heading velocity readout in SI units."""

from math import hypot, sqrt

import numpy as np


def velocity_disk(v_hat, q_hat, block, level):
    """Return center (m/s), radius (m/s), and reciprocal multiplier parameter t = 1/s.

    The Hermitian block of the unscaled shape is ordered as body velocity,
    inertial-to-body rotation. The third result is zero for a limiting disk.
    This reference calculation uses floating point without outward rounding.
    """
    block = np.asarray(block)
    if (block.shape != (2, 2) or not np.isfinite(block).all()
            or not np.allclose(block, block.conj().T, atol=0., rtol=1e-12)
            or not np.isfinite([v_hat, q_hat, level]).all() or level < 0):
        raise ValueError("Expected a Hermitian shape, finite estimates and nonnegative level")
    a, b, c = block[0, 0].real, block[0, 1], block[1, 1].real
    # Eliminate the heading first to recover the conditional velocity shape.
    a_perp = np.linalg.cholesky(block[::-1, ::-1])[1, 1].real**2
    k, h = b / c, abs(q_hat)
    delta = c * level - (1 - h)**2
    if delta < 0:
        raise ValueError("The ellipsoid contains no unit heading")
    beta = abs(b)**2 / c
    if h == 0:
        return v_hat, abs(k) + sqrt(a_perp * delta / c), sqrt(beta * delta / a_perp)
    if delta == 0 or beta == 0:
        return v_hat + k * (q_hat / h - q_hat), sqrt(a_perp * delta / c), h

    # The left side of (t-h)[a_perp(t+h)+2 beta h/t] = beta delta
    # increases from zero at h. Omitting the second term bounds t above.
    lo, hi = h, hypot(h, sqrt(beta * delta / a_perp))
    while True:
        t = lo + (hi - lo) / 2
        if t == lo or t == hi:
            break
        if (t - h) * (a_perp * (t + h) + 2 * beta * (h / t)) < beta * delta:
            lo = t
        else:
            hi = t
    radius_sq = (a_perp + beta / t) * (delta + (t - h)**2 / t) / c
    if radius_sq > a * level:
        return v_hat, sqrt(a * level), 1.
    return v_hat + k * (q_hat / t - q_hat), sqrt(radius_sq), t


def draw(rng, shape):
    return rng.normal(size=shape) + 1j * rng.normal(size=shape)


def check_innovation(rng, count):
    """Evaluate the derivative before completing the square, including unequal shapes."""
    worst = 0.
    for j in range(count):
        a, c, g = draw(rng, (3, 3)), draw(rng, (1 + j % 2, 3)), draw(rng, (3, 2))
        z = draw(rng, (3, 3))
        sigma = np.eye(3) + z @ z.conj().T
        r, alpha, omega = rng.uniform(.1, 2.), rng.uniform(.1, 2.), rng.normal()
        e, y, w = draw(rng, 3), draw(rng, len(c)), draw(rng, 2)
        pe = np.linalg.solve(sigma, e)
        gain = sigma @ c.conj().T / r
        flow = a @ sigma + sigma @ a.conj().T + alpha * sigma
        flow += g @ g.conj().T - r * gain @ gain.conj().T
        step = draw(rng, 3)
        excess = (j % 3 - 1) * np.outer(step, step.conj())
        de = a @ e - gain @ y + g @ w - 1j * omega * e
        derivative = np.vdot(pe, 2 * de - (flow + excess) @ pe).real
        terms = [derivative, alpha * np.vdot(e, pe).real, np.linalg.norm(y)**2 / r,
                 -np.linalg.norm(c @ e - y)**2 / r, -np.linalg.norm(w)**2,
                 np.linalg.norm(w - g.conj().T @ pe)**2, np.vdot(pe, excess @ pe).real]
        worst = max(worst, abs(sum(terms)) / (1 + sum(map(abs, terms))))
    assert worst < 1e-11, worst
    print(f"{count} innovation identities, max scaled residual {worst:.3g}")


def check_disk(v_hat, q_hat, sigma, level):
    """Test the full preimages of a diameter and the entire disk at each sampled phase."""
    block = sigma[1:, 1:]
    center, radius, t = velocity_disk(v_hat, q_hat, block, level)
    a, b, c = block[0, 0].real, block[0, 1], block[1, 1].real
    assert 0 <= radius <= sqrt(level * a) + 1e-11
    if abs(abs(b)**2 * level + a * (abs(q_hat)**2 - 1)) < 1e-12:
        np.testing.assert_allclose([center, radius], [v_hat, sqrt(level * a)],
                                   atol=1e-10, rtol=1e-12)
    phase = b / abs(b) if b != 0 else 1.
    if q_hat == 0:
        headings = np.array([1., -1.])
    else:
        phase *= 1j * q_hat / abs(q_hat)
        shift = b.conjugate() * radius * phase / (t * (a - abs(b)**2 / c) + abs(b)**2 / c)
        headings = q_hat / t + np.array([shift, -shift])
    velocities = center + np.array([phase, -phase]) * radius
    # Direct minimization in the original three-coordinate precision matrix.
    precision = np.linalg.inv(sigma)
    errors = np.empty((3, 2), complex)
    errors[1:] = velocities - v_hat, headings - q_hat
    errors[0] = -(precision[0, 1:] @ errors[1:]) / precision[0, 0]
    energy = np.sum(errors.conj() * (precision @ errors), axis=0)
    heading_residual = max(abs(abs(headings) - 1))
    level_residual = max(abs(energy - level)) / (1 + level)

    # Enumerate unit headings on the entire feasible arc, including both ends.
    h = abs(q_hat)
    if h == 0:
        half_angle, axis = np.pi, 1.
    else:
        fraction = (c * level - (1 - h)**2) / (4 * h)
        half_angle, axis = 2 * np.arcsin(sqrt(min(1., fraction))), q_hat / h
    angle = np.linspace(-half_angle, half_angle, 129)
    q = axis * np.exp(1j * angle)
    conditional = v_hat + b / c * (q - q_hat)
    # Keep unit modulus exact even at zero slack on a full circle.
    slack = level - ((1 - h)**2 + 4 * h * np.sin(angle / 2)**2) / c
    # Suppress roundoff only at the angular endpoints in this independent check.
    conditional_r = np.sqrt((a - abs(b)**2 / c) * np.maximum(0., slack))
    excess = max(abs(conditional - center) + conditional_r - radius)
    return heading_residual, level_residual, max(0., excess)


def main(count=3000):
    rng = np.random.default_rng(20270101)
    check_innovation(rng, count)
    worst = np.zeros(3)
    for j in range(count):
        z = draw(rng, (3, 3))
        sigma = np.eye(3) + z @ z.conj().T
        q_hat = 0. if j % 11 == 0 else draw(rng, ())
        level = ((1 - abs(q_hat))**2 + rng.uniform(.01, 6.)) / sigma[2, 2].real
        worst = np.maximum(worst, check_disk(draw(rng, ()), q_hat, sigma, level))
    cases = [(0., 1.), (0., 2.), (.5, .25), (1., 0.), (2., 1.),
             (1e-12j, 1.5), (.25j, 1.5625), (2., 1. + 1e-9),
             (.5, 3.), (0., 4.), (1j, .75)]
    for b in (0., .5 + .5j):
        sigma = np.array([[2., .2j, .1], [-.2j, 2., b], [.1, b.conjugate(), 1.]])
        for q_hat, level in cases:
            worst = np.maximum(worst, check_disk(2 - 1j, q_hat, sigma, level))
        try:
            velocity_disk(0., .5, sigma[1:, 1:], .24)
        except ValueError as exc:
            assert "no unit heading" in str(exc)
        else:
            raise AssertionError("Empty intersection accepted")
    assert (worst < [1e-10, 1e-10, 1e-9]).all(), worst
    print(f"{count} random and {2*len(cases)} boundary cases, two empty sets rejected")
    print(f"Max heading and scaled level residuals {worst[0]:.3g}, {worst[1]:.3g}")
    print(f"Max sampled conditional disk excess {worst[2]:.3g} m/s")


if __name__ == "__main__":
    main()
