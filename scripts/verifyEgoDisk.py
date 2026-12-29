"""Check the continuous rotating ego observer on synthetic kinematics in SI units."""

import numpy as np
from scipy.integrate import quad, solve_ivp

A = np.zeros((3, 3))
A[0, 1] = 1
B = np.array([0., 1., 0.])
ALPHA = 0.5  # 1/s
WEIGHTS = np.array([0.5, 100.])  # s^4 and m^2 s^2
EPS = np.array([0.025, 0.035, 0.002])  # m, m/s^2, rad/s
SPEED = 23.  # m/s
ACCEL = 3.  # m/s^2
SIGMA0 = np.diag([0.01, 1000., 3.])
TAU0 = np.array([EPS[0]**2, SPEED**2, 1.]) @ (1 / SIGMA0.diagonal())
WINDOW = 4.  # s
KAPPA = 0.001  # m^2


def outer(x):
    return np.outer(x, x.conj())


def supply(kappa):
    return EPS[0]**2 + WEIGHTS @ EPS[1:]**2 + kappa


def flow(estimate, sigma, level, pos, accel, rate, kappa):
    """Use measured position relative to a fixed origin on this interval."""
    row = np.array([1, 0, -pos])
    h = outer(row.conj())
    h[2, 2] += kappa
    g = np.column_stack((-B, 1j * estimate))
    correction = h @ estimate
    dz = A @ estimate - 1j * rate * estimate + B * accel - sigma @ correction
    ds = (A @ sigma + sigma @ A.T + ALPHA * sigma
          + (g / WEIGHTS) @ g.conj().T - sigma @ h @ sigma)
    dtau = supply(kappa) - ALPHA * level - np.vdot(estimate, correction).real
    # Remove the skew-Hermitian roundoff component of the derivative.
    return dz, (ds + ds.conj().T) / 2, dtau


def shift(delta):
    transform = np.eye(3, dtype=complex)
    transform[0, 2] = -delta
    return transform


def check_identities(count=3000):
    rng = np.random.default_rng(20261229)

    def draw(shape=()):
        return rng.standard_normal(shape) + 1j * rng.standard_normal(shape)

    worst = np.zeros(3)
    for index in range(count):
        kappa = KAPPA if index % 2 else 0.
        pos, vel, accel, delta = draw(4)
        rate = rng.normal()
        zeta = np.exp(1j * rng.uniform(-np.pi, np.pi))
        truth = np.array([zeta * pos, vel, zeta])
        estimate = draw(3)
        root = draw((3, 3))
        sigma = np.eye(3) + root @ root.conj().T
        ep, ea, er = EPS * rng.uniform(-1., 1., 3)
        np_, na = np.array([ep, ea]) * np.exp(1j * rng.uniform(-np.pi, np.pi, 2))
        measured = (accel + na, rate + er, kappa)
        dz, ds, dtau = flow(estimate, sigma, 1., pos + np_, *measured)
        de = A @ truth + B * accel - 1j * rate * truth - dz
        error = truth - estimate
        pe = np.linalg.solve(sigma, error)
        energy = np.vdot(error, pe).real
        derivative = np.vdot(pe, 2 * de - ds @ pe).real
        g = np.column_stack((-B, 1j * estimate))
        noise = np.array([na, er])
        square = np.sqrt(WEIGHTS) * noise - (g.conj().T @ pe) / np.sqrt(WEIGHTS)
        loss = abs(estimate[0] - (pos + np_) * estimate[2])**2 + kappa * abs(estimate[2])**2
        rhs = ep**2 + kappa + WEIGHTS @ abs(noise)**2 - np.vdot(square, square).real
        residual = abs(derivative + ALPHA * energy + loss - rhs)
        assert abs(dtau + ALPHA + loss - supply(kappa)) < 1e-11

        t = shift(delta)
        shifted = flow(t @ estimate, t @ sigma @ t.conj().T, 1.,
                       pos + np_ - delta, *measured)
        expected = (t @ dz, t @ ds @ t.conj().T, dtau)
        mismatch = max(np.linalg.norm(x - y) / (1 + np.linalg.norm(y))
                       for x, y in zip(shifted, expected))
        radius = np.sqrt(sigma[1, 1].real)
        boundary = sigma @ B / radius
        projection = max(abs(boundary[1] - radius),
                         abs(np.vdot(boundary, np.linalg.solve(sigma, boundary)) - 1))
        worst = np.maximum(worst, [residual, mismatch, projection])
    assert np.all(worst < 1e-10), worst
    print(f"{count} cases, max dissipation, relative shift and projection residuals:", worst)


def motion(kind, t):
    """Return position, body velocity, conjugate heading and noisy continuous signals."""
    if kind == "turn":
        q = np.exp(0.2j * t)
        pos, c, acc = 75j * (1 - q), 15 * q, 3j * q
    elif kind == "reversal":
        pos = 15 * t + 2j * (1 - np.cos(1.2 * t))
        c = 15 + 2.4j * np.sin(1.2 * t)
        acc = 2.88j * np.cos(1.2 * t)
    else:
        assert kind == "straight"
        pos, c, acc = 15 * t, 15., 0.
    zeta = np.conj(c) / abs(c)
    np_ = EPS[0] * np.exp(0.31j * t)
    na = 0. if kind == "straight" else EPS[1] * np.exp(-0.53j * t)
    nr = EPS[2] * np.cos(0.7 * t)
    return pos, abs(c), zeta, pos + np_, zeta * acc + na, np.imag(acc / c) + nr


def regularized_cap():
    h = WINDOW
    sa, sr = WEIGHTS
    cap = max(TAU0, supply(KAPPA) / ALPHA)
    beta = ALPHA + 2 * cap / sr

    def integrand(s):
        x = s / h
        g, dg, ddg = x*x*(3 - 2*x), 6*x*(1 - x)/h, 6*(1 - 2*x)/h**2
        f = ((1/sa + 2*SPEED**2/sr)*g**2 + ddg**2
             + ((SPEED*abs(dg) + EPS[0]*abs(ddg))**2 / KAPPA))
        return np.exp(beta * (h - s)) * f

    value = np.sqrt(cap * quad(integrand, 0, h, points=[h/2])[0])
    floor = SPEED * np.sqrt(beta / (ALPHA * -np.expm1(-beta*h)))
    assert value >= floor > SPEED
    print(f"Regularized cap {value:.4f} m/s, analytical floor {floor:.4f} m/s")
    return value


def excited_cap(kind, start, kappa):
    """Numerical check on one measured window, not a uniform excitation certificate."""
    h = WINDOW
    grid, weights = np.polynomial.legendre.leggauss(32)
    s, weights = (grid + 1) * h/2, weights * h/2
    pm = motion(kind, start + s)[3]
    design = np.column_stack((np.ones_like(s), pm - pm[0]))
    root = np.sqrt(weights)
    coeff = np.linalg.lstsq(root[:, None] * design, root * s, rcond=None)[0]
    residual = s - design @ coeff
    distance2 = weights @ abs(residual)**2
    moments = weights * residual.conj() / distance2
    np.testing.assert_allclose(moments @ np.column_stack((design, s)), [0, 0, 1],
                               atol=1e-8, rtol=0.)
    cap = max(TAU0, supply(kappa) / ALPHA)
    sa, sr = WEIGHTS
    beta = ALPHA + 2 * cap / sr
    integral = weights @ ((h - s) * (EPS[0] + ACCEL * s**2/2)**2)
    return np.sqrt(cap * np.exp(beta*h) * (1 + h**4/(12*sa) + 2*integral/sr) / distance2)


def simulate(kind, kappa, bound):
    state = np.r_[np.zeros(3, complex), SIGMA0.ravel(), TAU0]
    origin = motion(kind, 0.)[3]
    samples = []

    def rhs(t, state):
        pm, am, rm = motion(kind, t)[3:]
        dz, ds, dtau = flow(state[:3], state[3:12].reshape(3, 3),
                            state[-1], pm - origin, am, rm, kappa)
        return np.concatenate((dz, ds.ravel(), [dtau]))

    for start in range(12):
        times = np.linspace(start, start + 1, 101)
        result = solve_ivp(rhs, (start, start + 1), state, t_eval=times,
                           method="DOP853", rtol=1e-10, atol=1e-12)
        assert result.success, result.message
        for t, state in zip(times[1:], result.y.T[1:]):
            pos, v, zeta = motion(kind, t)[:3]
            sigma = state[3:12].reshape(3, 3)
            level = state[-1].real
            assert np.linalg.norm(sigma - sigma.conj().T) < 1e-8
            np.linalg.cholesky(sigma)
            error = np.array([zeta * (pos - origin), v, zeta]) - state[:3]
            energy = np.vdot(error, np.linalg.solve(sigma, error)).real
            radius = np.sqrt(level * sigma[1, 1].real)
            assert energy <= level + 1e-8 and abs(error[1]) <= radius + 1e-8
            if kind == "straight":
                assert state[1] == 0 and radius >= v - 1e-8
            if kappa and t >= WINDOW:
                assert radius <= bound
            samples.append((abs(error[1]), radius))
        if kind != "straight" and times[-1] >= WINDOW:
            assert radius <= excited_cap(kind, times[-1] - WINDOW, kappa)
        # A change of coordinates at each second keeps the GNSS row small.
        new_origin = motion(kind, times[-1])[3]
        transform = shift(new_origin - origin)
        sigma = transform @ sigma @ transform.conj().T
        sigma = (sigma + sigma.conj().T) / 2
        state = np.r_[transform @ state[:3], sigma.ravel(), level]
        origin = new_origin
    print(f"{kind:9} kappa={kappa:.3f}, {len(samples)} samples, "
          f"final error {samples[-1][0]:.5f}, radius {samples[-1][1]:.5f} m/s")


if __name__ == "__main__":
    check_identities()
    bound = regularized_cap()
    for name in ("straight", "turn", "reversal"):
        for weight in (0., KAPPA):
            simulate(name, weight, bound)
