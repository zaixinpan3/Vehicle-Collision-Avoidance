"""Synthesize and independently check the paper's continuous ego observer."""
import warnings
from itertools import product

import cvxpy as cp
import numpy as np
from scipy.integrate import solve_ivp


SPEED = 23.0  # m/s
NOISE = np.array([0.025, 0.035, 0.002])  # m, m/s^2, rad/s
PRIOR = np.array([NOISE[0], SPEED, 1.0])
C = np.eye(3)[:1]
G = np.eye(3)[:, 1:]
VERTICES = tuple(product((-0.5, 0.5), (2.5, 3.5), (0.12, 0.24)))


def dynamics(ax, ay, yaw):
    return np.array([[0, 1, 0], [0, 0, ax + 1j * ay], [0, 0, 1j * yaw]])


def synthesis(factor):
    """Congruence scaling for the reduced SDP. Eliminate Y by completing the square."""
    rate = cp.Parameter(nonneg=True)
    eta = cp.Parameter(nonneg=True)
    supply_factor = cp.Parameter(nonneg=True)
    scale = factor * np.diag([0.04, 0.15, 0.05])
    initial = np.diag([0.0025, 0.08, 0.0125])
    metric = cp.Variable((3, 3), hermitian=True)
    weights = cp.Variable(3)
    prior = cp.Variable(3)
    limits = cp.Variable(2)
    p = np.linalg.inv(scale) @ metric @ np.linalg.inv(scale)
    noise = cp.sum(weights)
    output = scale @ G @ np.diag([1, SPEED])
    margin = 1e-6
    tests = [
        metric >> margin * np.eye(3),
        weights >= margin,
        noise <= rate - margin,
        cp.diag(prior) - initial @ p @ initial >> margin * np.eye(3),
        eta * (prior @ (PRIOR / initial.diagonal())**2) + supply_factor * noise <= 1 - margin,
        cp.bmat([[metric, output], [output.T, cp.diag(limits)]]) >> margin * np.eye(5),
    ]
    for vertex in VERTICES:
        pa = scale @ p @ dynamics(*vertex) @ scale
        cross = scale @ p @ G @ np.diag(NOISE[1:])
        top = (weights[0] / NOISE[0]**2 * scale @ C.T @ C @ scale
               - pa - pa.H - rate * metric)
        tests.append(cp.bmat([[top, cross], [cross.H, cp.diag(weights[1:])]])
                     >> margin * np.eye(5))
    problem = cp.Problem(cp.Minimize(cp.sum(limits)), tests)

    def solve(lam, lead, chordal):
        rate.value = lam
        eta.value = np.exp(-lam * lead)
        supply_factor.value = (1 - eta.value) / lam
        # Retry inaccurate solutions with another decomposition or congruence.
        with warnings.catch_warnings():
            warnings.filterwarnings("ignore", message="Solution may be inaccurate.*",
                                    category=UserWarning)
            problem.solve(solver="CLARABEL", warm_start=False,
                          chordal_decomposition_enable=chordal,
                          tol_gap_abs=1e-6, tol_gap_rel=1e-6, tol_feas=1e-7)
        if problem.status != cp.OPTIMAL:
            return None
        s = weights.value / NOISE**2
        d0 = prior.value / initial.diagonal()**2
        d = limits.value / np.array([1, SPEED**2])
        gain = np.linalg.solve(p.value, s[0] * C.T)
        return p.value, gain, s, d0, d
    return solve


def check(design, lam, lead):
    """Check both vertex forms and the innovation identity in physical units."""
    p, gain, s, d0, d = design
    z = p @ np.hstack([gain, G])
    eta = np.exp(-lam * lead)
    b = s @ NOISE**2 / lam
    residuals = [min(s), 1 - b, 1 - eta * (d0 @ PRIOR**2) - (1 - eta) * b]
    blocks = [p, np.diag(d0) - p, np.block([[p, G], [G.T, np.diag(d)]])]
    # Coordinates are (e_p, e_c, e_q, n_p, q n_a, i q n_r).
    innovation = np.array([[1, 0, 0, 1, 0, 0]])
    keep = [0, 1, 2, 4, 5]
    for vertex in VERTICES:
        a = dynamics(*vertex)
        pa = p @ a
        q = s[0] * C.T @ C - pa - pa.conj().T - lam * p
        reduced = np.block([[q, p @ G], [G.T @ p, np.diag(s[1:])]])
        x = p @ (a - gain @ C)
        full = np.block([[-x - x.conj().T - lam * p, z],
                         [z.conj().T, np.diag(s)]])
        # Subtract s_p |C e + n_p|^2 from the full dissipation margin.
        lifted = np.zeros_like(full)
        lifted[np.ix_(keep, keep)] = reduced
        np.testing.assert_allclose(full - s[0] * innovation.T @ innovation,
                                   lifted, rtol=1e-11, atol=1e-10)
        blocks.extend([reduced, full])
    residuals.extend(np.linalg.eigvalsh(block)[0] for block in blocks)
    if not np.all(np.isfinite(residuals)) or min(residuals) <= 0:
        raise ValueError((lam, lead, residuals))
    radius = np.sqrt(d[0] + SPEED**2 * d[1])
    return radius, min(residuals)


def check_output(p, radius):
    """Construct an extremizer over the relaxed, instantaneous state set."""
    h = G.T @ np.linalg.solve(p, G)
    a, b, d = h[0, 0].real, h[0, 1], h[1, 1].real
    exact = np.sqrt(a + 2 * SPEED * abs(b) + SPEED**2 * d)
    diagonal = np.diag([a + SPEED * abs(b), d + abs(b) / SPEED])
    assert abs(np.linalg.eigvalsh(diagonal - h)[0]) < 1e-10
    row = np.array([0, 1, SPEED * np.exp(1j * np.angle(b))])
    e = np.linalg.solve(p, row.conj()) / exact
    assert abs(e.conj() @ p @ e - 1) < 1e-10
    assert abs(abs(e[1]) + SPEED * abs(e[2]) - exact) < 1e-10
    assert exact <= radius + 1e-10 and 0 < abs(e[2]) <= 2
    q = np.exp(1j * (np.angle(e[2]) + np.arccos(abs(e[2]) / 2)))
    m = q - e[2]
    c = SPEED * np.exp(1j * np.angle(m.conjugate() * e[1] * e[2]))
    assert abs(abs(m) - 1) < 1e-10
    assert abs(abs(q.conjugate() * c - m.conjugate() * (c - e[1])) - exact) < 1e-10


def simulate(design, lead, radius):
    """Continuous GNSS. Sixteen turns with analytic truth and bounded errors."""
    p, gain, *_ = design
    peak = np.zeros(2)
    times = np.linspace(lead, lead + 10, 1001)
    for k in range(16):
        phase = k * np.pi / 8
        speed = 15 + k % 6
        yaw = (2.6 + 0.8 * k / 15) / speed
        assert 0.12 <= yaw - NOISE[2] <= yaw + NOISE[2] <= 0.24
        assert 2.5 <= speed * yaw - NOISE[1] <= speed * yaw + NOISE[1] <= 3.5

        def truth(t):
            q = np.exp(1j * (phase + yaw * t))
            pos = speed * (q - np.exp(1j * phase)) / (1j * yaw)
            return pos, speed * q, q

        def flow(t, estimate):
            pos = truth(t)[0]
            u = phase + (k % 4) * t
            pm = pos + NOISE[0] * np.exp(1j * u)
            am = 1j * speed * yaw + NOISE[1] * np.exp(-1.3j * u)
            rm = yaw + NOISE[2] * np.cos(0.7 * u)
            _, c, q = estimate
            return np.array([c, q * am, 1j * rm * q]) + gain[:, 0] * (pm - estimate[0])

        initial = [NOISE[0] * np.exp(1j * phase), 0j, 0j]
        solution = solve_ivp(flow, (0, times[-1]), initial, t_eval=times,
                             method="DOP853", atol=1e-11, rtol=1e-10)
        assert solution.success and len(solution.t) == len(times)
        error = np.array(truth(times)) - solution.y
        level = (error.conj() * (p @ error)).sum(axis=0).real
        _, c, q = solution.y
        velocity = np.conj(q) * c / np.maximum(1, abs(q))
        peak = np.maximum(peak, [max(level), max(abs(velocity - speed))])
    assert peak[0] <= 1 + 1e-9 and peak[1] <= radius + 1e-9
    return peak


def main():
    solvers = [synthesis(factor) for factor in (1.0, 1.25)]
    trials = [(6, 2125, range(1750, 2501, 25)),
              (12.5, 1100, range(900, 1301, 10)),
              (25, 580, range(480, 681, 5))]
    for lead, reference, grid in trials:
        results = {}
        retries = 0
        for index in grid:
            lam = index / 1000
            for attempt, (solve, chordal) in enumerate(product(solvers, (False, True))):
                try:
                    design = solve(lam, lead, chordal)
                except cp.error.SolverError:
                    continue
                if design is None:
                    continue
                radius, margin = check(design, lam, lead)
                break
            else:
                raise RuntimeError(f"No reliable solution for {lead} s at {lam} /s")
            retries += attempt
            check_output(design[0], radius)
            results[index] = (radius, margin, design)
        best = min(grid, key=lambda i: results[i][0])
        radius, margin, design = results[reference]
        peak = simulate(design, lead, radius)
        print(f"{lead:g} s, {len(grid)} trials, {retries} retries, "
              f"minimum residual {min(item[1] for item in results.values()):.3g}")
        print(f"Grid minimum {best / 1000:g} /s, {results[best][0]:.7f} m/s")
        print(f"Reference {reference / 1000:g} /s, {radius:.7f} m/s, "
              f"minimum residual {margin:.3g}")
        print(f"Gain {design[1].ravel()}, peak V {peak[0]:.6f}, "
              f"peak error {peak[1]:.6f} m/s")


if __name__ == "__main__":
    main()
