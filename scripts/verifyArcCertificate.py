"""Check the fixed-gap barrier derivation with synthetic data.

Run with Python, NumPy, SciPy, CVXPY and Clarabel. Projection lengths are
in metres. These checks cover mathematical identities and conic programs.
They do not simulate the vehicle or certify floating-point control software.
"""
from decimal import Decimal, localcontext
from itertools import combinations, product

import cvxpy as cp
import numpy as np
from scipy.linalg import solve_continuous_lyapunov


def check_identity(rng):
    """Differentiate the two storages, including the common rotation."""
    peak = np.zeros(2)

    def draw(*shape):
        return rng.normal(size=shape) + 1j * rng.normal(size=shape)

    # A constant radar metric with strictly positive dissipation.
    m = np.diag([1., 1.], 1) + np.eye(3) / 2
    gram = np.diag([1., 0., 0.])
    radar_p = solve_continuous_lyapunov(m.T, gram - .002 * np.eye(3))
    q = gram - m.T @ radar_p - radar_p @ m
    h = np.linalg.cholesky(q)
    for k in range(1000):
        for radar in (False, True):
            a = np.diag([1., float(radar)], 1)
            e = draw(3)
            omega = rng.normal()
            if radar:
                c = np.array([1., 0., 0.])
                alpha, r = 1., 1.
                p = radar_p
                sigma = np.linalg.inv(p)
                d = draw(3)
                g, w = sigma @ h, np.linalg.solve(h, p @ d)
                np.testing.assert_allclose(g @ w, d, atol=1e-11)
                n = draw()
                ds = np.zeros_like(p)
            else:
                alpha, r = .5, rng.uniform(.1, 2.)
                z = draw(3)
                z[2] = np.exp(1j * rng.normal())
                hat = z - e
                noise = draw()
                c = np.array([1., 0., -(z[0] / z[2] + noise)])
                n = z[2] * noise
                t = draw(3, 3)
                sigma = np.eye(3) + t @ t.conj().T
                p = np.linalg.inv(sigma)
                g = np.column_stack(([0., -1., 0.], 1j * hat))
                g *= [.1 * (k % 3 != 0), .01 * (k % 5 != 0)]
                w = np.array([draw(), rng.normal()])
                d = g @ w
                ds = a @ sigma + sigma @ a.T + alpha * sigma + g @ g.conj().T
                ds -= sigma @ np.outer(c.conj(), c) @ sigma / r
                np.testing.assert_allclose(c @ e + n, -c @ hat, atol=1e-12)
            np.linalg.cholesky(p)
            y = c @ e + n
            de = a @ e - sigma @ c.conj() * y / r + d - 1j * omega * e
            pe = p @ e
            dv = (2 * np.vdot(pe, de) - np.vdot(pe, ds @ pe)).real
            lhs = dv + alpha * np.vdot(e, pe).real + abs(y)**2 / r
            rhs = abs(n)**2 / r + np.linalg.norm(w)**2 - np.linalg.norm(w - g.conj().T @ pe)**2
            scale = 1 + abs(lhs) + abs(n)**2 / r + np.linalg.norm(w)**2
            peak[int(radar)] = max(peak[int(radar)], abs(lhs - rhs) / scale)
    assert peak.max() < 1e-10
    print("1000 trials per observer, max scaled residuals (ego, radar)", peak)


def check_entrance(rng):
    """Use P-normalized distances. Test the common multiplier and strict gain."""
    corners = np.array(list(product((-1., 1.), repeat=2)))
    count = 0
    for _ in range(1000):
        t = rng.normal(size=(6, 6))
        p = np.eye(6) + t.T @ t
        prior, center = rng.normal(size=(2, 6))
        offsets = np.zeros((4, 6))
        offsets[:, -2:] = .1 * corners
        vertices = center + offsets
        eta = rng.random()
        new = eta * prior + (1 - eta) * (center + .02 * rng.normal(size=6))

        def square(v):
            return np.einsum('...i,ij,...j->...', v, p, v)

        radius = 1.01 * np.sqrt(square(eta * prior + (1 - eta) * vertices - new).max()) / (1 - eta)
        for points in (vertices, rng.dirichlet(np.ones(4), 20) @ vertices):
            lhs = square(points - new) - radius**2
            rhs = eta * (square(points - prior) - radius**2)
            assert np.all(lhs <= rhs + 1e-11)
        count += 1
    # A box of diameter > 2 with nonempty overlap. At eta=1 the
    # triangle test forces the old center. The new test permits translation.
    v = np.array(list(product((.25, 3.), (-.1, .1))))
    target = np.array([.4, 0.])
    assert np.linalg.norm(v[0]) < 1 and np.linalg.norm(v[0] - v[-1]) > 2
    assert np.all(np.linalg.norm(v - target, axis=1) < np.linalg.norm(v, axis=1))
    c, eta = cp.Variable(2), cp.Variable()
    rows = [eta >= 0, eta <= 1]
    for point in v:
        rows.append(cp.sum_squares(point - c) <= 1 + eta * (point @ point - 1))
    problem = cp.Problem(cp.Minimize(cp.norm(c - target)), rows)
    assert problem.solve(solver="CLARABEL") < 1e-8
    assert len(problem.get_problem_data("CLARABEL")[0]["dims"].soc) == 1 + len(v)
    print(count, "entrance comparisons and a strict inclusion improvement verified")


def envelope(rows):
    """Return the left tail, positive slope jumps and curved intervals.

    Each row contains T0, T1 and C. Use extra precision for intersections,
    then convert to double precision for the conic tests.
    """
    with localcontext() as ctx:
        ctx.prec = 65
        zero, one = Decimal(0), Decimal(1)
        pieces, knots = [], set()
        for t0, t1, c in rows:
            t0, t1, c = map(Decimal.from_float, map(float, (t0, t1, c)))
            assert c >= 0
            a, b = t0 - t1 - c, t0 - t1 + c
            knots.update((a, b))
            pieces.append((-Decimal('Infinity'), a, (zero, zero, t0)))
            pieces.append((b, Decimal('Infinity'), (zero, one, t1)))
            if c:
                pieces.append((a, b, (one / (4 * c), -a / (2 * c), t0 + a * a / (4 * c))))
        for (lo, hi, p), (l2, h2, q) in combinations(pieces, 2):
            if max(lo, l2) >= min(hi, h2):
                continue
            a, b, c = (x - y for x, y in zip(p, q))
            roots = []
            if a:
                disc = b * b - 4 * a * c
                if disc >= 0:
                    roots = [(-b + sign * disc.sqrt()) / (2 * a) for sign in (-1, 1)]
            elif b:
                roots = [-c / b]
            knots.update(x for x in roots if max(lo, l2) < x < min(hi, h2))
        knots = sorted(knots)
        cuts = [knots[0] - 1, *knots, knots[-1] + 1]
        active = []
        for lo, hi in zip(cuts, cuts[1:]):
            x = (lo + hi) / 2
            valid = [p for left, right, p in pieces if left <= x <= right]
            poly = max(valid, key=lambda p: (p[0] * x + p[1]) * x + p[2])
            if active and active[-1][2] == poly:
                active[-1] = (active[-1][0], hi, poly)
            else:
                active.append((lo, hi, poly))
        jumps, curves = [], []
        slope = zero
        eps = Decimal('1e-26')
        for lo, hi, (a, b, _) in active:
            jump = 2 * a * lo + b - slope
            assert jump >= -eps
            if jump > eps:
                jumps.append((float(lo), float(jump)))
            if a > 0:
                curves.append((float(lo), float(hi - lo), float(2 * a)))
            slope = 2 * a * hi + b
        assert slope == 1
        return max(rows[:, 0]), jumps, curves


def peak(rows, x):
    """Direct corner maxima, including both endpoints when C is zero."""
    a, b, c = rows.T
    u = b + np.asarray(x)[..., None] - a + c
    s = np.clip(u / np.where(c > 0, 2 * c, 1.), 0., 1.)
    s = np.where(c > 0, s, u > 0)
    return (a + s * (u - c * s)).max(axis=-1)


def check_envelopes(rng):
    from verifyCornerSupport import prune

    special = [
        [[0, 0, 0]] * 4, [[1, 0, 1]] * 4,
        [[0, 2, 0], [2, 0, 0], [1, 1, 3], [1, 1, 0]],
        [[0, 1, 2], [1, 0, 2], [1, 0, 2], [0, 0, 0]],
    ]
    worst, points, curved, mixed, pruned = 0., 0, 0, 0, 0
    for k in range(1000):
        rows = rng.uniform(-3., 3., (4, 3))
        rows[:, 2] = rng.uniform(.05, 4., 4) * (rng.random(4) > .25)
        if k < len(special):
            rows = np.asarray(special[k], dtype=float)
        left, jumps, curves = envelope(rows)
        keep = prune(rows[:, :2], rows[:, 2])
        if not keep.all():
            # Compare the merged polynomials via the left tail, slope jumps
            # and curved intervals. Inactive intersections need not coincide.
            assert envelope(rows[keep]) == (left, jumps, curves)
            pruned += 1
        ends = [a for a, _ in jumps] + [x for a, h, _ in curves for x in (a, a + h)]
        x = np.r_[rng.uniform(-10., 10., 100), ends, np.nextafter(ends, np.inf),
                  np.nextafter(ends, -np.inf)]
        approx = np.full_like(x, left)
        for a, j in jumps:
            approx += j * np.maximum(x - a, 0.)
        for a, h, mu in curves:
            u = np.clip(x - a, 0., h)
            approx += mu * (.5 * u**2 + h * np.maximum(x - a - h, 0.))
        worst = max(worst, np.max(abs(approx - peak(rows, x))))
        points += len(x)
        curved += bool(curves)
        mixed += bool(curves and jumps)
    assert 0 < mixed < curved < 1000 and worst < 1e-10
    assert 0 < pruned < 1000
    print(f"{pruned} pruned envelopes retained every slope jump and curved interval")
    print(f"1000 envelopes, {mixed} with jumps and curvature, {points} points, max error {worst:.3g} m")


def combined_rows(rows, x, limit):
    """Bound F(x) by limit using linear inequalities and at most one cone."""
    base, jumps, curves = envelope(rows)
    constraints = []
    margin = limit - base
    if jumps:
        t, j = np.asarray(jumps).T
        hinge = cp.Variable(len(t), nonneg=True)
        constraints.append(hinge >= x - t)
        margin -= j @ hinge
    if curves:
        a, h, mu = np.asarray(curves).T
        u = cp.Variable(len(a))
        v = cp.Variable(len(a), nonneg=True)
        constraints.append(u + v >= x - a)
        margin -= (mu * h) @ v
        # (margin, 1, sqrt(mu)*u) in the rotated cone.
        tail = cp.multiply(np.sqrt(2 * mu), u)
        constraints.append(cp.SOC(margin + 1, cp.hstack([margin - 1, tail])))
    else:
        constraints.append(margin >= 0)
    return constraints


def separate_rows(rows, x, limit):
    """Keep every original corner, without pruning."""
    constraints = []
    for t0, t1, c in rows:
        a, b = limit - t0, limit - t1 - x
        aux = cp.Variable()
        constraints += [aux >= c - a - b, cp.SOC(a + b, cp.hstack([a - b, aux]))]
    return constraints


def check_programs(rng):
    """Compare a common affine plan and fixed gap on each synthetic horizon."""
    worst = violation = 0.
    counts = np.zeros(2, dtype=int)
    gap = .8
    for k in range(24):
        n = 1 + k % 5
        weights = 2.**(np.arange(n) / n)
        # Each stage has one arc. The last entry is the terminal witness.
        coeff = rng.uniform(-2., 2., (n + 1, 4, 3))
        coeff[:, :, 2] = rng.uniform(.1, 4., (n + 1, 4)) * (rng.random((n + 1, 4)) > .25)
        if k % 6 == 0:
            coeff[0, :, 2] = 0.
        shift, slope, offset, gain = rng.uniform(-1., 1., (4, n + 1))
        offset += .5 + 1.6 * (k % 3)
        offset[-1] = 8.  # A uniformly feasible terminal row.
        values = []
        for formulation in (separate_rows, combined_rows):
            plan = cp.Variable()
            slack = cp.Variable(n, nonneg=True)
            constraints = [plan >= -1, plan <= 1]
            for i, data in enumerate(coeff):
                x = shift[i] + slope[i] * plan
                limit = offset[i] + gain[i] * plan - gap
                constraints += formulation(data, x, limit + (slack[i] if i < n else 0.))
            prob = cp.Problem(cp.Minimize(weights @ slack), constraints)
            num = len(prob.get_problem_data("CLARABEL")[0]["dims"].soc)
            if formulation is separate_rows:
                assert num == 4 * (n + 1)
            else:
                assert num <= n + 1
            values.append(prob.solve(solver="CLARABEL", tol_gap_abs=1e-9,
                                     tol_gap_rel=1e-9, tol_feas=1e-9))
            assert prob.status == cp.OPTIMAL
            # Test every returned plan against the four unmerged peaks.
            for i, data in enumerate(coeff):
                x = shift[i] + slope[i] * plan.value
                allowed = offset[i] + gain[i] * plan.value - gap
                violation = max(violation, peak(data, x) - allowed -
                                (slack.value[i] if i < n else 0.))
        counts[int(values[0] > 1e-7)] += 1
        worst = max(worst, abs(values[1] - values[0]))
    assert counts.min() and max(worst, violation) < 1e-7
    print(f"24 paired SOCPs, {counts[0]} zero and {counts[1]} positive values, "
          f"max difference {worst:.3g} m, max row violation {violation:.3g} m")


def check_clearance(rng):
    """Drop the first slack and append a zero-slack segment."""
    for n in range(1, 21):
        q = 2.**(-1 / n)
        weights = q**(-np.arange(n))
        slack = rng.random((100, n))
        d, eps = 1., .25
        value = slack @ weights
        shifted = slack[:, 1:] @ weights[:-1]
        h = d - eps - value
        next_h = d - eps - shifted
        np.testing.assert_allclose(next_h, q * h + (1 - q) * (d - eps) + q * slack[:, 0],
                                   atol=2e-14)
        # Boundary of the certified sublevel, including nonzero first slacks.
        boundary = slack * ((d - eps) / value[:, None])
        assert np.all(d - boundary[:, 0] >= eps - 1e-14)
        assert np.all(boundary[:, 1:] @ weights[:-1] <= d - eps)
    print("2000 weighted shifts and 2000 boundary checks, including N=1")


if __name__ == "__main__":
    generator = np.random.default_rng(192)
    check_identity(generator)
    check_entrance(generator)
    check_envelopes(generator)
    check_programs(generator)
    check_clearance(generator)
