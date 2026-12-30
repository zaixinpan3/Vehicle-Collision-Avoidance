"""Check signed corner cones and screen one candidate at straight trim.

Distances are in metres. The synthetic cone rows isolate priority and
projection loss. The necessary trim check cannot verify a terminal set.
"""

import clarabel
import numpy as np
from scipy.linalg import solve_continuous_lyapunov
from scipy.optimize import linprog
from scipy.sparse import csc_matrix


def peaks(ends, curvature):
    """Maximize the chord quadratic at endpoints and any interior vertex."""
    u, v = ends.T
    t = np.zeros_like(u)
    np.divide(curvature + v - u, 2 * curvature, out=t, where=curvature > 0)
    t = np.clip(t, 0, 1)
    return np.maximum(np.maximum(u, v), u + t * (v - u + curvature * (1 - t)))


def reference(weights, slopes, intercepts):
    # Each corner's two endpoints have the same plan slope, so its peak
    # is affine in the scalar plan. The last four rows have no slack.
    n = len(weights)
    slack = np.repeat(np.vstack((np.eye(n), np.zeros(n))), 4, axis=0)
    primary = linprog(np.r_[0, weights], np.column_stack((slopes, -slack)),
                      -intercepts, bounds=[(-1, 1)] + [(0, None)] * n)
    assert primary.success
    if primary.fun > 1e-9:
        return primary.fun, 0.0
    secondary = linprog([0, -1], np.column_stack((slopes, np.ones_like(slopes))),
                        -intercepts, bounds=[(-1, 1), (0, None)])
    assert secondary.success
    return 0.0, -secondary.fun


def signed(weights, slopes, ends, curvature, stages=None, full=None, stats=None):
    # Coordinates are the plan, common gap, stage slacks and cone auxiliaries.
    n = len(weights)
    count = len(slopes)
    if stages is None:
        stages = np.arange(count) // 4
    if slopes.ndim == 1:
        slopes = np.repeat(slopes[:, None], 2, axis=1)
    size = 2 + n + count
    unit = np.eye(size)
    plan, gap = unit[:2]
    # The cone bounds |omega|. Only the gap and stage slacks need signs.
    linear = [plan, -plan, -gap, *(-unit[2:2 + n])]
    rhs = [1., 1.] + [0.] * (n + 1)
    soc, offsets = [], []
    for i, ((u, v), c, slope) in enumerate(zip(ends, curvature, slopes)):
        row = -gap
        if stages[i] < n:
            row = row + unit[2 + stages[i]]
        left, right = row - slope[:, None] * plan
        aux = unit[2 + n + i]
        # The solver uses A x + s = b. The SOC slack is (x+y, x-y, omega).
        linear.append(-left - right - aux)
        rhs.append(-c - u - v)
        soc.extend((-left - right, right - left, -aux))
        offsets.extend((-u - v, v - u, 0.))
    cones = [clarabel.NonnegativeConeT(len(rhs))]
    cones.extend(clarabel.SecondOrderConeT(3) for _ in range(count))
    settings = clarabel.DefaultSettings()
    settings.verbose = False
    settings.tol_gap_abs = settings.tol_gap_rel = settings.tol_feas = 1e-10
    result = clarabel.DefaultSolver(
        csc_matrix((size, size)), np.r_[0., -0.5, weights, np.zeros(count)],
        csc_matrix(np.vstack(linear + soc)), np.array(rhs + offsets), cones, settings
    ).solve()
    if result.status == clarabel.SolverStatus.AlmostSolved:
        assert stats is not None
        stats["approx"] += 1
        residual = max(result.r_prim, result.r_dual, abs(result.obj_val_dual - result.obj_val))
        assert residual < 1e-7
    else:
        assert result.status == clarabel.SolverStatus.Solved, result.status
    x = np.array(result.x)
    if full is not None:
        all_ends, all_slopes, all_curve = full
        actual = (all_ends + all_slopes * x[0]).reshape(-1, 2)
        worst = peaks(actual, all_curve.ravel()).reshape(n + 1, 4).max(axis=1)
        violation = max(worst + x[1] - np.r_[x[2:2 + n], 0.])
        assert violation < 1e-7
        stats["violation"] = max(stats["violation"], violation)
    return np.array([result.obj_val, weights @ x[2:2 + n], x[1]])


def check_priorities(rng):
    max_error = 0.
    regimes = np.zeros(3, dtype=int)
    for trial in range(320):
        n = 1 + trial % 8
        weights = 2. ** (np.arange(n) / n)
        count = 4 * (n + 1)
        slopes = rng.uniform(-1, 1, count)
        curvature = rng.uniform(0, 1, count)
        curvature[::5] = 0.
        ends = rng.uniform(-1, 0.2, (count, 2))
        ends[:-4] -= (trial // 8 % 4) * 0.2
        ends[-4:] -= 0.6  # Feasible terminal witness at plan zero.
        if trial % 10 == 0:
            slopes[-1] = curvature[-1] = 0.
            ends[-1] = 0.  # Terminal contact forces gap zero.
        reduction = rng.uniform(0, 0.5, 4)
        results = []
        for model in (0, 1):
            data = ends.copy()
            data[:4, 1] -= model * reduction
            h, d = reference(weights, slopes, peaks(data, curvature))
            regimes[0 if h > 0 else 1 if d == 0 else 2] += 1
            actual = signed(weights, slopes, data, curvature)
            max_error = max(max_error, np.max(abs(actual - [h - d / 2, h, d])))
            results.append(actual)
        loss = (results[0] - results[1]) * [1, 1, -1]
        assert np.all(loss >= -1e-7) and np.all(loss <= max(reduction) + 1e-7)
    assert max_error < 1e-7 and np.all(regimes)
    print(f"640 SOCPs, positive/zero/negative counts {regimes}, max error {max_error:.3g} m")


def scalar_reference(weights, ends, slopes, curve):
    """Minimize over the scalar plan using all four original peak rows."""
    def cost(plan):
        endpoints = (ends + plan * slopes).reshape(-1, 2)
        maximum = peaks(endpoints, curve.ravel()).reshape(-1, 4).max(axis=1)
        assert maximum[-1] <= 0  # The terminal rows have a uniform reserve.
        return weights @ np.maximum(maximum[:-1], 0) + min(0, maximum.max()) / 2

    # Partial minimization of the convex program gives a convex value
    # on [-1, 1]. Check the boundaries as well as the final bracket.
    lo, hi = -1., 1.
    for _ in range(90):
        left, right = (2 * lo + hi) / 3, (lo + 2 * hi) / 3
        if cost(left) <= cost(right):
            hi = right
        else:
            lo = left
    return min(cost(-1.), cost(1.), cost((lo + hi) / 2))


def check_reductions(rng):
    from verifyCornerSupport import prune, symmetric_rows

    error = 0.
    stats = dict(approx=0, violation=0., oracle=0.)
    for run in range(80):
        n = 1 + run % 10
        weights = 2. ** (np.arange(n) / n)
        # Testing the coordinate vectors is equivalent to the full
        # nonnegative-sequence test. Increasing any predecessor tightens it.
        np.testing.assert_allclose(weights[:-1], weights[1:] * 2.**(-1 / n))
        ends, curve, mask = symmetric_rows(rng, n + 3)
        ends, curve, mask = (v[:n + 1] for v in (ends, curve, mask))
        ends[0] = rng.uniform(0., 4., (4, 2))
        curve[0] = rng.uniform(0., 2., 4)
        mask[0] = prune(ends[0], curve[0])
        assert mask.sum() <= 2 * n + 4
        stages = np.broadcast_to(np.arange(n + 1)[:, None], mask.shape)
        # Both affine endpoint maps are shared within each arc. The maps
        # at the two endpoints may have different decision coefficients.
        slopes = rng.uniform(-1., 1., (n + 1, 1, 2)) + np.zeros_like(ends)
        ends -= 2. + 6. * (run % 3)
        ends[-1] -= 3. + np.max(ends[-1]) + np.max(curve[-1]) / 4
        values = [signed(weights, slopes[m], ends[m], curve[m], stages[m],
                         (ends, slopes, curve), stats)
                  for m in (np.ones_like(mask), mask)]
        ref = scalar_reference(weights, ends, slopes, curve)
        stats["oracle"] = max(stats["oracle"], *(abs(value[0] - ref) for value in values))
        error = max(error, np.max(abs(values[0] - values[1])))
    assert max(error, stats["oracle"]) < 1e-7
    print(f"80 full/reduced SOCP pairs, max value/slack/gap difference {error:.3g} m, "
          f"scalar reference error {stats['oracle']:.3g} m, "
          f"{stats['approx']} AlmostSolved, full row violation {stats['violation']:.3g} m")


def check_peaks(rng):
    from verifyCornerSupport import arc_nonnegative

    count = 300_000
    ends = rng.uniform(-2, 2, (count, 2))
    curvature = rng.uniform(-4, 4, count)
    curvature[::4] = 0.
    peak = peaks(ends, curvature)
    threshold = peak + rng.choice([-1., 1.], count) * rng.uniform(1e-5, 1, count)
    x, y = threshold - ends.T
    cone = np.hypot(x - y, np.maximum(0, curvature - x - y)) <= x + y
    criterion = arc_nonnegative(x, y, curvature)
    np.testing.assert_array_equal(criterion, peak <= threshold)
    np.testing.assert_array_equal(criterion, cone)
    print(f"{count} signed curvature comparisons of criterion, peak and cone, no mismatches")


def screen_longitudinal_trim():
    """Necessary ratio radius at a matched straight trim, in SI units.

    The paper reading guide derives the bound. This candidate combines
    nominal MnCAV mass, simulation sensor and load settings, the radar
    metric from verifyInnovationTube.m and an illustrative turning domain.
    """
    mass_kg = 2273.
    speed_mps, radius_m = 15., 50.
    gravity_mps2 = 9.81
    authority_mps2 = .85 * gravity_mps2
    drag_per_s = 1.225 * .30 * 2.2 * speed_mps / mass_kg
    drag_per_s += gravity_mps2 * .01 / .5 / np.cosh(speed_mps / .5)**2
    alpha_per_s = 2.
    radar_m, imu_mps2, gyro_radps = .04, .03, .0015
    max_range_m, relative_speed_mps = 50., 4.
    acceleration_mps2 = speed_mps**2 / radius_m
    jerk_mps3 = speed_mps**3 / radius_m**2
    limits = np.array([max_range_m, relative_speed_mps, acceleration_mps2])
    box = gyro_radps * limits + [0., imu_mps2, jerk_mps3]
    metric = np.array([[64., -16., 4.], [-16., 8., -3.], [4., -3., 1.5]]) / 256
    chain = np.diag([1., 1.], 1)
    dissipation = (np.diag([1., 0., 0.]) - chain.T @ metric
                   - metric @ chain - alpha_per_s * metric)
    np.linalg.cholesky(metric)
    np.linalg.cholesky(dissipation)
    process = metric @ np.linalg.solve(dissipation, metric)
    signs = np.diag([1., -1., 1.])
    assert np.all(signs @ process @ signs >= 0)
    supply = radar_m**2 + box @ abs(process) @ box
    injection = np.linalg.solve(metric, [1., 0., 0.])[:2]

    shifted = np.array([[0., 1.], [0., -drag_per_s]]) + alpha_per_s / 2 * np.eye(2)
    authority = np.array([0., authority_mps2])
    gram = solve_continuous_lyapunov(shifted, np.outer(authority, authority))
    np.linalg.cholesky(gram)
    q = np.linalg.inv(gram)
    qb = q @ authority
    assert np.allclose(shifted.T @ q + q @ shifted, np.outer(qb, qb))
    limit = np.sqrt(supply / alpha_per_s * (injection @ q @ injection))
    print(f"Trial supply {supply:.10f}, force-ratio radius lower bound {limit:.8f}, "
          f"physical upper bound 1.0")


if __name__ == "__main__":
    generator = np.random.default_rng(20261227)
    check_priorities(generator)
    check_peaks(generator)
    check_reductions(generator)
    screen_longitudinal_trim()
