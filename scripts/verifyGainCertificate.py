"""Check the offline storage LMIs with synthetic, normalized coordinates.

Time is in seconds. State, input and readout coordinates are dimensionless.
The matrices test the algebra for a fixed input map and for paired vertices.
They are not a vehicle model or a feasibility test for the online controller.
"""
from itertools import product

import cvxpy as cp
import numpy as np
from scipy.linalg import block_diag


ALPHA, SUPPLY, TAU_CAP = .5, .25, .8
MU = 3.0  # Fixed readout multiplier in 1/s.
RESERVE = 1e-4


def check_gain(rng, paired):
    """Solve an affine SDP and re-evaluate the physical error equation."""
    n = 6 if paired else 8
    identity = np.eye(n)
    readout = identity[4:6].T * [.04, .025]
    corners = np.array(list(product((-1., 1.), repeat=2))) @ readout.T
    radar = np.vstack((.08 * np.eye(2), .03 * np.eye(2), np.zeros((n - 4, 2))))
    defect = .025 * rng.normal(size=(n, 3))
    drift = -identity.copy()
    drift[-2:, -2:] = np.diag([.2, .4])
    drift[-2:, 4:6] += .2 * np.eye(2)
    matrices = drift + .04 * rng.normal(size=(4, n, n))
    inputs = np.tile(identity[:, -2:], (len(matrices), 1, 1))
    if paired:
        inputs += .05 * rng.normal(size=inputs.shape)

    xi = cp.Variable((n, n), symmetric=True)
    y = cp.Variable((2, n))
    gamma, sigma = cp.Variable(), cp.Variable()
    lam = cp.Variable(defect.shape[1])
    supply = gamma * SUPPLY + sigma
    constraints = [xi >> RESERVE * identity, identity >> xi, lam >= RESERVE,
                   gamma >= RESERVE, gamma * TAU_CAP <= 1 - RESERVE,
                   supply <= ALPHA - RESERVE]
    for v in corners:
        noise = cp.bmat([[MU * xi, MU * v[:, None]],
                         [MU * v[None, :], cp.reshape(sigma - cp.sum(lam), (1, 1), order="C")]])
        constraints.append(noise >> RESERVE * np.eye(n + 1))
    for jx, ju in zip(matrices, inputs):
        u = ju @ y
        m = jx @ xi + u
        off = cp.hstack([radar, defect, u])
        size = radar.shape[1] + defect.shape[1]
        weights = cp.diag(cp.hstack([gamma, gamma, lam]))
        zeros = np.zeros((size, n))
        lower = cp.bmat([[weights, zeros], [zeros.T, MU * xi]])
        block = cp.bmat([[-m - m.T - ALPHA * xi, off], [off.T, lower]])
        constraints.append(block >> RESERVE * np.eye(block.shape[0]))
    problem = cp.Problem(cp.Minimize(supply + .002 * cp.trace(xi)), constraints)
    assert problem.is_dcp()
    problem.solve(solver="CLARABEL")
    assert problem.status == cp.OPTIMAL
    xi, y, lam = xi.value, y.value, lam.value
    gamma, sigma = float(gamma.value), float(sigma.value)
    p = np.linalg.solve(xi, identity)
    k = np.linalg.solve(xi, y.T).T
    assert gamma > 0 and gamma * TAU_CAP < 1 and np.min(lam) > 0
    assert sigma + gamma * SUPPLY < ALPHA
    assert np.linalg.norm(k @ readout) > 1e-6
    np.linalg.cholesky(xi)
    budget = np.max(np.sum((corners @ p) * corners, axis=1))
    assert lam.sum() + MU * budget <= sigma

    # Independently rebuild every vertex matrix from the recovered gain.
    blocks = []
    for jx, ju in zip(matrices, inputs):
        m = (jx + ju @ k) @ xi
        off = np.column_stack([radar, defect, ju @ k @ xi])
        lower = block_diag(gamma * np.eye(2), np.diag(lam), MU * xi)
        blocks.append(np.block([[-m - m.T - ALPHA * xi, off], [off.T, lower]]))
    margin = np.linalg.eigvalsh(blocks).min()
    assert margin > RESERVE / 2
    worst = 0.
    for _ in range(1000):
        w = rng.dirichlet(np.ones(len(matrices)))
        jx, ju = (np.tensordot(w, array, axes=1) for array in (matrices, inputs))
        e = rng.normal(size=n)
        noise = rng.uniform(-1, 1, 2) @ readout.T
        d, innovation = rng.uniform(-1, 1, len(lam)), rng.normal(size=2)
        de = jx @ e + ju @ k @ (e + noise) + defect @ d + radar @ innovation
        rate = e @ p @ (2 * de + ALPHA * e)
        power = innovation @ innovation
        cost = (lam * d) @ d + MU * noise @ p @ noise
        z = np.concatenate((p @ e, -innovation, -d, -p @ noise))
        form = z @ np.tensordot(w, blocks, axes=1) @ z
        residual = abs(form + rate - gamma * power - cost)
        worst = max(worst, residual / (1 + abs(form) + abs(rate)))
        assert rate + gamma * (SUPPLY - power) <= sigma + gamma * SUPPLY
    assert worst < 1e-11
    print(f"{n} states, 1000 mixtures, minimum block eigenvalue {margin:.3g}, "
          f"joint supply {sigma + gamma * SUPPLY:.6g}/s, max scaled residual {worst:.3g}")


if __name__ == "__main__":
    generator = np.random.default_rng(724)
    check_gain(generator, paired=True)
    check_gain(generator, paired=False)
