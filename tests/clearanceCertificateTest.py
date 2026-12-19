"""Independent algebra check of the four-node certificate. No plant simulation."""

from itertools import product
import unittest

import numpy as np


NODES = np.array([0., .25, .75, 1.])
WEIGHTS = np.array([1., 3., 3., 1.]) / 8
FACES = WEIGHTS * np.array(list(product((0, 1), repeat=4)))


def check_bounds(seed=20261219):
    """Report the largest signed violations and the area identity error."""
    rng = np.random.default_rng(seed)
    grid = np.linspace(0, 1, 401)
    # Use exact linear interpolation of the four basis vectors as an oracle.
    chords = np.array([np.interp(grid, NODES, row) for row in np.eye(4)])
    tangency = np.array([0., .5, 1.])
    excess = ((grid - tangency[:, None])**2).min(axis=0)
    errors = np.zeros(5)
    for _ in range(40):
        # One disk and one interval share their columns at both knots.
        r = rng.normal(size=(250, 2, 3))
        ego, target = rng.uniform(-1, 1, size=(2, 250, 2, 4))
        nominal = rng.uniform(-6, 1, size=(250, 2))
        c = rng.uniform(0, 1, size=(250, 1))
        c[::10] = 0
        r[::5, 1] = -r[::5, 0]

        def deficit(s):
            def blend(pair):
                return (1-s[:, None])*pair[:, :1] + s[:, None]*pair[:, 1:]
            adverse = blend(r)
            support = np.hypot(adverse[..., 0], adverse[..., 1]) + abs(adverse[..., 2])
            return (nominal[:, :1]*(1-s) + nominal[:, 1:]*s + support
                    + blend(ego).max(axis=2) + blend(target).max(axis=2))

        nodes = deficit(NODES) + c*np.minimum(.25, np.minimum(NODES, 1-NODES))
        shortfalls = nodes.clip(min=0)
        envelope = shortfalls @ chords
        old = (deficit(NODES[[0, -1]]) + c/4).clip(min=0)
        old_envelope = old[:, :1]*(1-grid) + old[:, 1:]*grid
        curve = deficit(grid) + c*grid*(1-grid)
        sharp = nodes @ chords - c*excess
        areas = (nodes @ FACES.T).max(axis=1)
        errors = np.maximum(errors, [
            (curve.clip(min=0) - sharp.clip(min=0)).max(),
            (sharp.clip(min=0) - envelope).max(),
            (envelope - old_envelope).max(),
            (curve - sharp).max(),
            np.abs(areas - shortfalls @ WEIGHTS).max(),
        ])
    return errors


class ClearanceCertificateTest(unittest.TestCase):
    def test_opposite_endpoint_errors(self):
        h, acceleration, required = .2, 8., .02
        c = acceleration*h**2/2
        old = .15 - .12 - c/4
        gap = .15 - .12*abs(1-2*NODES) - c*np.minimum(.25, np.minimum(NODES, 1-NODES))
        np.testing.assert_allclose(gap, [.03, .05, .05, .03], atol=1e-14, rtol=0)
        shortfall = (required-gap).clip(min=0)
        self.assertAlmostEqual(old, -.01)
        self.assertAlmostEqual(h*max(0, required-old), .006)
        self.assertEqual(shortfall.max(), 0.)
        self.assertEqual(h*(shortfall @ WEIGHTS), 0.)

    def test_joint_envelope_and_epigraph(self):
        error = check_bounds()
        print("Max violations (coverage, LP, endpoint, raw deficit, area)", error)
        self.assertTrue(np.all(error <= 1e-12))


if __name__ == "__main__":
    unittest.main()
