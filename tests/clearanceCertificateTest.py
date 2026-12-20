"""Independent algebra checks for the control-node PCBF."""

import unittest

import numpy as np


class ClearanceCertificateTest(unittest.TestCase):
    def test_common_position_yaw_row_covers_every_corner(self):
        rng = np.random.default_rng(20261219)
        count = 10000
        # One disk and one interval drive position and yaw in a fixed direction.
        position, turn = rng.normal(size=(2, count, 3))
        errors = rng.uniform(-1, 1, size=(count, 3))
        errors[:, :2] /= np.maximum(1, np.linalg.norm(errors[:, :2], axis=1))[:, None]
        center, slope = rng.normal(size=(2, count))
        yaw = center + (turn*errors).sum(axis=1)
        # Test a valid affine majorant from a Taylor remainder. The MATLAB
        # verifier maximizes the intercept exactly over its yaw interval.
        corners = np.array([2+1j, -2+1j, -2-1j, 2-1j]) + .25
        rotated = np.exp(1j*center[:, None])*corners
        radius = np.hypot(turn[:, 0], turn[:, 1]) + abs(turn[:, 2])
        upper = (rotated.real + abs(-rotated.imag-slope[:, None])*radius[:, None]
                 + .5*abs(corners)*radius[:, None]**2)
        adverse = position + slope[:, None]*turn
        support = np.hypot(adverse[:, 0], adverse[:, 1]) + abs(adverse[:, 2])
        projected = (np.exp(1j*yaw[:, None])*corners).real.max(axis=1)
        actual = projected + (position*errors).sum(axis=1)
        self.assertTrue(np.all(actual <= upper.max(axis=1) + support + 1e-12))

    def test_tightened_slacks_shift_with_hard_terminal_clearance(self):
        rng = np.random.default_rng(20261219)
        n, required = 20, .1
        delta = required/n
        gaps = rng.uniform(-.1, .3, (10000, n+1))
        gaps[:, -1] = rng.uniform(required, 2*required, len(gaps))
        gaps[:3000] = abs(gaps[:3000])
        gaps[:1000] += 2*required
        gaps[3000, 0] = 0.
        for i in range(n):
            active = gaps[:, i:]
            slacks = np.maximum(0., required+np.arange(n-i+1)*delta-active)
            value = slacks.sum(axis=1)
            suffix = np.maximum(0., required+np.arange(n-i)*delta-active[:, 1:])
            drop = slacks[:, 0]+np.minimum(slacks[:, 1:], delta).sum(axis=1)
            np.testing.assert_allclose(value-suffix.sum(axis=1), drop, atol=1e-12)
            self.assertTrue(np.all(drop+1e-12 >= np.minimum(value, delta)))
            self.assertTrue(np.all(active[value == 0] >= required))
            self.assertTrue(np.all(active[value < required] > 0))
        self.assertTrue(np.all(suffix == 0))

    def test_nodes_do_not_certify_intersample_separation(self):
        # An exact scalar projection can cross zero twice in one hold.
        def gap(s):
            return .03 - .16*s*(1-s)
        self.assertGreaterEqual(min(gap(0), gap(1)), .02)
        self.assertLess(gap(.5), 0)


if __name__ == "__main__":
    unittest.main()
