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

    def test_deletion_and_both_invariant_levels(self):
        rng = np.random.default_rng(20261219)
        maximum, required = 20, .1
        offset = maximum*required
        gaps = rng.uniform(-.1, .3, (10000, maximum))
        gaps[:3000] = abs(gaps[:3000])
        gaps[:1000] += required
        gaps[3000, 0] = 0.
        gaps[3000, 1:] = required
        shortfalls = np.maximum(0., required-gaps)
        scores = np.zeros((len(gaps), maximum+1))
        for i in range(maximum):
            active = shortfalls[:, i:]
            scores[:, i] = (maximum-i)*active.max(axis=1) + offset*(active.max(axis=1) >= required)
            np.testing.assert_array_equal(scores[:, i] == 0, gaps[:, i:].min(axis=1) >= required)
            np.testing.assert_array_equal(scores[:, i] < offset, gaps[:, i:].min(axis=1) > 0)
        peaks = np.maximum.accumulate(shortfalls[:, ::-1], axis=1)[:, ::-1]
        self.assertTrue(np.all(np.diff(scores, axis=1) + peaks <= 1e-12))
        self.assertTrue(np.all(scores[:, 1:] <= (1-1/(2*maximum))*scores[:, :-1]+1e-12))

    def test_nodes_do_not_certify_intersample_separation(self):
        # An exact scalar projection can cross zero twice in one hold.
        def gap(s):
            return .03 - .16*s*(1-s)
        self.assertGreaterEqual(min(gap(0), gap(1)), .02)
        self.assertLess(gap(.5), 0)


if __name__ == "__main__":
    unittest.main()
