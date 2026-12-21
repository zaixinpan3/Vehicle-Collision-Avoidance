"""Independent algebra checks for the interval PCBF."""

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

    def test_inherited_profiles_recover_under_full_length_replanning(self):
        rng = np.random.default_rng(20261221)
        n, required = 20, .1
        errors = np.maximum(0, required-rng.uniform(-.1, .3, (10000, n)))
        errors[:1000] = 0
        errors[1000:2000, 4:] = 0

        def profile(e):
            return np.maximum.accumulate(e[:, ::-1], axis=1)[:, ::-1]

        initial = profile(errors)
        deadline = np.count_nonzero(initial, axis=1)
        realized = np.zeros(len(errors))
        for k in range(n):
            before = profile(errors)
            realized += errors[:, 0]
            caps = np.column_stack((before[:, 1:], np.zeros(len(errors))))
            errors = caps*rng.random(caps.shape)
            after = profile(errors)
            self.assertTrue(np.all(after <= caps))
            self.assertTrue(np.all(after.sum(1)+before[:, 0] <= before.sum(1)+1e-12))
            self.assertTrue(np.all(after.sum(1) <= (1-1/n)*before.sum(1)+1e-12))
            self.assertTrue(np.all(after[deadline <= k+1] == 0))
        self.assertTrue(np.all(realized <= initial.sum(1)+1e-12))

    def test_lower_peak_and_sum_cannot_replace_componentwise_caps(self):
        caps = np.array([.2, 0., 0.])
        proposal = np.array([.09, .09, 0.])
        self.assertLess(proposal.sum(), caps.sum())
        self.assertLess(proposal.max(), caps.max())
        self.assertFalse(np.all(proposal <= caps))

    def test_nodes_do_not_certify_intersample_separation(self):
        # An exact scalar projection can cross zero twice in one hold.
        def gap(s):
            return .03 - .16*s*(1-s)
        self.assertGreaterEqual(min(gap(0), gap(1)), .02)
        self.assertLess(gap(.5), 0)


if __name__ == "__main__":
    unittest.main()
