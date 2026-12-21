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

    def test_full_length_replacements_preserve_the_admission_ramp(self):
        rng = np.random.default_rng(20261221)
        n = 20
        node = np.column_stack((np.arange(n), np.arange(1, n+1))).ravel()
        initial = rng.uniform(0, .08, (1000, 1))
        cap = initial
        fraction = np.linspace(0, 1, 51)
        for k in range(n):
            m = n-k
            w = np.maximum(0, m-node)/m
            deficits = cap*w*rng.random((len(cap), len(node)))
            active = w > 0
            score = (deficits[:, active]/w[active]).max(axis=1, keepdims=True)
            chord = deficits[:, :1]*(1-fraction)+deficits[:, 1:2]*fraction
            self.assertTrue(np.all(chord <= initial*(n-k-fraction)/n+1e-14))
            self.assertTrue(np.all(deficits[:, ~active] == 0))
            if m == 1:
                self.assertTrue(np.all(deficits[:, 1:] == 0))
                break
            shifted = np.maximum(0, m-1-node[:-2])/(m-1)
            positive = shifted > 0
            cap = (deficits[:, 2:][:, positive]/shifted[positive]).max(axis=1, keepdims=True)
            self.assertTrue(np.all(cap <= score*(m-1)/m+1e-14))

    def test_equal_peaks_at_different_nodes_have_different_costs(self):
        weights = np.array([1., 2/3, 1/3])
        scores = (.02*np.eye(3)/weights).max(axis=1)
        np.testing.assert_allclose(scores, [.02, .03, .06])

    def test_nodes_do_not_certify_intersample_separation(self):
        # An exact scalar projection can cross zero twice in one hold.
        def gap(s):
            return .03 - .16*s*(1-s)
        self.assertGreaterEqual(min(gap(0), gap(1)), .02)
        self.assertLess(gap(.5), 0)


if __name__ == "__main__":
    unittest.main()
