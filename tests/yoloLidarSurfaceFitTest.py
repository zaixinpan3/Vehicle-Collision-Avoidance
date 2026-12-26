"""Upper returns constrain the enclosing rectangle."""
from pathlib import Path
import math
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src" / "perception"))
from rectangle_pose_fit import fit_rectangle_pose


def rotation(heading):
    return np.array([[math.cos(heading), -math.sin(heading)],
                     [math.sin(heading), math.cos(heading)]])


def surface_cloud(center, heading, upper_repetitions=1):
    rear = np.column_stack([np.full(51, -2.5), np.linspace(-0.95, 0.95, 51)])
    side = np.column_stack([np.linspace(-2.5, 2.5, 81), np.full(81, -0.95)])
    faces = np.column_stack([np.vstack([rear, side]), np.full(132, 0.4)])
    # Dense asymmetric interior returns would bias an all-points edge fit.
    x, y = np.meshgrid(np.linspace(-2.0, 0.3, 17), np.linspace(-0.6, 0.1, 13))
    upper = np.column_stack([x.ravel(), y.ravel(), np.full(x.size, 1.4)])
    cloud = np.vstack([faces, np.tile(upper, (upper_repetitions, 1))])
    cloud[:, :2] = cloud[:, :2] @ rotation(heading).T + center
    return cloud


class YoloLidarSurfaceFitTest(unittest.TestCase):

    def testUpperReturnsStillConstrainContainment(self):
        rear = np.column_stack([np.full(61, 10.0), np.linspace(-0.95, 0.95, 61),
                                np.full(61, 0.4)])
        upper = np.column_stack([np.full(21, 15.4), np.linspace(-0.95, 0.95, 21),
                                 np.full(21, 1.4)])
        result, fit = fit_rectangle_pose(np.vstack([rear, upper]),
                                         np.array([12.5, 0.0, 0.0]), 5.0, 1.9, 0.0)
        # The inconsistent footprint cannot contain both ends: lower returns
        # also resist displacement through their own containment residuals.
        self.assertGreater(result[0], 12.55)
        self.assertLess(fit["maximum_containment_violation_m"], 0.35)
        self.assertLess(fit["objective"], fit["seed_objective"])


if __name__ == "__main__":
    unittest.main()
