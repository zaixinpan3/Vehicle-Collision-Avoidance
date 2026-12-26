"""Behavior tests for persistent single-camera target identity selection."""
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src' / 'perception'))
import yolo_lidar_target_position as perception


class YoloLidarAssociationTest(unittest.TestCase):
    @staticmethod
    def car(x, confidence=.8, camera='front'):
        return perception.Detection(camera, (x, 0., x+20., 20.), confidence, 2, 'car')

    def testHigherConfidenceDistractorDoesNotReplaceOverlappingTarget(self):
        selector = perception.PersistentTargetSelector()
        first = self.car(0.)
        self.assertEqual(selector.select([first, self.car(50., .7)], 0.), [first])
        continued = self.car(1., .4)
        self.assertEqual(selector.select([self.car(50., .99), continued], .02), [continued])

    def testExpiredTrackNeverSilentlyReacquiresTheSameOrAnotherBox(self):
        selector = perception.PersistentTargetSelector(maximum_gap=.5)
        selector.select([self.car(0.)], 0.)
        self.assertEqual(selector.select([self.car(0.)], .6), [])
        self.assertEqual(selector.select([self.car(80., .99)], .7), [])
        self.assertEqual(selector.select([self.car(0.)], .8), [])

    def testBoxesFromAnotherCameraCannotMatchTheTrack(self):
        selector = perception.PersistentTargetSelector()
        selector.select([self.car(0.)], 0.)
        self.assertEqual(selector.select([self.car(0., camera='rear')], .02), [])


if __name__ == '__main__':
    unittest.main()
