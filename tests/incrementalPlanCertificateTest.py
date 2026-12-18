"""Behavior checks for rooted suffix dispatch and continuous Fiala perturbation bounds."""
from fractions import Fraction as Q
from pathlib import Path
from random import Random
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"scripts"))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src" / "certificates"))
from fialaHoldDeviation import Difference, VelocityBox, bound_hold
from longitudinalPlanCertificate import Cursor, JITTER_NS, PERIOD_NS, Proposal, Scene, admit, admit_prepared, prepare_maneuver, transfer
from runIncrementalCertificateStudy import plant_step


def numbers(*values):
    return tuple(map(Q, values))


def fiala(x, capacity, stiffness):
    if not capacity:
        return Q(0)
    q = min(1, stiffness*abs(x)/(3*capacity))
    return -((x>0)-(x<0))*capacity*(1-(1-q)**3)


class IncrementalPlanCertificateTest(unittest.TestCase):
    def setUp(self):
        self.scene = Scene(*numbers(2, ".1", 15, 4, 0, ".9"))
        self.commands = numbers(*["-.05"]*12)
        self.root = admit(self.scene, self.commands)
        self.region = VelocityBox(*numbers(7, 9, 2, "1.5"))
        self.entry = VelocityBox(*numbers("7.9", "8.1", ".02", ".01"))

    def dispatch(self, cursor, j, proposal=None, **kwargs):
        now = j*PERIOD_NS
        return cursor.dispatch(now, cursor.held, Q(j, 10), Q(2), self.scene.lead_at(Q(now, 10**9)),
                               proposal, **kwargs)

    def test_replacement_requires_parent_epoch_cut_and_ready_time(self):
        pattern = numbers("-.025") + self.commands[2:]
        changed = transfer(self.root, 1, pattern)
        self.assertEqual(changed.tubes[1], self.root.tubes[1])
        self.assertEqual(changed.suffix[1], self.root.suffix[1])
        other = transfer(admit(self.scene, self.commands), 1, pattern)
        for packet, expected in ((Proposal(0, changed, 10), pattern[0]),
                                 (Proposal(1, changed, 10), self.commands[1]),
                                 (Proposal(0, other, 10), self.commands[1]),
                                 (Proposal(0, changed, PERIOD_NS+1), self.commands[1])):
            cursor = Cursor(self.root, 0)
            self.dispatch(cursor, 0)
            self.assertEqual(self.dispatch(cursor, 1, packet), expected)
            self.assertEqual(self.dispatch(cursor, 2, packet), self.commands[2])

    def test_incompatible_observation_prefix_or_commit_fences_the_cursor(self):
        cases = [(0, Q("-.1"), 0, 2, 15), (0, 0, 3, 2, 15),
                 (0, 0, 0, 2, 19), (2*PERIOD_NS, 0, 0, 2, 15)]
        for args in cases:
            cursor = Cursor(self.root, 0)
            with self.assertRaises(ValueError):
                cursor.dispatch(*args)
            with self.assertRaises(ValueError):
                self.dispatch(cursor, 0)
        cursor = Cursor(self.root, 0)
        self.dispatch(cursor, 0)
        with self.assertRaises(ValueError):
            self.dispatch(cursor, 1, commit_clock=lambda: PERIOD_NS+JITTER_NS+1)
        self.assertEqual(cursor.next_index, 1)

    def test_prepared_maneuver_admission_checks_new_target_and_model_coverage(self):
        primitive = prepare_maneuver(self.scene, self.commands)
        other = Scene(*numbers(2, ".05", 20, 4, ".2", ".6"))
        self.assertEqual(admit_prepared(other, primitive).tubes, self.root.tubes)
        with self.assertRaisesRegex(ValueError, "contract"):
            admit_prepared(Scene(*numbers(2, ".1", 20, 4, 0, 1)), primitive)
        with self.assertRaisesRegex(ValueError, "terminal"):
            admit_prepared(Scene(*numbers(2, ".1", 1, 0, 0, ".9")), primitive)

    def test_positive_suffix_debits_and_unproved_replacements(self):
        scene = Scene(*numbers(1, 0, "5.82", 5, 0, ".9"))
        root = admit(scene, self.commands, Q(1))
        self.assertGreater(root.suffix[0], 0)
        self.assertEqual(root.suffix[1], 0)
        with self.assertRaisesRegex(ValueError, "budget"):
            admit(scene, self.commands)
        with self.assertRaisesRegex(ValueError, "terminal"):
            admit(Scene(*numbers(8, 0, 12, 0, 0, ".85")), self.commands)
        with self.assertRaisesRegex(ValueError, "slew"):
            transfer(root, 1, (Q(-1),)+self.commands[2:])

    def test_distinct_low_speed_branches_and_jitter_covered_by_transfer(self):
        scene = Scene(*numbers(".066", ".01", 10, ".1", "-.8", ".9"))
        root = admit(scene, numbers(*["-.08"]*18))
        changed = transfer(root, 0, numbers(*["0"]*18))
        different_reset = False
        for mu in (.55, .8, .9):
            for start in (.057, .066, .075):
                p = ref = 0.
                v = old_v = start
                prior_delay = 0.
                for j in range(18):
                    delay = .004 if j%2 == 0 else .001
                    dt = .05 + delay - prior_delay
                    prior_delay = delay
                    p, v = plant_step(p, v, 0., dt, mu)
                    ref, old_v = plant_step(ref, old_v, -.08, dt, mu)
                    different_reset |= (v == 0) != (old_v == 0)
                    self.assertTrue(changed.tubes[j+1].contains(Q(p), Q(v)))
                    self.assertLessEqual(abs(p-ref), float(root.margins[j]-changed.margins[j]))
        self.assertTrue(different_reset)

    def test_force_bound_across_saturation_and_signed_slip(self):
        rng = Random(20261209)
        C = Q(96000)
        for _ in range(500):
            x, y = [Q(rng.randrange(-500, 501), 1000) for _ in range(2)]
            D, E = [Q(rng.choice([0, 100, 2000, 5500])) for _ in range(2)]
            self.assertLessEqual(abs(fiala(x,D,C)-fiala(y,E,C)), C*abs(x-y)+abs(D-E))

    def test_steered_fiala_bound_near_full_brake_and_at_identity(self):
        def compare(old, new):
            return bound_hold(self.entry, self.region, numbers(*old), numbers(*new), Q(".05"), Q(".85"), Q(96000))
        self.assertEqual(compare((".01",-1), (".01",-1)), Difference())
        self.assertGreater(compare((".01",-1), (".011","-.999")).vertex(), 0)
        small = compare((0,"-.05"), (".001","-.06")).vertex()
        self.assertTrue(Q(".10") < small < Q(".11"))
        with self.assertRaisesRegex(ValueError, "residence"):
            bound_hold(self.region, self.region, numbers(0,0), numbers(".1",0), Q(".05"), Q(".85"), Q(96000))


if __name__ == "__main__":
    unittest.main()
