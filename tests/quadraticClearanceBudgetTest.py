"""Run with python -m unittest discover -s tests -p quadraticClearanceBudgetTest.py."""
from pathlib import Path
import sys
import unittest

from sympy import Rational, simplify, sqrt

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src" / "certificates"))
from quadraticClearanceBudget import certificate_integral, hold_budget


class QuadraticBudgetTest(unittest.TestCase):
    def test_stored_witness_switches_then_label_switches_on_original_clock(self):
        rows = [(1, 0, 0, 1, -1, 2, 1, -2), (.5, 0, 0, .5)]
        self.assertEqual(certificate_integral(rows), Rational(5, 8))
        self.assertEqual(certificate_integral(rows, (0, '.37'))
                         + certificate_integral(rows, ('.37', 1)), Rational(5, 8))
        self.assertEqual(certificate_integral([(0, 4, -4, .75)]), Rational(7, 12))
        self.assertEqual(certificate_integral([(0.1, 0, 0, 1)]), Rational(0.1))

    def test_label_switch_precedes_integration(self):
        labels = [(0, 2, 0), (2, 0, 0)]
        self.assertEqual(hold_budget(labels, 1, 1), (Rational(1, 2), (Rational(1, 4),)*2, 0))

    def test_two_interior_crossings_with_no_zero_deficit_segment(self):
        area, labels, minimum = hold_budget([('.5', '.5', 0), (1, 1, 8)], 1, 1)
        self.assertEqual(simplify(area-Rational(1, 2)-sqrt(2)/6), 0)
        self.assertEqual(labels, (Rational(1, 2), Rational(2, 3)))
        self.assertEqual(minimum, 0)

    def test_positive_mid_hold_deficit_with_clear_endpoints(self):
        self.assertEqual(hold_budget([(1, 1, 8)], 1, 1), (Rational(2, 3), (Rational(2, 3),), 0))

    def test_original_clock_survives_restriction(self):
        labels = [('0.5', '1.5', 16), ('1.2', '0.8', 9), ('0.5', '1.5', 16)]
        full, areas, _ = hold_budget(labels, '.1', 1)
        used, past, _ = hold_budget(labels, '.1', 1, (0, '.37'))
        left, future, _ = hold_budget(labels, '.1', 1, ('.37', 1))
        self.assertEqual(simplify(full-used-left), 0)
        self.assertTrue(all(simplify(a-b-c) == 0 for a,b,c in zip(areas,past,future)))
        survivor, _, _ = hold_budget(labels[:1], '.1', 1, ('.37', 1))
        self.assertLessEqual(survivor, left)

    def test_tangent_at_design_distance_costs_zero(self):
        self.assertEqual(hold_budget([(2, 2, 8), (1, 1, 0)], 1, 1), (0, (0, 0), 1))

    def test_example_rectangle_dominates_integrated_slack(self):
        area, _, lower = hold_budget([('.5', '1.5', 16)], '.1', 1)
        self.assertAlmostEqual(float(area), .01319, places=5)
        self.assertEqual(lower, Rational(1, 2))

    def test_overlapping_peaks_preserve_duplicate_labels_and_permutation(self):
        labels = [('.5', '2.5', 8), ('.5', '.5', 0), ('2.5', '.5', 8), (2, 2, 0)]
        labels.append(labels[0])
        common, individual, minimum = hold_budget(labels, 1, 1)
        self.assertEqual((common, minimum), (Rational(2, 3), Rational(1, 4)))
        self.assertEqual(individual[0], individual[-1])
        self.assertEqual(individual[3], 0)
        self.assertEqual(hold_budget(labels[::-1], 1, 1), (common, individual[::-1], minimum))

    def test_instantaneous_restriction_preserves_clearance_with_zero_area(self):
        result = hold_budget([(1, 1, 8), (3, 3, 1)], 1, 1, ('.5', '.5'))
        self.assertEqual(result, (0, (0, 0), 0))
