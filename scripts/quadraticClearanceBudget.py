"""Offline exact-arithmetic budget for one smooth hold (requires SymPy).

Each label supplies (H_a, H_b, M2) in m, m, m/s^2, with the same unit
witness at both endpoints and a valid acceleration bound on the whole hold.
Split velocity resets before calling. Supply rational bounds, including any
numerical integration error. Decimal strings preserve their decimal value.
A restricted interval uses normalized times on the ORIGINAL hold.
"""
from itertools import combinations

from sympy import Rational, simplify, sqrt


def _crossings(coefficients):
    a, b, c = coefficients
    if a == 0:
        return [] if b == 0 else [-c / b]
    discriminant = b*b - 4*a*c
    if discriminant < 0:
        return []
    radical = sqrt(discriminant)
    return [(-b - radical)/(2*a), (-b + radical)/(2*a)]


def _value(poly, x):
    a, b, c = poly
    return (a*x + b)*x + c


def _area(poly, start, end):
    # Integral of a quadratic using its midpoint value and exact curvature.
    width = end - start
    return width * (_value(poly, (start + end)/2) + poly[0]*width**2/12)


def hold_budget(labels, duration, design_distance, interval=(0, 1)):
    """Return exact common and per-label m*s and the worst lower bound in m.

    To condition, pass only surviving labels in ancestry order. To assemble
    a plan, sum common areas and each persistent label's areas over holds.
    Compare the common sum and max(label history + label sum) to their caps.
    """
    h, design = map(Rational, (duration, design_distance))
    start, end = map(Rational, interval)
    if h <= 0 or design <= 0 or not 0 <= start <= end <= 1:
        raise ValueError("Expected positive duration and design distance and a subinterval of [0,1].")
    zero = (Rational(0),)*3
    deficits = [zero]
    maxima = []
    for first, last, acceleration in labels:
        first, last, acceleration = map(Rational, (first, last, acceleration))
        if acceleration < 0:
            raise ValueError("A second derivative magnitude bound must be nonnegative.")
        curvature = acceleration*h*h/2
        poly = (-curvature, first - last + curvature, design - first)
        deficits.append(poly)
        candidates = [start, end]
        if curvature:
            candidates.append(min(end, max(start, poly[1]/(2*curvature))))
        maxima.append(max(_value(poly, x) for x in candidates))
    if not maxima:
        raise ValueError("At least one compatible label is required.")

    knots = {start, end}
    for left, right in combinations(set(deficits), 2):
        difference = tuple(l-r for l, r in zip(left, right))
        knots.update(x for x in _crossings(difference) if start < x < end)

    common = Rational(0)
    per_label = [Rational(0)] * len(maxima)
    knots = sorted(knots)
    for lo, hi in zip(knots, knots[1:]):
        mid = (lo + hi)/2
        values = [_value(poly, mid) for poly in deficits]
        winner = max(range(len(values)), key=values.__getitem__)
        common += _area(deficits[winner], lo, hi)
        for index, poly in enumerate(deficits[1:]):
            if values[index+1] > 0:
                per_label[index] += _area(poly, lo, hi)
    return simplify(h*common), tuple(simplify(h*x) for x in per_label), design-max(maxima)
