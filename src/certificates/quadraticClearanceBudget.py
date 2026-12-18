"""Offline exact-arithmetic budget for one smooth hold (requires SymPy).

Each label supplies (H_a, H_b, M2) in m, m, m/s^2, with the same unit
witness at both endpoints and a valid acceleration bound on the whole hold.
Split velocity resets before calling. Supply rational bounds, including any
numerical integration error. Decimal strings preserve their decimal value.
A restricted interval uses normalized times on the ORIGINAL hold.
"""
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


def _upper_envelope(polys, start, end):
    """Return (right endpoint, active polynomial) for each positive-length piece."""
    if len(polys) == 1:
        return [(end, polys[0])]
    mid = len(polys) // 2
    left = _upper_envelope(polys[:mid], start, end)
    right = _upper_envelope(polys[mid:], start, end)
    pieces = []
    i = j = 0
    lo = start
    while lo < end:
        left_end, first = left[i]
        right_end, second = right[j]
        hi = min(left_end, right_end)
        delta = tuple(a-b for a, b in zip(first, second))
        cuts = sorted({x for x in _crossings(delta) if lo < x < hi})
        for stop in [*cuts, hi]:
            winner = first if _value(delta, (lo+stop)/2) >= 0 else second
            if pieces and pieces[-1][1] == winner:
                pieces[-1] = (stop, winner)
            else:
                pieces.append((stop, winner))
            lo = stop
        if left_end <= hi:
            i += 1
        if right_end <= hi:
            j += 1
    return pieces


def _positive_area(poly, start, end):
    cuts = sorted({x for x in _crossings(poly) if start < x < end})
    area = Rational(0)
    for stop in [*cuts, end]:
        if _value(poly, (start+stop)/2) > 0:
            area += _area(poly, start, stop)
        start = stop
    return area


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

    minimum_clearance = design - max(maxima)
    if start == end or minimum_clearance >= design:
        return Rational(0), (Rational(0),)*len(maxima), minimum_clearance
    areas = {poly: simplify(h*_positive_area(poly, start, end)) for poly in dict.fromkeys(deficits[1:])}
    if len(areas) == 1:
        common = next(iter(areas.values()))
    else:
        total = Rational(0)
        lo = start
        for hi, poly in _upper_envelope(list(dict.fromkeys(deficits)), start, end):
            total += _area(poly, lo, hi)
            lo = hi
        common = simplify(h*total)
    return common, tuple(areas[poly] for poly in deficits[1:]), minimum_clearance


def certificate_integral(rows, interval=(0, 1)):
    """Exact integral of the stored MATLAB label densities on a unit hold.

    A row contains the hull constant, slope, curvature coefficient and cap,
    followed by optional pairs of affine corrections for endpoint witnesses.
    Passing binary64 values as Python floats preserves their exact binary
    rational values. The output audits integration of the supplied coefficients.
    """
    start, end = map(Rational, interval)
    if not 0 <= start <= end <= 1:
        raise ValueError("Expected an interval on the original unit hold.")
    zero = (Rational(0),)*3
    labels = []
    pieces = {zero}
    for row in rows:
        if len(row) < 4 or len(row) % 2:
            raise ValueError("Expected a hull polynomial, cap and affine correction pairs.")
        c, b, a, limit, *extra = map(Rational, row)
        if limit < 0:
            raise ValueError("The deficit cap must be nonnegative.")
        if limit == 0:
            continue
        cap = (zero[0], zero[1], limit)
        directions = {(a, b, c)}
        directions.update((a, b+db, c+dc) for dc, db in zip(extra[::2], extra[1::2]))
        labels.append((directions, cap))
        pieces.update(directions)
        pieces.add(cap)

    cuts = {start, end}
    polynomials = sorted(pieces)
    for i, poly in enumerate(polynomials):
        for other in polynomials[:i]:
            difference = tuple(a-b for a, b in zip(poly, other))
            cuts.update(x for x in _crossings(difference) if start < x < end)
    points = sorted(cuts)
    total = Rational(0)
    for lo, hi in zip(points, points[1:]):
        midpoint = (lo+hi)/2
        values = {poly: _value(poly, midpoint) for poly in polynomials}
        active = [zero]
        for directions, cap in labels:
            best = min(directions, key=values.get)
            active.append(min((cap, best), key=values.get))
        total += _area(max(active, key=values.get), lo, hi)
    return simplify(total)
