"""Replay a neutral plan through a straight pass with bounded target position.

Two persistent labels have target speeds 4 and 6 m/s and lateral centers
2.4 and 2.65 m. The ego is at rest. Both rectangles are axis aligned,
4.8 by 1.9 m. Target initial x is -7.7 m and its persistent initial
position error lies in [+/-0.1, +/-0.05] m. All endpoints below are
analytic extrema of these physical sets. This case has zero integration
error and zero projected acceleration. Run with Python and SymPy.
"""
from pathlib import Path
import sys
from time import perf_counter

from sympy import Rational as R

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src" / "certificates"))
from quadraticClearanceBudget import hold_budget


def endpoint_rows(position, side):
    # Axis directions and two rational diagonal unit witnesses. The
    # rectangle support and box error split exactly along the two axes.
    behind, lateral, ahead = -position-R('4.9'), side-R('1.95'), position-R('4.9')
    return (behind, lateral, ahead, (3*behind+4*lateral)/5, (3*ahead+4*lateral)/5)


def run():
    start = perf_counter()
    duration = R('0.5')
    design = R(1)
    hard = R('.25')
    labels = [(4, R('2.4')), (6, R('2.65'))]
    initial_x = R('-7.7')
    holds = []
    for j in range(8):
        bounds = []
        for speed, side in labels:
            left = endpoint_rows(initial_x+speed*j*duration, side)
            right = endpoint_rows(initial_x+speed*(j+1)*duration, side)
            # Each chosen witness is fixed across its entire smooth hold.
            direction = max(range(len(left)), key=lambda i: min(left[i], right[i]))
            bounds.append((left[direction], right[direction], 0))
        holds.append(bounds)

    terminal_gap = min(endpoint_rows(initial_x+4*speed, side)[2] for speed, side in labels)
    # +x gap grows forever after handoff and neutral preserves the ego pose.
    assert terminal_gap >= design
    segments = [hold_budget(bounds, duration, design) for bounds in holds]
    lowest = min(segment[2] for segment in segments)
    assert lowest >= hard
    common = sum(segment[0] for segment in segments)
    paired = max(map(sum, zip(*(segment[1] for segment in segments))))
    rectangle = sum(duration*max(0, design-gap) for _, _, gap in segments)
    # Withhold all replacements. Transfer the actually elapsed part to
    # history at quarter-second ticks, including halfway through each hold.
    spent = [0, 0]
    spent_common = 0
    for j, bounds in enumerate(holds):
        for lo, hi in [(0, R('0.5')), (R('0.5'), 1)]:
            used, by_label, _ = hold_budget(bounds, duration, design, (lo, hi))
            spent_common += used
            spent = [a+b for a, b in zip(spent, by_label)]
            left, by_label_left, _ = hold_budget(bounds, duration, design, (hi, 1))
            tail = segments[j+1:]
            remaining = left+sum(segment[0] for segment in tail)
            assert remaining+spent_common == common
            assert max(spent[k]+by_label_left[k]+sum(s[1][k] for s in tail)
                       for k in range(len(labels))) == paired
    return dict(common=common, paired=paired, constant=rectangle,
                minimumBound=lowest, terminalBound=terminal_gap,
                inheritedTicks=16, seconds=perf_counter()-start)


if __name__ == '__main__':
    print(run())
