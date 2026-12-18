"""Run the 20-Hz longitudinal certificate experiment on actual monotonic dispatch times."""
import argparse
import csv
import math
from concurrent.futures import ProcessPoolExecutor
from concurrent.futures.process import BrokenProcessPool
from fractions import Fraction as Q
from pathlib import Path
from statistics import median
import sys
from time import monotonic_ns, perf_counter_ns, sleep

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src" / "certificates"))
from longitudinalPlanCertificate import (
    BODY_LENGTH, Cursor, DRAG, GRAVITY, PERIOD_NS, Proposal, RESET, ROLLING, Scene, admit, admit_prepared, prepare_maneuver, transfer,
)

SCENES = {
    "movingLead": ("5", ".1", "18", "7", "0", ".85", ".78"),
    "acceleratingLead": ("3", ".2", "12", "4", ".6", ".65", ".58"),
    "brakingToStop": (".12", ".02", "7.8", ".2", "-.8", ".95", ".91"),
}


def plant_step(position, speed, beta, duration, mu):
    """Independent floating-point RK4 diagnostics on the actual held duration."""
    def derivative(v):
        v = max(0., v)
        z = min(1., max(0., (v - 2.5) / 1.5))
        w = z*z*(3.-2.*z)
        fade = w + (1.-w)*math.tanh(v/.25)
        return (float(GRAVITY)*mu*beta*fade - float(DRAG)*v*v -
                float(ROLLING)*math.tanh(v/.5))

    mesh = max(1, math.ceil(duration / .002))
    dt = duration / mesh
    for _ in range(mesh):
        v1 = speed
        k1 = derivative(v1)
        v2 = speed + dt*k1/2
        k2 = derivative(v2)
        v3 = speed + dt*k2/2
        k3 = derivative(v3)
        v4 = speed + dt*k3
        k4 = derivative(v4)
        position += dt*(v1 + 2*v2 + 2*v3 + v4)/6
        speed += dt*(k1 + 2*k2 + 2*k3 + k4)/6
    return position, 0. if speed < float(RESET) else speed


def proposal_job(epoch, parent, handoff, injected_ms, measured_gap):
    before = monotonic_ns()
    sleep(injected_ms / 1000)
    controls = list(parent.commands[handoff:])
    # Advances the fixture's secondary objective, the squared brake command.
    # The primary remaining budget and terminal law are checked by transfer.
    controls[0] *= Q(1, 2) if measured_gap >= 4 else Q(3, 4)
    try:
        certified = transfer(parent, handoff, controls)
        candidate = Proposal(epoch, certified, monotonic_ns())
    except ValueError:
        candidate = None
    return candidate, (monotonic_ns() - before)/1e6


def run_scene(name, fields, pool):
    scene = Scene(*map(Q, fields[:-1]))
    count = 24
    offline = perf_counter_ns()
    primitive = prepare_maneuver(scene, [Q("-.06")]*count)
    preparation_ms = (perf_counter_ns()-offline)/1e6
    before = perf_counter_ns()
    root = admit_prepared(scene, primitive)
    admission_ms = (perf_counter_ns()-before)/1e6
    if admission_ms > PERIOD_NS/1e6:
        raise TimeoutError("Initial admission missed its separate allowance")
    records = []
    # Only one future is outstanding. Results are deserialized off the dispatch thread.
    future = None
    worker_alive = True
    # Four scheduled trials bound the study's memory. Keep snapshots alive
    # until shutdown so reclamation of a replaced plan stays off the actuation path.
    snapshots = [root]
    pending_cut = None
    position, speed = 0., float(scene.ego_speed)
    held = Q(0)
    cursor = Cursor.engage(root, held, Q(position), Q(speed), scene.lead_position, monotonic_ns)
    epoch = cursor.epoch_ns
    last = epoch
    for j in range(count + 2):
        horizon = epoch + j*PERIOD_NS
        if j:
            sleep(max(0., (horizon-monotonic_ns())/1e9))
        proposal = None
        worker_ms = ""
        completed_cut = ""
        if future is not None and future.done():
            try:
                proposal, worker_ms = future.result()
            except BrokenProcessPool:
                worker_alive = False
            completed_cut = pending_cut
            future = None
        now = monotonic_ns() if j else epoch
        if j:
            observation = plant_step(position, speed, float(held), (now-last)/1e9, float(fields[-1]))
        else:
            observation = position, speed
        elapsed = Q(now-epoch, 10**9)
        target = scene.lead_at(elapsed)
        old = cursor.plan
        previous = held
        if j:
            held = cursor.dispatch(now, held, *map(Q, observation), target, proposal, monotonic_ns)
        else:
            held = cursor.held
        now = cursor.committed_ns
        if j:
            position, speed = plant_step(position, speed, float(previous), (now-last)/1e9, float(fields[-1]))
        elapsed = Q(now-epoch, 10**9)
        target = scene.lead_at(elapsed)
        source = "terminal" if j >= count else "admission" if not j else "suffix"
        if cursor.plan is not old:
            source = "replacement"
            snapshots.append(cursor.plan)
        submitted_delay = ""
        if worker_alive and future is None and j in (1, 5, 11, 17):
            pending_cut, pending_delay = j+1, (125 if j in (5, 17) else 0)
            measured_gap = float(target)-position-float(BODY_LENGTH)
            try:
                future = pool.submit(proposal_job, epoch, cursor.plan, pending_cut, pending_delay, measured_gap)
                submitted_delay = pending_delay
            except BrokenProcessPool:
                worker_alive = False
        records.append(dict(scene=name, boundary=j, elapsed_s=float(elapsed), jitter_ms=(now-horizon)/1e6,
                            command=float(held), source=source, submitted_delay_ms=submitted_delay,
                            completed_for=completed_cut, worker_ms=worker_ms,
                            uncertified=int(completed_cut != "" and proposal is None),
                            rejected_stale=int(proposal is not None and old is cursor.plan),
                            preparation_ms=preparation_ms if not j else "", admission_ms=admission_ms if not j else "",
                            sampled_gap_m=float(target)-position-float(BODY_LENGTH),
                            remaining_m_s=float(cursor.plan.suffix[min(j, count)])))
        last = now
    return records


def lookup_study():
    scene = Scene(*map(Q, ("0", "0", "12", "0", "0", ".85")))
    zero = Q(0)
    for length in (16, 120, 480):
        root = admit(scene, [zero]*length)
        # Measure the whole dispatch guard on synthetic timestamps. Root and
        # proposals are prepared off this path. Run comparable numbers of calls.
        timings = []
        for _ in range(9):
            cycles = max(1, 3000//length)
            before = perf_counter_ns()
            for _ in range(cycles):
                cursor = Cursor(root, 0)
                for j in range(length):
                    cursor.dispatch(j*PERIOD_NS, zero, zero, zero, scene.lead_position)
                    _budget = cursor.plan.suffix[j]
            timings.append((perf_counter_ns()-before)/(cycles*length))
        yield length, median(timings)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    with ProcessPoolExecutor(max_workers=1) as pool:
        pool.submit(monotonic_ns).result()  # Exclude process creation from dispatch.
        rows = [row for name, fields in SCENES.items() for row in run_scene(name, fields, pool)]
    with args.output.open("w", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=list(rows[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    for length, ns in lookup_study():
        print(f"{length} holds: {ns:.1f} ns per checked dispatch and remaining-budget lookup")
    for name in SCENES:
        group = [r for r in rows if r["scene"] == name]
        print(name, "max dispatch lateness (ms)", max(r["jitter_ms"] for r in group),
              "replacement/stale", sum(r["source"]=="replacement" for r in group),
              sum(r["rejected_stale"] for r in group), "min sampled gap (m)", min(r["sampled_gap_m"] for r in group))


if __name__ == "__main__":
    main()
