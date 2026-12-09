"""Exact rational clearance certificates for the straight, nonpositive-drive Fiala slice.

The plant uses the repository's default road load, reset and symmetric axle friction.
Positions are longitudinal center coordinates in one fixed inertial frame (metres).
Times in the proofs are rational seconds. Only the dispatcher accepts nanosecond clocks.
"""

from dataclasses import dataclass
from fractions import Fraction as Q
from uuid import uuid4

PERIOD_NS = 50_000_000
JITTER_NS = 5_000_000
PERIOD = Q(PERIOD_NS, 10**9)
LONGEST = PERIOD + Q(JITTER_NS, 10**9)
SHORTEST = 2 * PERIOD - LONGEST
RESET = Q(1, 20)
GRAVITY = Q("9.81")
BODY_LENGTH = Q("4.8")  # Sum of the two longitudinal half-lengths.
CLEARANCE = Q(1)
MAX_STEP = SHORTEST * 2  # Physical brake-ratio slew of 2 per second.
ROLLING = GRAVITY / 100
DRAG = Q("1.225") * Q(".30") * Q("2.2") / (2 * 1650)


@dataclass(frozen=True)
class Scene:
    ego_speed: Q
    speed_radius: Q
    lead_position: Q
    lead_speed: Q
    lead_acceleration: Q
    friction_max: Q

    def __post_init__(self):
        values = tuple(vars(self).values())
        if not all(isinstance(x, Q) for x in values):
            raise TypeError("Use exact rational scene parameters")
        if not (0 <= self.speed_radius <= self.ego_speed and
                self.ego_speed + self.speed_radius <= 18 and self.lead_speed >= 0 and
                self.friction_max > 0):
            raise ValueError("Outside the declared physical domain")

    def lead_at(self, t):
        if self.lead_speed == 0:
            return self.lead_position
        if self.lead_acceleration < 0:
            t = min(t, -self.lead_speed / self.lead_acceleration)
        return self.lead_position + t * (self.lead_speed + self.lead_acceleration * t / 2)


@dataclass(frozen=True)
class Tube:
    position_lo: Q
    position_hi: Q
    speed_lo: Q
    speed_hi: Q

    def contains(self, position, speed):
        return self.position_lo <= position <= self.position_hi and self.speed_lo <= speed <= self.speed_hi


@dataclass(frozen=True)
class Certificate:
    scene: Scene
    token: str
    parent: str
    handoff: int
    commands: tuple
    tubes: tuple
    margins: tuple  # Whole-hold signed lower clearance minus design clearance.
    suffix: tuple  # Meter-seconds, bounded over all allowed dispatch times.
    terminal_margin: Q  # Neutral continuation for all future time.

    def command(self, index):
        return self.commands[index] if index < len(self.commands) else Q(0)


def _state_contract(previous, commands):
    for command in (*commands, Q(0)):
        if not isinstance(command, Q) or not (-1 <= command <= 0 and abs(command - previous) <= MAX_STEP):
            raise ValueError("Brake amplitude, physical slew or neutral handoff")
        previous = command


def _speed_floor(scene, tube, command):
    # Rolling tanh <= 1, blend and braking fade are in [0,1].
    deceleration = -GRAVITY * scene.friction_max * command + ROLLING + DRAG * tube.speed_hi**2
    return max(Q(0), tube.speed_lo - LONGEST * deceleration)


def _terminal(scene, tube, steps):
    gap = scene.lead_at(PERIOD * steps) - tube.position_hi - BODY_LENGTH - CLEARANCE
    if scene.lead_speed > 0 and scene.lead_acceleration >= 0 and scene.lead_speed >= tube.speed_hi:
        return gap
    # tanh(z) >= z/(1+z) gives vdot <= -rolling*v/(0.5 + vmax) at neutral.
    return gap - tube.speed_hi * (Q(".5") + tube.speed_hi) / ROLLING


def _seal(scene, commands, tubes, margins, cap, parent="", handoff=0):
    terminal = _terminal(scene, tubes[-1], len(commands))
    if terminal < 0:
        raise ValueError("Unproved neutral terminal continuation")
    suffix = [Q(0)]
    for margin in reversed(margins):
        suffix.append(suffix[-1] + LONGEST * max(0, -margin))
    suffix.reverse()
    if suffix[handoff] > cap:
        raise ValueError("Insufficient certified budget")
    return Certificate(scene, uuid4().hex, parent, handoff, tuple(commands), tuple(tubes),
                       tuple(margins), tuple(suffix), terminal)


@dataclass(frozen=True)
class Maneuver:
    friction_max: Q
    commands: tuple
    tubes: tuple


def prepare_maneuver(scene, commands):
    """Build an ego primitive offline using only the initial speed and friction bounds."""
    commands = tuple(commands)
    if not commands:
        raise ValueError("Empty maneuver")
    _state_contract(Q(0), commands)
    tubes = [Tube(Q(0), Q(0), scene.ego_speed - scene.speed_radius, scene.ego_speed + scene.speed_radius)]
    for command in commands:
        old = tubes[-1]
        floor = _speed_floor(scene, old, command)
        tubes.append(Tube(old.position_lo + SHORTEST * floor, old.position_hi + LONGEST * old.speed_hi,
                          floor if floor >= RESET else Q(0), old.speed_hi))
    return Maneuver(scene.friction_max, commands, tuple(tubes))


def admit_prepared(scene, maneuver, cap=Q(0)):
    """Check initial coverage, relative geometry, budget and infinite neutral continuation."""
    root = maneuver.tubes[0]
    if (scene.ego_speed - scene.speed_radius < root.speed_lo or
            scene.ego_speed + scene.speed_radius > root.speed_hi or scene.friction_max > maneuver.friction_max):
        raise ValueError("Initial tube or tire contract outside primitive")
    if not isinstance(cap, Q) or cap < 0:
        raise ValueError("A nonnegative exact budget is required")
    margins = [scene.lead_at(PERIOD*j) - tube.position_hi - BODY_LENGTH - CLEARANCE
               for j, tube in enumerate(maneuver.tubes[1:])]
    return _seal(scene, maneuver.commands, maneuver.tubes, margins, cap)


def admit(scene, commands, cap=Q(0)):
    return admit_prepared(scene, prepare_maneuver(scene, commands), cap)


def transfer(plan, start, controls):
    """Certify a replacement suffix against its parent on every common clock realization."""
    controls = tuple(controls)
    if not (0 <= start < len(plan.commands)) or len(controls) != len(plan.commands) - start:
        raise ValueError("Invalid handoff or suffix length")
    _state_contract(plan.commands[start-1] if start else Q(0), controls)
    tubes = list(plan.tubes[:start+1])
    margins = list(plan.margins[:start])
    position_error = speed_error = Q(0)
    max_speed = plan.tubes[0].speed_hi
    for j, command in enumerate(controls, start):
        previous_command = plan.commands[j]
        slope = GRAVITY * plan.scene.friction_max * abs(command - previous_command)
        position_error += LONGEST * speed_error + slope * LONGEST**2 / 2
        speed_error += slope * LONGEST
        old = plan.tubes[j+1]
        # A pair that is identical on entry and under the same command resets together.
        # Otherwise a reset on just one trajectory can add at most the reset threshold.
        if speed_error and (_speed_floor(plan.scene, plan.tubes[j], previous_command) < RESET or
                            _speed_floor(plan.scene, tubes[-1], command) < RESET):
            speed_error += RESET
        speed_error = min(speed_error, max_speed)
        tubes.append(Tube(max(Q(0), old.position_lo-position_error), old.position_hi+position_error,
                          max(Q(0), old.speed_lo-speed_error), min(max_speed, old.speed_hi+speed_error)))
        margins.append(plan.margins[j] - position_error)
    return _seal(plan.scene, plan.commands[:start] + controls, tubes, margins,
                 plan.suffix[start], plan.token, start)


@dataclass(frozen=True)
class Proposal:
    epoch_ns: int
    certificate: Certificate
    ready_ns: int


class Cursor:
    """Single-owner dispatch. The clock origin is bound to the actual admission state."""

    def __init__(self, plan, epoch_ns):
        if plan.parent:
            raise ValueError("Admission requires a root certificate")
        self.plan = plan
        self.epoch_ns = epoch_ns
        self.committed_ns = epoch_ns
        self.next_index = 0
        self.held = Q(0)
        self.failed = False

    @classmethod
    def engage(cls, plan, applied, position, speed, lead_position, clock):
        """Start a plant at the admitted root and stamp the first command on release."""
        cursor = cls(plan, 0)
        cursor.dispatch(0, applied, position, speed, lead_position)
        cursor.epoch_ns = cursor.committed_ns = clock()
        return cursor

    def dispatch(self, now_ns, applied, position, speed, lead_position, proposal=None, commit_clock=None):
        j = self.next_index
        delay = now_ns - self.epoch_ns - j * PERIOD_NS
        if (self.failed or applied != self.held or not 0 <= delay <= JITTER_NS or
                (j == 0 and delay != 0)):
            self.failed = True
            raise ValueError("Execution clock or applied prefix incompatible")
        plan = self.plan
        elapsed = Q(now_ns - self.epoch_ns, 10**9)
        if j <= len(plan.commands):
            tube = plan.tubes[j]
        else:
            last = plan.tubes[-1]
            reach = min((elapsed - len(plan.commands)*PERIOD)*last.speed_hi,
                        last.speed_hi*(Q(".5") + last.speed_hi)/ROLLING)
            tube = Tube(last.position_lo, last.position_hi + reach, Q(0), last.speed_hi)
        if not tube.contains(position, speed) or lead_position != plan.scene.lead_at(elapsed):
            self.failed = True
            raise ValueError("Measurement incompatible with rooted tube")
        cutoff = self.epoch_ns + j*PERIOD_NS
        candidate = (proposal.certificate if proposal and proposal.epoch_ns == self.epoch_ns and
                     proposal.ready_ns <= min(now_ns, cutoff) else None)
        stamp = now_ns if commit_clock is None else commit_clock()
        if not now_ns <= stamp <= cutoff + JITTER_NS or (j == 0 and stamp != self.epoch_ns):
            self.failed = True
            raise ValueError("Missed actuation window before commit")
        self.committed_ns = stamp
        if (candidate is not None and candidate.parent == plan.token and
                candidate.handoff == j and j < len(plan.commands)):
            # The trusted worker built this object via transfer() at this exact cut.
            self.plan = candidate
        self.held = self.plan.command(j)
        self.next_index += 1
        return self.held
