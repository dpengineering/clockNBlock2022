#      ******************************************************************
#      *                                                                *
#      *      Teach session: board calls, guards and the data file      *
#      *                                                                *
#      *            Arnav Wadhwa                     12/15/2026         *
#      *                                                                *
#      ******************************************************************
#
# TeachSession holds all state and makes every board call of the teach tool. It has no curses code.
# Each key of the tool maps to one method that returns a Result. A method that needs an answer sets
# session.question, and the screen answers it with session.answer(value).
#
# One thread: DPiNetwork has no lock, so only tick() and the key methods call a board.
#

import fcntl
import json
import math
import os
import platform
import re
import socket
import time
from collections import deque
from collections.abc import Callable, Sequence
from dataclasses import dataclass
from datetime import datetime
from importlib import metadata
from pathlib import Path
from typing import IO, Literal, TypeVar

from dpeaDPi import (
    ClockNBlockDriver,
    DPiCommunicationError,
    HomingState,
    Position,
    RobotDriver,
    SolenoidDriver,
    StepperDriver,
)

from oneTimeSetup import LinearDeltaRobotSetup as deltaSetup
from oneTimeSetup import teachReport
from oneTimeSetup.teachPoints import (
    CONTACT_HELD,
    FRONT_TARGET,
    GROUPS,
    ITEMS,
    ITEMS_BY_ID,
    OLD_FEEDER_PICKS,
    OLD_HEAD_RADIUS,
    OLD_POLES,
    OLD_SITE_LINES,
    TOWER_KEEP_OUT,
    TOWER_RADIUS,
    HandName,
    Held,
    Item,
    Nominal,
    Sample,
)

T = TypeVar("T")

# Constants of spec section 3.3, copied here and not imported from Objects
MAGNET_SOLENOID = 11
ROTATION_SOLENOID = 10                          # on = place orientation
FEEDER_SOLENOIDS = ((6, 7), (4, 3), (9, 8), (0, 1))   # (side, up) for F0 to F3
HAND_MICROSTEPPING = 8


@dataclass(frozen=True)
class Hand:
    name: HandName
    pin: int
    defaultStepsPerRevolution: int
    jogSpeed: float          # steps/s
    acceleration: float      # steps/s^2
    homeSpeed: float         # steps/s, the slow pass is 1/8 of it
    sweepSpeed: float        # steps/s
    creepSpeed: float        # steps/s, near a switch edge


HANDS = (
    Hand("minute", 1, 327052, 3000, 5000, 8000, 2000, 40),
    Hand("hour", 0, 8290, 250, 1000, 1000, 100, 10),
)
HANDS_BY_NAME: dict[str, Hand] = {hand.name: hand for hand in HANDS}

ARM_JOG_STEPS = ((0.1, 2.0), (1.0, 5.0), (5.0, 10.0), (10.0, 20.0), (50.0, 40.0))   # (mm, mm/s)
HAND_JOG_DEGREES = (0.1, 1.0, 5.0, 30.0, 90.0)
HAND_JOG_STEPS = (1, 10, 100, 1000, 10000)
TRAVEL_SPEED = 40.0       # mm/s, go-to legs above lowZoneZ
VERTICAL_SPEED = 20.0     # mm/s, go-to vertical legs above lowZoneZ
LOW_SPEED = 10.0          # mm/s, every move below lowZoneZ
LOW_SEGMENT = 5.0         # mm, longest waypoint below lowZoneZ
SEGMENT_LENGTH = 50.0     # mm, longest waypoint above lowZoneZ
FAST_LOOP_SPEED = 120.0   # mm/s, TIME.fastRepeat only
HUB_RADIUS = 300.0        # mm, go-to crosses the machine inside this radius
FEEDER_TIMEOUT = 5.0      # s
EDGE_LOG_LIMIT = 2000
JOG_REPEAT_GAP = 0.15     # s, a jog key sooner than this after the previous jog ended is dropped

HOME_POSE = (0.0, 0.0, -1203.8387)
ARRIVAL_TOLERANCE = 0.15  # mm
WIRE_LIMIT = 3275.0       # mm, the largest coordinate the robot wire format holds
HAND_COMMAND_GAP = 0.2    # s, a hand counts as moving this long after a command (G4)
FAULT_POLL_PERIOD = 0.5   # s
HOMING_POLL_PERIOD = 0.5  # s, the homing state of an idle hand
FEEDER_POLL_PERIOD = 1.0  # s
SEND_SETTLE = 0.2         # s, a STOPPED read this soon after a send does not count as arrival
FAST_LOOPS = 10
SCHEMA_VERSION = 2
BOARDS = ("robot", "stepper", "solenoid", "feeder0", "feeder1", "feeder2", "feeder3")
FEEDER_SENSORS = ("entrance", "feed1", "feed2", "exit")
PAGES = ("ARM", "HANDS", "FEED", "LIST")

ROBOT_BANNERS = {
    2: "The robot board is busy or its LCD menu is open. Close the menu.",
    3: "Robot motors are off. Press h to home.",
    4: "The arm is not homed. Press h to home.",
    5: "Homing.",
    9: "E-STOP pressed. Everything is stopped. Release the E-Stop, then press h to home the arm and o to home "
       "each hand.",
}
ROBOT_STATE_NAMES = {
    2: "NOT_READY", 3: "MOTORS_DISABLED", 4: "NOT_HOMED", 5: "HOMING", 6: "STOPPED",
    7: "PREPARING_TO_MOVE", 8: "MOVING", 9: "E_STOPPED_PRESSED",
}
STATE_STOPPED, STATE_PREPARING, STATE_MOVING, STATE_ESTOP = 6, 7, 8, 9


# ---------------------------------------------------------------------------------
#                                 Small value types
# ---------------------------------------------------------------------------------

@dataclass(frozen=True)
class Limits:
    travelZ: float = -1340.0
    lowZoneZ: float = -1400.0
    handSafeZ: float = -1380.0


@dataclass(frozen=True)
class Result:
    ok: bool
    message: str = ""


@dataclass
class Question:
    """
    a modal question the screen draws and answers with session.answer(value).
    kind yesNo takes a bool, held takes one of choices, number, text and note take a str
    """
    kind: Literal["yesNo", "held", "number", "text", "note"]
    text: str
    handler: Callable[[object], Result]
    choices: tuple[str, ...] = ()


@dataclass(frozen=True)
class Segment:
    x: float
    y: float
    z: float
    speed: float
    leg: str


@dataclass(frozen=True)
class Zone:
    name: str
    source: str
    kind: Literal["wall", "disc", "polygon"]
    points: tuple[tuple[float, float], ...]
    radius: float
    topZ: float | None = None      # the zone applies to a head below this Z, None for every height


class TeachFileError(Exception):
    pass


class LockError(Exception):
    pass


# ---------------------------------------------------------------------------------
#                                  Plain helpers
# ---------------------------------------------------------------------------------

def toPolar(position: Sequence[float]) -> tuple[float, float]:
    return math.hypot(position[0], position[1]), math.degrees(math.atan2(position[1], position[0])) % 360


def fromPolar(r: float, theta: float) -> tuple[float, float]:
    return r * math.cos(math.radians(theta)), r * math.sin(math.radians(theta))


def roundToWire(value: float) -> float:
    return round(value * 10) / 10


def roundPoint(point: Sequence[float]) -> tuple[float, float, float]:
    return roundToWire(point[0]), roundToWire(point[1]), roundToWire(point[2])


def timestamp() -> str:
    return datetime.now().isoformat(timespec="seconds")


def travelZRefusal(z: float) -> str | None:
    """the reason a travel height fails isReachable somewhere at r 0 to 560, or None"""
    for r in range(0, 561, 10):
        for theta in range(0, 360, 5):
            x, y = fromPolar(r, theta)
            refusal = deltaSetup.reachRefusal(x, y, z)
            if refusal is not None:
                return f"Travel height {z:g} is not reachable at r {r}, theta {theta}: {refusal}"
    return None


def _pointSegmentDistance(p: tuple[float, float], a: tuple[float, float], b: tuple[float, float]) -> float:
    dx, dy = b[0] - a[0], b[1] - a[1]
    length = dx * dx + dy * dy
    t = 0.0 if length == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / length))
    return math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy)


def _cross(o: tuple[float, float], a: tuple[float, float], b: tuple[float, float]) -> float:
    return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])


def _segmentsCross(a: tuple[float, float], b: tuple[float, float], c: tuple[float, float],
                   d: tuple[float, float]) -> bool:
    d1, d2, d3, d4 = _cross(c, d, a), _cross(c, d, b), _cross(a, b, c), _cross(a, b, d)
    return ((d1 > 0) != (d2 > 0)) and ((d3 > 0) != (d4 > 0))


def _segmentDistance(a, b, c, d) -> float:
    if _segmentsCross(a, b, c, d):
        return 0.0
    return min(_pointSegmentDistance(a, c, d), _pointSegmentDistance(b, c, d),
               _pointSegmentDistance(c, a, b), _pointSegmentDistance(d, a, b))


def _insidePolygon(p: tuple[float, float], polygon: Sequence[tuple[float, float]]) -> bool:
    inside = False
    for i, a in enumerate(polygon):
        b = polygon[i - 1]
        if (a[1] > p[1]) != (b[1] > p[1]) and p[0] < a[0] + (p[1] - a[1]) * (b[0] - a[0]) / (b[1] - a[1]):
            inside = not inside
    return inside


def zoneDistance(zone: Zone, a: tuple[float, float], b: tuple[float, float]) -> float:
    """distance from the segment a-b to the edge of the zone, 0 or less when it enters the zone"""
    if zone.kind == "disc":
        return _pointSegmentDistance(zone.points[0], a, b) - zone.radius
    if zone.kind == "wall":
        return _segmentDistance(a, b, zone.points[0], zone.points[1]) - zone.radius
    polygon = zone.points
    if len(polygon) >= 3 and (_insidePolygon(a, polygon) or _insidePolygon(b, polygon)):
        return -zone.radius
    edges = [(polygon[i - 1], polygon[i]) for i in range(len(polygon))] if len(polygon) > 1 else \
        [(polygon[0], polygon[0])]
    return min(_segmentDistance(a, b, c, d) for c, d in edges) - zone.radius


# ---------------------------------------------------------------------------------
#                          The data file (spec 3.12 and 3.13)
# ---------------------------------------------------------------------------------

def newTeachData(simulated: bool) -> dict:
    now = timestamp()
    return {
        "schemaVersion": SCHEMA_VERSION, "frame": "robot",
        "units": {"length": "mm", "angle": "deg", "time": "s", "hand": "steps"},
        "simulated": simulated, "createdAt": now, "updatedAt": now, "sessions": [], "items": {},
    }


def loadTeachFile(path: Path, simulated: bool) -> dict:
    """the data of a schema 2 teach file, or a new one if the file is missing. Raises TeachFileError"""
    path = Path(path)
    if not path.exists():
        return newTeachData(simulated)
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
        reason = None
        if not isinstance(data, dict):
            reason = "it does not hold a JSON object"
        elif data.get("schemaVersion") != SCHEMA_VERSION:
            reason = f"schemaVersion is {data.get('schemaVersion')!r}"
        elif bool(data.get("simulated")) != simulated:
            reason = f"simulated is {bool(data.get('simulated'))}, but --sim is {'on' if simulated else 'off'}"
        elif not isinstance(data.get("items"), dict) or not isinstance(data.get("sessions"), list):
            reason = "items or sessions is missing"
    except (OSError, ValueError) as error:
        reason = str(error)
    if reason is not None:
        raise TeachFileError(f"{path} is not a schema 2 teach file ({reason}). Move it away or fix it. "
                             "Nothing was changed.")
    return data


def orderedItems(items: dict) -> dict:
    ordered = {item.id: items[item.id] for item in ITEMS if item.id in items}
    ordered.update({key: value for key, value in items.items() if key not in ordered})
    return ordered


def writeTeachFile(path: Path, data: dict) -> None:
    """write the whole file atomically (spec 3.13). Raises OSError"""
    path = Path(path)
    temporaryPath = path.with_name(path.name + ".tmp")
    text = json.dumps(data | {"items": orderedItems(data["items"])}, indent=2) + "\n"
    with open(temporaryPath, "w", encoding="utf-8") as file:
        file.write(text)
        file.flush()
        os.fsync(file.fileno())
    os.replace(temporaryPath, path)
    try:
        folder = os.open(path.parent, os.O_RDONLY)
        try:
            os.fsync(folder)
        finally:
            os.close(folder)
    except OSError:
        pass


def lockPath(dataPath: Path) -> Path:
    return Path(dataPath).with_name(Path(dataPath).name + ".lock")


def acquireLock(dataPath: Path) -> IO[str]:
    """take the lock of spec 3.1 and hold it for the life of the process. Raises LockError"""
    handle = open(lockPath(dataPath), "a+", encoding="utf-8")
    try:
        fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
        handle.seek(0)
        pid = handle.read().strip() or "?"
        handle.close()
        raise LockError(f"Another teach tool is running (pid {pid}, written in the lock file). "
                        "Run tmux attach -t teach.") from None
    handle.seek(0)
    handle.truncate()
    handle.write(str(os.getpid()))
    handle.flush()
    return handle


def releaseLock(handle: IO[str], dataPath: Path) -> None:
    """unlock, but keep the file. An unlink would let a second tool lock a new file while a third holds the old one"""
    fcntl.flock(handle, fcntl.LOCK_UN)
    handle.close()


# ---------------------------------------------------------------------------------
#                               Go-to path (spec 3.7)
# ---------------------------------------------------------------------------------

def _splitLeg(start: tuple[float, float, float], end: tuple[float, float, float], leg: str, lowZoneZ: float,
              horizontalSpeed: float) -> list[Segment]:
    vertical = start[0] == end[0] and start[1] == end[1]
    pieces = [(start, end)]
    if vertical and min(start[2], end[2]) < lowZoneZ < max(start[2], end[2]):
        middle = (start[0], start[1], lowZoneZ)
        pieces = [(start, middle), (middle, end)]
    segments = []
    for a, b in pieces:
        low = (a[2] + b[2]) / 2 < lowZoneZ
        longest = LOW_SEGMENT if low else SEGMENT_LENGTH
        speed = LOW_SPEED if low else (VERTICAL_SPEED if vertical else horizontalSpeed)
        count = max(1, math.ceil(math.dist(a, b) / longest - 1e-9))
        for k in range(1, count + 1):
            point = tuple(a[i] + (b[i] - a[i]) * k / count for i in range(3))
            segments.append(Segment(point[0], point[1], point[2], speed, leg))
    return segments


def planPath(start: Sequence[float], targetXY: tuple[float, float], stopZ: float | None, travelZ: float,
             lowZoneZ: float, horizontalSpeed: float = TRAVEL_SPEED) -> list[Segment]:
    """the legs A to E of spec 3.7 as rounded segments, polar about the robot origin"""
    x0, y0, z0 = start
    r0, theta0 = toPolar((x0, y0))
    rT, thetaT = toPolar(targetXY)
    points: list[tuple[tuple[float, float, float], str]] = [((x0, y0, travelZ), "A")]
    if r0 > HUB_RADIUS:
        points.append(((*fromPolar(HUB_RADIUS, theta0), travelZ), "B"))
    points.append(((*fromPolar(min(rT, HUB_RADIUS), thetaT), travelZ), "C"))
    if rT > HUB_RADIUS:
        points.append(((targetXY[0], targetXY[1], travelZ), "D"))
    if stopZ is not None and stopZ < travelZ:
        points.append(((targetXY[0], targetXY[1], stopZ), "E"))
    segments: list[Segment] = []
    previous = (x0, y0, z0)
    for point, leg in points:
        if math.dist(previous, point) > 1e-9:
            segments += _splitLeg(previous, point, leg, lowZoneZ, horizontalSpeed)
        previous = point
    rounded: list[Segment] = []
    last = roundPoint(start)
    for segment in segments:
        end = roundPoint((segment.x, segment.y, segment.z))
        if end != last:
            rounded.append(Segment(*end, segment.speed, segment.leg))
            last = end
    return rounded


def describePath(startZ: float, segments: Sequence[Segment]) -> str:
    parts = []
    for leg in ("A", "B", "C", "D", "E"):
        legSegments = [s for s in segments if s.leg == leg]
        if not legSegments:
            continue
        end = legSegments[-1]
        if leg == "A":
            parts.append(f"{'up' if end.z > startZ else 'down'} to Z {end.z:.1f}")
        elif leg == "E":
            parts.append(f"down to Z {end.z:.1f}")
        elif leg == "B":
            parts.append(f"in to r {toPolar((end.x, end.y))[0]:.0f}")
        elif leg == "C":
            parts.append("across")
        else:
            parts.append(f"out to r {toPolar((end.x, end.y))[0]:.0f}")
    return ", ".join(parts)


# ---------------------------------------------------------------------------------
#                                      Actions
# ---------------------------------------------------------------------------------

class Action:
    """a long job. step returns True when done. It saves only to the item and sample it started on"""
    name = "action"

    def __init__(self, itemId: str | None = None, sampleIndex: int | None = None):
        self.itemId = itemId
        self.sampleIndex = sampleIndex

    def step(self, session: "TeachSession") -> bool:
        raise NotImplementedError

    def cancel(self, session: "TeachSession") -> None:
        pass


class GoToAction(Action):
    name = "go-to"

    def __init__(self, label: str, segments: list[Segment], itemId: str | None = None,
                 sampleIndex: int | None = None, onDone: Callable[["TeachSession", bool], None] | None = None,
                 name: str = "go-to"):
        super().__init__(itemId, sampleIndex)
        self.label = label
        self.segments = segments
        self.index = 0
        self.sent = False
        self.sentAt = 0.0
        self.seenMoving = False
        self.canceled = False
        self.onDone = onDone
        self.name = name

    @property
    def legText(self) -> str:
        return f"segment {min(self.index + 1, len(self.segments))} of {len(self.segments)}"

    def finish(self, session: "TeachSession", ok: bool) -> bool:
        if self.onDone is not None:
            self.onDone(session, ok)
        return True

    def step(self, session: "TeachSession") -> bool:
        if not session.robotFresh:
            return False
        state, position = session.robotState, session.position
        if state in (STATE_PREPARING, STATE_MOVING):
            self.seenMoving = True
            return False
        if state != STATE_STOPPED:
            session.addLog(f"{self.label}: {self.name} canceled, the robot is {session.robotStateName()}")
            return self.finish(session, False)
        if self.sent:
            if not self.seenMoving and session.now() - self.sentAt < SEND_SETTLE:
                return False
            target = self.segments[self.index]
            if position is None or max(abs(a - b) for a, b in zip(position, (target.x, target.y, target.z))) \
                    > ARRIVAL_TOLERANCE:
                session.addLog(f"The board did not reach segment {self.index + 1} (dropped waypoint?): target "
                               f"{target.x:.1f} {target.y:.1f} {target.z:.1f}, now {session.positionText()}")
                session.lastTarget = tuple(position) if position is not None else None
                return self.finish(session, False)
            self.index += 1
            self.sent = False
        if self.canceled:
            session.addLog(f"{self.label}: {self.name} canceled after segment {self.index}")
            return self.finish(session, False)
        if self.index >= len(self.segments):
            session.addLog(f"Arrived: {self.label}")
            return self.finish(session, True)
        segment = self.segments[self.index]
        if not session.sendWaypoint((segment.x, segment.y, segment.z), segment.speed):
            session.addLog(f"{self.label}: {self.name} canceled at segment {self.index + 1}")
            return self.finish(session, False)
        self.sent, self.sentAt, self.seenMoving = True, session.now(), False
        return False

    def cancel(self, session: "TeachSession") -> None:
        self.canceled = True


class HandHomeAction(Action):
    name = "hand home"

    def __init__(self, hand: Hand, itemId: str | None = None, sampleIndex: int | None = None):
        super().__init__(itemId, sampleIndex)
        self.hand = hand
        self.startedAt = 0.0
        self.seenHoming = False
        self.error = ""

    def start(self, session: "TeachSession") -> bool:
        hand = self.hand
        self.startedAt = session.now()
        revolution = int(1.1 * session.stepsPerRevolution(hand.name)[0])
        try:
            session.stepper.moveToHomeInStepsNonBlocking(hand.pin, 1, hand.homeSpeed, revolution)
        except DPiCommunicationError as error:
            notes = " ".join(getattr(error, "__notes__", []))
            if "firmware" in f"{error} {notes}".lower():
                self.error = "The stepper board firmware has no homing command. Flash DPi_Stepper firmware with homing."
            else:
                session.setFault("stepper", "moveToHomeInStepsNonBlocking", error)
                self.error = str(error)
            session.addLog(self.error)
            return False
        except ValueError as error:
            self.error = f"moveToHomeInStepsNonBlocking refused: {error}"
            session.addLog(self.error)
            return False
        session.clearFault("stepper")
        session.lastHandCommandAt = session.now()
        session.homedThisSession[hand.name] = False
        session.addLog(f"Homing the {hand.name} hand at {hand.homeSpeed:g} steps/s")
        return True

    def step(self, session: "TeachSession") -> bool:
        state = session.homingState[self.hand.name]
        if state == HomingState.HOMING:
            self.seenHoming = True
            return False
        if not self.seenHoming and session.now() - self.startedAt < 0.3:
            return False
        seconds = session.now() - self.startedAt
        ok = state == HomingState.HOME_OK
        if ok:
            session.restoreHandMotion(self.hand)
            session.homedThisSession[self.hand.name] = True
            session.addLog(f"{self.hand.name.capitalize()} hand homed in {seconds:.1f} s")
        else:
            self.error = self.error or "Homing failed: no switch within 1.1 turns, or it was stopped"
            session.addLog(self.error)
        session.saveScriptResult(self, {"ok": ok, "homingState": state.name, "seconds": round(seconds, 2),
                                        "error": self.error}, ok)
        return True

    def cancel(self, session: "TeachSession") -> None:
        session.call("stepper", "decelerateToAStop", session.stepper.decelerateToAStop, self.hand.pin)
        session.addLog(f"Homing of the {self.hand.name} hand stopped. It is HOME_ERROR now: home it again with o.")


def creepAcceleration(hand: Hand) -> float:
    """
    the board never steps slower than 1 / sqrt(2 * acceleration) per step, so a creep at creepSpeed needs an
    acceleration of creepSpeed^2 / 2 or less
    """
    return min(hand.acceleration, hand.creepSpeed ** 2 / 2)


class HandSweepAction(Action):
    """
    creeps through the home switch edges (spec 3.8). Each target is ("run" or "creep", edge kind, expected steps).
    A run waits until the hand stops. A creep ends at the first edge of its kind
    """
    name = "hand sweep"

    def __init__(self, hand: Hand, revolutions: int, itemId: str | None = None, sampleIndex: int | None = None,
                 edgeCheck: bool = False, expectedOn: float | None = None):
        super().__init__(itemId, sampleIndex)
        self.hand = hand
        self.revolutions = revolutions
        self.edgeCheck = edgeCheck
        self.expectedOn = expectedOn
        self.name = "edge check" if edgeCheck else "hand sweep"
        self.edges: list[list] = []
        self.width: float | None = None
        self.phase = ""
        self.wanted = "off"
        self.expected = 0.0
        self.sentAt = 0.0
        self.seenMoving = False
        self.edgeSerial = 0
        self.revolution = 0.0

    @property
    def margin(self) -> float:
        return 200 + 0.005 * self.revolution

    def start(self, session: "TeachSession") -> bool:
        name = self.hand.name
        self.revolution = session.stepsPerRevolution(name)[0]
        self.edgeSerial = session.edgeSerial
        if self.edgeCheck:
            steps = session.handSteps[name]
            self.expected = self.expectedOn if self.expectedOn is not None else \
                math.floor(steps / self.revolution + 1) * self.revolution
            self.wanted = "on"
            return self.runOrCreep(session)
        self.wanted = "off"
        self.expected = session.handSteps[name]
        return self.creep(session, session.handSteps[name] + self.revolution / 4)

    def move(self, session: "TeachSession", speed: float, acceleration: float, target: float) -> bool:
        ok = session.handCommand(self.hand, "setSpeedInStepsPerSecond", session.stepper.setSpeedInStepsPerSecond,
                                 self.hand.pin, speed)
        ok = ok and session.handCommand(self.hand, "setAccelerationInStepsPerSecondPerSecond",
                                        session.stepper.setAccelerationInStepsPerSecondPerSecond, self.hand.pin,
                                        acceleration)
        ok = ok and session.handCommand(self.hand, "moveToAbsolutePositionInSteps",
                                        session.stepper.moveToAbsolutePositionInSteps, self.hand.pin,
                                        int(round(target)), False)
        self.sentAt, self.seenMoving = session.now(), False
        return ok

    def creep(self, session: "TeachSession", target: float) -> bool:
        self.phase = "creep"
        session.creeping = True
        return self.move(session, self.hand.creepSpeed, creepAcceleration(self.hand), target)

    def runOrCreep(self, session: "TeachSession") -> bool:
        runTarget = self.expected - self.margin
        if session.handSteps[self.hand.name] < runTarget:
            self.phase = "run"
            session.creeping = False
            return self.move(session, self.hand.sweepSpeed, self.hand.acceleration, runTarget)
        return self.creep(session, self.expected + self.margin)

    def nextEdge(self, session: "TeachSession") -> dict | None:
        for edge in session.edgeLog:
            if edge["serial"] > self.edgeSerial and edge["hand"] == self.hand.name:
                self.edgeSerial = edge["serial"]
                return edge
        return None

    def stopped(self, session: "TeachSession") -> bool:
        if not session.handStopped[self.hand.name]:
            self.seenMoving = True
            return False
        return self.seenMoving or session.now() - self.sentAt >= SEND_SETTLE

    def fail(self, session: "TeachSession", text: str) -> bool:
        session.call("stepper", "decelerateToAStop", session.stepper.decelerateToAStop, self.hand.pin)
        session.creeping = False
        session.addLog(f"{self.name.capitalize()} of the {self.hand.name} hand failed: {text}")
        session.saveScriptResult(self, self.result(False) | {"error": text}, False)
        return True

    def result(self, ok: bool) -> dict:
        if self.edgeCheck:
            onEdges = [edge for edge in self.edges if edge[2] == "on"]
            if not onEdges or self.expectedOn is None:
                return {"ok": ok, "edgeOn": onEdges[0][:2] if onEdges else None, "expectedEdgeOn": self.expectedOn,
                        "lostSteps": None}
            middle = (onEdges[0][0] + onEdges[0][1]) / 2
            return {"ok": ok, "edgeOn": onEdges[0][:2], "expectedEdgeOn": round(self.expectedOn, 1),
                    "lostSteps": round(middle - self.expectedOn, 1)}
        return {"ok": ok, "speed": self.hand.sweepSpeed, "creepSpeed": self.hand.creepSpeed,
                "stepsPerRevolution": self.revolution, "edges": self.edges}

    def step(self, session: "TeachSession") -> bool:
        edge = self.nextEdge(session)
        if self.phase == "run":
            if edge is not None:
                return self.fail(session, f"the switch turned {edge['kind']} at {edge['after']} during a fast run, "
                                          "before the expected edge. The steps/rev in use is off.")
            if self.stopped(session):
                return not self.creep(session, self.expected + self.margin) and self.fail(session, "a command failed")
            return False
        if edge is not None:
            if edge["kind"] != self.wanted:
                return self.fail(session, f"the switch turned {edge['kind']} at {edge['after']}, expected {self.wanted}")
            self.edges.append([edge["before"], edge["after"], edge["kind"]])
            return self.afterEdge(session, (edge["before"] + edge["after"]) / 2)
        if self.stopped(session):
            return self.fail(session, f"no {self.wanted} edge near {self.expected:.0f} steps")
        return False

    def afterEdge(self, session: "TeachSession", position: float) -> bool:
        if self.edgeCheck:
            return self.done(session)
        if self.width is None:
            self.width = position - self.expected
        ons = [(e[0] + e[1]) / 2 for e in self.edges if e[2] == "on"]
        if self.wanted == "on":
            self.wanted, self.expected = "off", position + self.width
        else:
            if len(ons) >= self.revolutions:
                return self.done(session)
            if len(ons) >= 2:
                revolution = (ons[-1] - ons[0]) / (len(ons) - 1)
            else:
                revolution = self.revolution
            self.wanted, self.expected = "on", (ons[-1] if ons else 0.0) + revolution
        if session.handSteps[self.hand.name] < self.expected - self.margin:
            return not self.runOrCreep(session) and self.fail(session, "a command failed")
        return not self.creep(session, self.expected + self.margin) and self.fail(session, "a command failed")

    def done(self, session: "TeachSession") -> bool:
        session.creeping = False
        session.call("stepper", "decelerateToAStop", session.stepper.decelerateToAStop, self.hand.pin)
        session.restoreHandMotion(self.hand)
        session.addLog(f"{self.name.capitalize()} of the {self.hand.name} hand done. Edges: {len(self.edges)}")
        session.saveScriptResult(self, self.result(True), True)
        return True

    def cancel(self, session: "TeachSession") -> None:
        session.creeping = False
        session.call("stepper", "decelerateToAStop", session.stepper.decelerateToAStop, self.hand.pin)
        session.addLog(f"{self.name.capitalize()} of the {self.hand.name} hand canceled. Nothing was saved.")


class FeederCycleAction(Action):
    name = "feeder cycle"
    STEPS = ("upDown", "sidePush", "waitFeed2", "upUp", "waitExit", "sideBack")

    def __init__(self, n: int, itemId: str | None = None, sampleIndex: int | None = None):
        super().__init__(itemId, sampleIndex)
        self.n = n
        self.phase = 0
        self.phaseStart = 0.0
        self.times: list[list] = []
        self.sensorsBefore: dict = {}

    def start(self, session: "TeachSession") -> bool:
        sensors = session.readFeederSensors(self.n)
        if sensors is None:
            return False
        self.sensorsBefore = sensors
        self.phaseStart = session.now()
        session.addLog(f"Feeder {self.n} cycle started")
        return True

    def endPhase(self, session: "TeachSession") -> None:
        now = session.now()
        self.times.append([self.STEPS[self.phase], round(now - self.phaseStart, 3)])
        self.phase += 1
        self.phaseStart = now

    def fail(self, session: "TeachSession", text: str) -> bool:
        session.setPiston(self.n, "side", False)
        session.setPiston(self.n, "up", False)
        session.addLog(f"Feeder {self.n} cycle failed at {self.STEPS[self.phase]}: {text}")
        session.saveScriptResult(self, self.result(False), False)
        return True

    def result(self, ok: bool) -> dict:
        return {"ok": ok, "sensorsBefore": self.sensorsBefore, "steps": self.times,
                "failedAt": None if ok else self.STEPS[self.phase]}

    def step(self, session: "TeachSession") -> bool:
        name = self.STEPS[self.phase]
        if name in ("upDown", "sidePush", "upUp", "sideBack"):
            kind = "up" if name.startswith("up") else "side"
            if not session.setPiston(self.n, kind, name in ("sidePush", "upUp")):
                return self.fail(session, "the solenoid call failed")
        else:
            board = f"feeder{self.n}"
            feeder = session.feeders[self.n]
            function = feeder.readFeed_2 if name == "waitFeed2" else feeder.readExit
            value = session.call(board, function.__name__, function)
            if not value:
                if session.now() - self.phaseStart > FEEDER_TIMEOUT:
                    return self.fail(session, f"no block after {FEEDER_TIMEOUT:g} s")
                return False
        self.endPhase(session)
        if self.phase < len(self.STEPS):
            return False
        session.feederCycles[self.n] += 1
        session.serial += 1
        session.cycleOkSerial[self.n] = session.serial
        session.addLog(f"Feeder {self.n} cycle ok in {sum(t for _, t in self.times):.1f} s")
        session.saveScriptResult(self, self.result(True), True)
        return True

    def cancel(self, session: "TeachSession") -> None:
        session.addLog(f"Feeder {self.n} cycle stopped at {self.STEPS[min(self.phase, 5)]}. The pistons stay as "
                       "they are: press ! to switch them off.")


class BusTimingAction(Action):
    name = "bus timing"
    CALLS = 50

    def __init__(self, itemId: str | None = None, sampleIndex: int | None = None):
        super().__init__(itemId, sampleIndex)
        self.commands: dict[str, dict] = {}
        self.errorsBefore = 0

    def boards(self, session: "TeachSession") -> list:
        return [session.robot, session.stepper, session.feeders[0]]

    def start(self, session: "TeachSession") -> bool:
        self.errorsBefore = sum(board.getCommErrorCount() for board in self.boards(session))
        return True

    def step(self, session: "TeachSession") -> bool:
        commands = (
            ("getRobotStatus", session.robot.getRobotStatus, ()),
            ("getCurrentPosition_RobotCoords", session.robot.getCurrentPosition_RobotCoords, ()),
            ("getStepperStatus", session.stepper.getStepperStatus, (HANDS[0].pin,)),
            ("getCurrentPositionInSteps", session.stepper.getCurrentPositionInSteps, (HANDS[0].pin,)),
            ("readExit", session.feeders[0].readExit, ()),
        )
        name, function, arguments = commands[len(self.commands)]
        times = []
        for _ in range(self.CALLS):
            start = time.perf_counter()
            try:
                function(*arguments)
            except (DPiCommunicationError, ValueError):
                pass
            times.append((time.perf_counter() - start) * 1000.0)
        self.commands[name] = {"meanMs": round(sum(times) / len(times), 3), "maxMs": round(max(times), 3)}
        if len(self.commands) < len(commands):
            return False
        errors = sum(board.getCommErrorCount() for board in self.boards(session)) - self.errorsBefore
        session.addLog(f"Bus timing done, {errors} comm errors")
        session.saveScriptResult(self, {"commands": self.commands, "commErrors": errors}, True)
        return True


# ---------------------------------------------------------------------------------
#                                  The session
# ---------------------------------------------------------------------------------


def notSaved(unmet: list[str]) -> str:
    """one refusal line from the unmet needs, without repeats"""
    return "Not saved: " + ". ".join(dict.fromkeys(unmet)) + "."

class TeachSession:

    def __init__(self, robot: RobotDriver, stepper: StepperDriver, solenoid: SolenoidDriver,
                 feeders: Sequence[ClockNBlockDriver], dataPath: Path, now: Callable[[], float], simulated: bool,
                 limits: Limits, probe: Literal["pointer", "block"] = "pointer"):
        self.robot = robot
        self.stepper = stepper
        self.solenoid = solenoid
        self.feeders = list(feeders)
        self.dataPath = Path(dataPath)
        self.now = now
        self.simulated = simulated
        self.limits = limits
        self.probe = probe
        self.data = loadTeachFile(self.dataPath, simulated)
        sessions = [s.get("id", 0) for s in self.data["sessions"] if isinstance(s, dict)]
        self.sessionId = max([0, *[s for s in sessions if isinstance(s, int)]]) + 1

        self.log: deque[str] = deque(maxlen=200)
        self.question: Question | None = None
        self.page = "ARM"
        self.tickCount = 0
        self.quitRequested = False
        self.writeError: str | None = None
        self.faults: dict[str, str] = {}
        self.faultPolledAt: dict[str, float] = {}

        # arm
        self.robotState: int | None = None
        self.robotFresh = False
        self.position: Position | None = None
        self.positionReadAt: float | None = None
        self.lastTarget: tuple[float, float, float] | None = None
        self.homeCount = 0
        self.polarJog = False
        self.armStepIndex = 1
        self.jogPending = False
        self.jogSentAt = 0.0
        self.jogSeenMoving = False
        self.lastJogEnd = -math.inf
        self.armHomeRequestTick: int | None = None
        self.robotPolledAt = -math.inf

        # hands
        self.handIndex = 0
        self.handStepIndex = 2
        self.handUnitDegrees = True
        self.handSteps: dict[str, int] = {hand.name: 0 for hand in HANDS}
        self.handStopped: dict[str, bool] = {hand.name: True for hand in HANDS}
        self.handAtHome: dict[str, bool | None] = {hand.name: None for hand in HANDS}
        self.homingState: dict[str, HomingState] = {hand.name: HomingState.UNHOMED for hand in HANDS}
        self.homingReadAt: dict[str, float] = {hand.name: -math.inf for hand in HANDS}
        self.homedThisSession: dict[str, bool] = {hand.name: False for hand in HANDS}
        self.lastHandCommandAt = -math.inf
        self.edgeLog: deque[dict] = deque(maxlen=EDGE_LOG_LIMIT)
        self.edgeSerial = 0
        self.creeping = False

        # solenoids and feeders
        self.magnetOn = False
        self.rotationPlace = False
        self.held: Held = "nothing"
        self.side = [False] * 4
        self.up = [False] * 4
        self.arrow = [False] * 4
        self.unknownOutputs: set[str] = set()
        self.selectedFeeder = 0
        self.feederSensors: list[dict[str, bool]] = [{name: False for name in FEEDER_SENSORS} for _ in range(4)]
        self.feederReadAt = -math.inf
        self.feederCycles = [0] * 4
        self.cycleOkSerial = [0] * 4

        # serials for the needs freshCycle and scriptRan
        self.serial = 0
        self.saveSerial: dict[str, int] = {}
        self.sampleSerial: dict[int, int] = {}          # id of a sample saved in this session: its serial
        self.scriptOkSerial: dict[str, int] = {}

        # E-Stop
        self.estopActive = False
        self.estopSnapshots: dict[str, dict] = {}
        self.lastSnapshot: dict | None = None

        # actions
        self.armAction: GoToAction | None = None
        self.handActions: dict[str, Action] = {}
        self.feederActions: dict[int, FeederCycleAction] = {}
        self.busAction: BusTimingAction | None = None

        # items
        self.itemIndex = next((i for i, item in enumerate(ITEMS) if not self.itemDone(item)), 0)
        self.sampleIndex = self.firstUnsavedSample(ITEMS[self.itemIndex])
        self.enterBlockedUntil = -math.inf

        self.model = teachReport.buildModel(self.data)
        self.handSafeZ = limits.handSafeZ
        self.quickLine = ""
        self.pendingScriptResult: dict | None = None
        self.refreshModel()

    # ---------------------------------------------------------------------------------
    #                               Start, log, board calls
    # ---------------------------------------------------------------------------------

    def start(self) -> None:
        """step 6 of spec 3.1, then one session record. Board errors raise, so main can exit"""
        self.solenoid.initialize()
        self.stepper.initialize()
        self.stepper.setMicrostepping(HAND_MICROSTEPPING)
        self.stepper.enableMotors(True)
        for hand in HANDS:
            self.stepper.setSpeedInStepsPerSecond(hand.pin, hand.jogSpeed)
            self.stepper.setAccelerationInStepsPerSecondPerSecond(hand.pin, hand.acceleration)
        self.robot.initialize()
        for feeder in self.feeders:
            feeder.initialize()
        self.data["sessions"].append(self.sessionRecord())
        self.writeData()
        self.addLog(f"Session {self.sessionId} started. Press h to home the arm and o to home each hand.")
        self.arrive()

    def sessionRecord(self, configChangedAfter: bool = False) -> dict:
        try:
            version = metadata.version("dpeaDPi")
        except metadata.PackageNotFoundError:
            version = "?"
        return {
            "id": self.sessionId, "startedAt": timestamp(), "simulated": self.simulated,
            "dpeaDPiVersion": version, "python": platform.python_version(), "host": socket.gethostname(),
            "configChangedAfter": configChangedAfter, "probe": self.probe, "robotConfig": deltaSetup.robotConfig(),
            "hands": {hand.name: {"pin": hand.pin, "stepsPerRevolution": self.stepsPerRevolution(hand.name)[0],
                                  "source": self.stepsPerRevolution(hand.name)[1]} for hand in HANDS},
            "limits": {"travelZ": self.limits.travelZ, "lowZoneZ": self.limits.lowZoneZ,
                       "handSafeZ": self.limits.handSafeZ},
        }

    def addLog(self, message: str) -> None:
        if message:
            self.log.append(f"{datetime.now():%H:%M:%S} {message}")

    def refuse(self, message: str) -> Result:
        self.addLog(message)
        return Result(False, message)

    def done(self, message: str) -> Result:
        self.addLog(message)
        return Result(True, message)

    def attempt(self, board: str, label: str, function: Callable[..., T], *arguments) -> tuple[bool, T | None]:
        try:
            result = function(*arguments)
        except DPiCommunicationError as error:
            self.setFault(board, label, error)
            return False, None
        except ValueError as error:          # includes pydantic ValidationError and "not ready to accept waypoints"
            self.addLog(f"{label} refused: {error}")
            return False, None
        self.clearFault(board)
        return True, result

    def call(self, board: str, label: str, function: Callable[..., T], *arguments) -> T | None:
        return self.attempt(board, label, function, *arguments)[1]

    def setFault(self, board: str, label: str, error: DPiCommunicationError) -> None:
        attempts = error.failed_attempts or 3
        operation = error.operation or label
        lcd = " If the robot LCD menu is open, close it." if board == "robot" else ""
        text = (f"Lost contact: {board} {operation} failed {attempts} times. Check the RS-485 cable and the board "
                f"power.{lcd} Press r to retry, ! to lower the pistons, q to quit.")
        if board not in self.faults:
            self.addLog(text)
        self.faults[board] = text
        self.faultPolledAt[board] = self.now()

    def clearFault(self, board: str) -> None:
        if board in self.faults:
            del self.faults[board]
            self.addLog(f"Contact back: {board}")

    def pollDue(self, board: str) -> bool:
        now = self.now()
        if board in self.faults:
            if now - self.faultPolledAt.get(board, -math.inf) < FAULT_POLL_PERIOD:
                return False
            self.faultPolledAt[board] = now
        return True

    def retry(self) -> Result:
        """r: poll every faulted board again at once"""
        if not self.faults:
            return Result(False, "No board has a fault.")
        for board in list(self.faults):
            self.faultPolledAt[board] = -math.inf
        self.robotPolledAt = -math.inf
        self.feederReadAt = -math.inf
        self.poll()
        return Result(not self.faults, "Retried.")

    # ---------------------------------------------------------------------------------
    #                                     Polling
    # ---------------------------------------------------------------------------------

    def tick(self) -> None:
        self.tickCount += 1
        if self.armHomeRequestTick is not None and self.tickCount > self.armHomeRequestTick:
            self.armHomeRequestTick = None
            self.homeArmNow()
        self.poll()
        self.checkEStop()
        self.checkJogArrival()
        self.stepActions()
        if not self.estopActive:
            self.lastSnapshot = self.snapshot()

    def poll(self) -> None:
        self.pollRobot()
        self.pollStepper()
        self.pollFeeders()

    def pollRobot(self) -> None:
        self.robotFresh = False
        now = self.now()
        if self.creeping and now - self.robotPolledAt < 0.5:
            return
        if not self.pollDue("robot"):
            return
        self.robotPolledAt = now
        ok, state = self.attempt("robot", "getRobotStatus", self.robot.getRobotStatus)
        if not ok:
            return
        ok, position = self.attempt("robot", "getCurrentPosition_RobotCoords", self.robot.getCurrentPosition_RobotCoords)
        if not ok:
            return
        self.robotState = state
        self.position = position
        if position is not None:
            self.positionReadAt = now
        self.robotFresh = True

    def pollStepper(self) -> None:
        if not self.pollDue("stepper"):
            return
        for hand in HANDS:
            ok, steps = self.attempt("stepper", "getCurrentPositionInSteps", self.stepper.getCurrentPositionInSteps,
                                     hand.pin)
            ok = ok and self.readHandStatus(hand, steps)
            if not ok:
                return

    def readHandStatus(self, hand: Hand, steps: int, fresh: bool = False) -> bool:
        """getStepperHomingState sends the same bus command as getStepperStatus. Read it only during an action or a
        home, after STOP, and every HOMING_POLL_PERIOD otherwise"""
        name = hand.name
        ok, status = self.attempt("stepper", "getStepperStatus", self.stepper.getStepperStatus, hand.pin)
        if not ok:
            return False
        homing = self.homingState[name]
        if fresh or name in self.handActions or homing == HomingState.HOMING or \
                self.now() - self.homingReadAt[name] >= HOMING_POLL_PERIOD:
            ok, homing = self.attempt("stepper", "getStepperHomingState", self.stepper.getStepperHomingState,
                                      hand.pin)
            if not ok:
                return False
            self.homingReadAt[name] = self.now()
        before = self.handSteps[name]
        if self.handAtHome[name] is not None and status.at_home != self.handAtHome[name]:
            kind = "on" if status.at_home else "off"
            moving = "" if status.stopped else " (moving)"
            self.addLog(f"{name} sensor {kind} at {steps}{moving}")
            self.edgeSerial += 1
            self.edgeLog.append({"serial": self.edgeSerial, "hand": name, "before": before, "after": steps,
                                 "kind": kind, "at": self.now()})
        self.handSteps[name] = steps
        self.handAtHome[name] = status.at_home
        self.handStopped[name] = status.stopped
        self.homingState[name] = homing
        return True

    def pollFeeders(self) -> None:
        now = self.now()
        if self.creeping:
            return
        if self.page != "FEED" and now - self.feederReadAt < FEEDER_POLL_PERIOD:
            return
        self.feederReadAt = now
        for n in range(len(self.feeders)):
            if self.pollDue(f"feeder{n}"):
                self.readFeederSensors(n)

    def readFeederSensors(self, n: int) -> dict[str, bool] | None:
        feeder = self.feeders[n]
        values = {}
        for name, function in zip(FEEDER_SENSORS, (feeder.readEntrance, feeder.readFeed_1, feeder.readFeed_2,
                                                   feeder.readExit)):
            ok, value = self.attempt(f"feeder{n}", function.__name__, function)
            if not ok:
                return None
            values[name] = bool(value)
        self.feederSensors[n] = values
        return values

    def readExit(self, n: int) -> bool | None:
        ok, value = self.attempt(f"feeder{n}", "readExit", self.feeders[n].readExit)
        if ok:
            self.feederSensors[n]["exit"] = bool(value)
        return bool(value) if ok else None

    def checkJogArrival(self) -> None:
        if not self.jogPending or not self.robotFresh:
            return
        if self.robotState in (STATE_PREPARING, STATE_MOVING):
            self.jogSeenMoving = True
            return
        if self.robotState != STATE_STOPPED:
            self.jogPending = False
            return
        if not self.jogSeenMoving and self.now() - self.jogSentAt < SEND_SETTLE:
            return
        self.jogPending = False
        self.lastJogEnd = self.now()
        target, position = self.lastTarget, self.position
        if target is not None and position is not None and \
                max(abs(a - b) for a, b in zip(target, position)) > ARRIVAL_TOLERANCE:
            self.addLog(f"The board did not reach the target (dropped waypoint?): target {target[0]:.1f} "
                        f"{target[1]:.1f} {target[2]:.1f}, now {self.positionText()}")
            self.lastTarget = tuple(position)

    def stepActions(self) -> None:
        if self.armAction is not None:
            if self.handMoving() and not self.estopActive:
                self.armAction.cancel(self)
                self.addLog("A hand started to move: the go-to stops after the current segment.")
            if self.armAction.step(self):
                self.armAction = None
        for name, action in list(self.handActions.items()):
            if "stepper" not in self.faults and action.step(self):
                self.handActions.pop(name, None)
        for n, action in list(self.feederActions.items()):
            if action.step(self):
                self.feederActions.pop(n, None)
        if self.busAction is not None and self.busAction.step(self):
            self.busAction = None

    # ---------------------------------------------------------------------------------
    #                              E-Stop and snapshots
    # ---------------------------------------------------------------------------------

    def snapshot(self) -> dict:
        return {
            "time": round(self.now(), 3), "robotState": self.robotStateName(),
            "position": list(self.position) if self.position is not None else None,
            "hands": {hand.name: {"steps": self.handSteps[hand.name], "homingState": self.homingState[hand.name].name,
                                  "stopped": self.handStopped[hand.name]} for hand in HANDS},
            "solenoids": self.solenoidRecord(),
        }

    def checkEStop(self) -> None:
        if not self.robotFresh:
            return
        if self.robotState == STATE_ESTOP and not self.estopActive:
            self.estopActive = True
            self.estopSnapshots = {"before": self.lastSnapshot or self.snapshot(), "at": self.snapshot()}
            self.cancelAll()
            for hand in HANDS:
                self.call("stepper", "decelerateToAStop", self.stepper.decelerateToAStop, hand.pin)
                self.homedThisSession[hand.name] = False
            self.pistonsOff()
            self.addLog("E-Stop: arm stopped, hands stopped, pistons down. Home both hands again (o).")
        elif self.robotState != STATE_ESTOP and self.estopActive:
            self.estopActive = False
            self.estopSnapshots["after"] = self.snapshot()
            self.addLog("E-Stop released. Press h to home the arm.")

    def toggleSimEStop(self) -> Result:
        """E (sim only): press or release the simulated E-Stop"""
        controls = getattr(self.robot, "controls", None)
        if not self.simulated or controls is None:
            return Result(False, "")
        if getattr(self.robot, "estop_pressed", False):
            controls.release_estop()
            return self.done("Simulated E-Stop released")
        controls.press_estop()
        return self.done("Simulated E-Stop pressed")

    # ---------------------------------------------------------------------------------
    #                              State for the screen
    # ---------------------------------------------------------------------------------

    def robotStateName(self) -> str:
        return ROBOT_STATE_NAMES.get(self.robotState, "unknown") if self.robotState is not None else "unknown"

    def positionText(self) -> str:
        p = self.position
        return "unknown" if p is None else f"{p.x:.1f} {p.y:.1f} {p.z:.1f}"

    def banner(self) -> str:
        if self.estopActive:
            return ROBOT_BANNERS[STATE_ESTOP]
        if self.armHomeRequestTick is not None:
            return "Homing the arm. Press the E-Stop to abort."
        for board in BOARDS:
            if board in self.faults:
                return self.faults[board]
        if self.robotState in ROBOT_BANNERS:
            return ROBOT_BANNERS[self.robotState]
        if self.writeError:
            return f"NOT SAVED: {self.writeError}"
        return ""

    def positionAge(self) -> float | None:
        return None if self.positionReadAt is None else self.now() - self.positionReadAt

    @property
    def selectedHand(self) -> Hand:
        return HANDS[self.handIndex]

    @property
    def currentItem(self) -> Item:
        return ITEMS[self.itemIndex]

    def currentSample(self) -> Sample | None:
        item = self.currentItem
        return item.samples[self.sampleIndex] if self.sampleIndex < item.repeats else None

    def sampleLabel(self, item: Item, index: int) -> str:
        return item.samples[index].label if index < item.repeats else f"extra {index - item.repeats + 1}"

    def sampleName(self, item: Item, index: int) -> str:
        return f"{item.id} {self.sampleLabel(item, index)}".strip()

    def stepsPerRevolution(self, hand: str) -> tuple[float, str]:
        handModel = self.model.hands.get(hand) if hasattr(self, "model") else None
        if handModel is not None and handModel.stepsPerRevolution:
            return handModel.stepsPerRevolution, handModel.stepsSource
        return float(HANDS_BY_NAME[hand].defaultStepsPerRevolution), "default"

    def clockDegrees(self, hand: str) -> float | None:
        """clock degrees of a hand, only after HF twelve and a home in this session"""
        if not self.homedThisSession[hand]:
            return None
        return teachReport.clockDegrees(self.model, hand, self.handSteps[hand])

    def degreesFromHome(self, hand: str) -> float | None:
        if not self.homedThisSession[hand]:
            return None
        revolution = self.stepsPerRevolution(hand)[0]
        return 360.0 * (self.handSteps[hand] % revolution) / revolution

    def busy(self) -> list[str]:
        names = []
        if self.armAction is not None:
            names.append(f"{self.armAction.name} for {self.armAction.itemId or self.armAction.label}")
        for action in [*self.handActions.values(), *self.feederActions.values(),
                       *([self.busAction] if self.busAction else [])]:
            names.append(f"{action.name} for {action.itemId or 'no item'}")
        return names

    def anythingMoves(self) -> bool:
        return bool(self.busy()) or self.handMoving() or self.robotState in (STATE_PREPARING, STATE_MOVING)

    # ---------------------------------------------------------------------------------
    #                           Heights, held object, model
    # ---------------------------------------------------------------------------------

    def dropOf(self, held: str | None) -> float:
        """heldDrop of section 0.5. A bad number from the data file gives the default, never a lower guard"""
        model = self.model
        if held == "block" and self.probe == "block":
            return teachReport.safeHeldDrop(teachReport.probeLength(model, "block"), "block")
        if held == "block":
            return teachReport.safeHeldDrop(model.clearPitch, "block")
        if held == "pointer":
            return teachReport.safeHeldDrop(teachReport.probeLength(model, "pointer"), "pointer")
        return 0.0

    @property
    def magnetMayHold(self) -> bool:
        """the magnet is on, or a failed call left its state unknown"""
        return self.magnetOn or "magnet" in self.unknownOutputs

    @property
    def heldDrop(self) -> float:
        return self.dropOf(self.held if self.magnetMayHold else "nothing")

    @property
    def effectiveTravelZ(self) -> float:
        return max(self.limits.travelZ, self.handSafeZ + self.heldDrop + 10)

    def refreshModel(self) -> None:
        self.model = teachReport.buildModel(self.data)
        zClear = self.model.zClearBare
        self.handSafeZ = max(self.limits.handSafeZ, zClear + 10) if zClear is not None else self.limits.handSafeZ
        self.quickLine = teachReport.quickCheck(self.model, self.currentItem.id)

    def holds(self, held: str) -> bool:
        if held == "nothing":
            return not self.magnetOn
        if not self.magnetOn:
            return False
        if held == "pointer" and self.probe == "block":
            return self.held in ("block", "pointer")
        return self.held == held

    def headRadius(self) -> float:
        model = self.model
        radius = model.headRadius if self.magnetMayHold and self.held != "nothing" else model.headRadiusBare
        radius = radius or model.headRadiusBare or OLD_HEAD_RADIUS
        return max(radius, model.rCorner or 0.0)

    def handMoving(self) -> bool:
        return not all(self.handStopped.values()) or self.now() - self.lastHandCommandAt < HAND_COMMAND_GAP

    # ---------------------------------------------------------------------------------
    #                                  Keep-out zones (G12)
    # ---------------------------------------------------------------------------------

    def oldToRobot(self, r: float, theta: float, z: float | None) -> tuple[float, float, float | None]:
        offset = self.model.rfOffset or (0.0, 0.0, 0.0)
        x, y = fromPolar(r, theta)
        return x - offset[0], y - offset[1], None if z is None else z - offset[2]

    def zones(self) -> list[Zone]:
        model = self.model
        zones: list[Zone] = []
        clearance = self.headRadius() + 10.0
        for name in ("P0", "P1", "P2", "T90"):
            faces = model.zoneFaces.get(name) or ()
            if faces:
                for face in faces:
                    zones.append(Zone(name, "taught faces", "disc", (face,), clearance))
                for a, b in zip(faces, faces[1:]):
                    zones.append(Zone(name, "taught faces", "wall", (a, b), clearance))
            elif name in OLD_POLES:
                r, theta, _ = OLD_POLES[name]
                ax, ay, _ = self.oldToRobot(r - 80, theta, None)
                bx, by, _ = self.oldToRobot(700, theta, None)
                zones.append(Zone(name, "old pole wall", "wall", ((ax, ay), (bx, by)), 0.0))
        for angle in (90, 210, 330):
            if angle == 90 and model.zoneFaces.get("T90"):
                continue
            zones.append(Zone(f"tower {angle}", "tower keep-out", "disc", (fromPolar(TOWER_RADIUS, angle),),
                              TOWER_KEEP_OUT))
        for n, hull in model.feederHulls.items():
            top = model.feederHullTopZ.get(n)
            if hull and top is not None:
                zones.append(Zone(f"F{n}", "feeder outline", "polygon", tuple(hull), clearance,
                                  top + 10 + self.heldDrop))
        return zones

    def zoneRefusal(self, start: Sequence[float], end: Sequence[float], jog: bool) -> str | None:
        """G12 for one move from start to end, robot XYZ"""
        a, b = (start[0], start[1]), (end[0], end[1])
        if a == b and end[2] >= start[2]:
            return None
        exempt = self.currentItem.zone if jog and self.currentItem.id.endswith(".touch") else None
        for zone in self.zones():
            if exempt and (zone.name == exempt or (exempt == "T90" and zone.name == "tower 90")):
                continue
            if zone.topZ is not None and min(start[2], end[2]) >= zone.topZ:
                continue
            if jog:
                endDistance = zoneDistance(zone, b, b)
                crossesWall = zone.kind == "wall" and zone.radius == 0 and zoneDistance(zone, a, b) < 0.5
                hit = crossesWall or (endDistance < 0 and endDistance <= zoneDistance(zone, a, a))
            else:
                hit = zoneDistance(zone, a, b) < 0.5 or zoneDistance(zone, b, b) < 10.0
            if hit:
                return f"Path passes {zone.name} ({zone.source}). Use jog."
        return None

    def handsUnderHead(self, x: float, y: float) -> str | None:
        """G14: the name of a stopped hand whose outline overlaps the head circle"""
        radius = self.headRadius() + 10.0
        for hand in HANDS:
            if not self.homedThisSession[hand.name]:
                continue
            steps = self.handSteps[hand.name]
            overlap = teachReport.handOverlapsCircle(self.model, hand.name, steps, x, y, radius)
            if overlap:
                return f"The {hand.name} hand is under the head. Move it with a."
            located = teachReport.handRobotAngle(self.model, hand.name, steps) is not None and self.model.axis
            if overlap is None and located:
                # The HR fit places the hand, but the outline is not known. Refuse, as G14 cannot clear the spot
                prefix = teachReport.HAND_PREFIX[hand.name]
                return (f"The {hand.name} hand outline is unknown. Enter KB.{prefix}Length and KB.{prefix}Width, "
                        "or stay above the hand safe height.")
        return None

    # ---------------------------------------------------------------------------------
    #                                Arm guards and moves
    # ---------------------------------------------------------------------------------

    def armBlocked(self) -> str | None:
        """G10 and the busy rule for every arm move"""
        if self.estopActive:
            return ROBOT_BANNERS[STATE_ESTOP]
        if "robot" in self.faults:
            return self.faults["robot"]
        if self.armHomeRequestTick is not None:
            return "Homing the arm. Press the E-Stop to abort."
        if self.armAction is not None:
            return f"Busy: {self.armAction.name}. Press space to cancel."
        return None

    def stateAdvice(self, state: int | None) -> str:
        if state in ROBOT_BANNERS:
            return ROBOT_BANNERS[state]
        if state in (STATE_PREPARING, STATE_MOVING):
            return "The arm is moving. Wait until it stops."
        return f"The arm is {ROBOT_STATE_NAMES.get(state, 'in an unknown state')}."

    def readStoppedPosition(self) -> tuple[Position | None, str | None]:
        ok, state = self.attempt("robot", "getRobotStatus", self.robot.getRobotStatus)
        if not ok:
            return None, self.faults.get("robot", "getRobotStatus failed")
        self.robotState = state
        if state != STATE_STOPPED:
            return None, self.stateAdvice(state)
        ok, position = self.attempt("robot", "getCurrentPosition_RobotCoords", self.robot.getCurrentPosition_RobotCoords)
        if not ok:
            return None, self.faults.get("robot", "getCurrentPosition_RobotCoords failed")
        if position is None:
            return None, "The arm position is unknown. Press h to home."
        self.position = position
        self.positionReadAt = self.now()
        return position, None

    def trustedPosition(self) -> Position | None:
        """the last read position, or None while the robot board has a fault and it can be stale"""
        return None if "robot" in self.faults else self.position

    def lastTargetForG1(self) -> tuple[float, float, float] | None:
        if self.lastTarget is not None:
            return self.lastTarget
        return tuple(self.position) if self.position is not None else None

    def boardRefusal(self, target: tuple[float, float, float], previous: tuple[float, float, float] | None) \
            -> str | None:
        """G1: the board rules for one waypoint"""
        refusal = deltaSetup.reachRefusal(*target)
        if refusal is not None:
            return refusal
        if previous is not None and not deltaSetup.movesAtLeastOneStep(previous, target):
            return "moves less than one motor step"
        return None

    def handMoveRefusal(self, z: float) -> str | None:
        """G4"""
        limit = self.handSafeZ + self.heldDrop
        if z < limit and (self.handActions or self.handMoving()):
            return f"A hand is moving. The arm may not go below Z {limit:.1f} until both hands stop."
        return None

    def sendWaypoint(self, target: tuple[float, float, float], speed: float) -> bool:
        """send one waypoint. A refusal (the E-Stop race) or a comm fault returns False and is logged"""
        try:
            self.robot.addWaypoint_RobotCoords(target[0], target[1], target[2], speed)
        except DPiCommunicationError as error:
            self.setFault("robot", "addWaypoint_RobotCoords", error)
            self.lastTarget = target          # the board may have taken it: the guards must see the low Z
            return False
        except ValueError:
            ok, state = self.attempt("robot", "getRobotStatus", self.robot.getRobotStatus)
            name = ROBOT_STATE_NAMES.get(state, "unknown") if ok else "unknown"
            self.addLog(f"The robot refused the waypoint ({name})")
            return False
        self.clearFault("robot")
        self.lastTarget = target
        return True

    def jogArm(self, alongX: int, alongY: int, alongZ: int) -> Result:
        """arrow keys, w and s on the ARM page (spec 3.6)"""
        if self.now() - self.lastJogEnd < JOG_REPEAT_GAP or self.jogPending:
            return Result(False, "")
        refusal = self.armBlocked()
        if refusal:
            return self.refuse(refusal)
        position, refusal = self.readStoppedPosition()
        if position is None:
            return self.refuse(refusal or "The arm position is unknown.")
        step, speed = ARM_JOG_STEPS[self.armStepIndex]
        x, y, z = position
        if self.polarJog and (alongX or alongY):
            r, theta = toPolar(position)
            if r < 1:
                return self.refuse("Too close to the center for a polar jog. Use xy (p).")
            r += alongY * step
            theta = math.radians(theta) - alongX * step / r
            x, y = r * math.cos(theta), r * math.sin(theta)
        else:
            x += alongX * step
            y += alongY * step
        z += alongZ * step
        target = roundPoint((x, y, z))
        refusal = self.jogRefusal(position, target, bool(alongX or alongY))
        if refusal:
            return self.refuse(refusal)
        if not self.sendWaypoint(target, speed):
            return Result(False, "The waypoint was not sent.")
        self.jogPending, self.jogSentAt, self.jogSeenMoving = True, self.now(), False
        return Result(True, f"Jog to {target[0]:.1f} {target[1]:.1f} {target[2]:.1f}")

    def jogRefusal(self, position: Sequence[float], target: tuple[float, float, float], horizontal: bool) \
            -> str | None:
        lowest = min(position[2], target[2])
        if lowest < self.limits.lowZoneZ and self.armStepIndex > 2:
            return f"Low zone: use step 1 to 3 below Z {self.limits.lowZoneZ:g}."
        if horizontal and lowest < self.effectiveTravelZ and self.armStepIndex > 3:
            return "Below travel height: use step 1 to 4."
        refusal = self.boardRefusal(target, self.lastTargetForG1())
        if refusal:
            return refusal
        refusal = self.handMoveRefusal(target[2]) or self.zoneRefusal(position, target, jog=True)
        if refusal:
            return refusal
        if target[2] < self.handSafeZ + self.heldDrop:
            return self.handsUnderHead(target[0], target[1])
        return None

    def setArmStep(self, index: int) -> Result:
        self.armStepIndex = max(0, min(index, len(ARM_JOG_STEPS) - 1))
        step, speed = ARM_JOG_STEPS[self.armStepIndex]
        return Result(True, f"Jog {step:g} mm at {speed:g} mm/s")

    def togglePolar(self) -> Result:
        self.polarJog = not self.polarJog
        return Result(True, "polar jog" if self.polarJog else "xy jog")

    def homeArm(self) -> Result:
        """h: confirm, then the blocking home on the next tick (spec 3.11)"""
        if self.estopActive:
            return self.refuse(ROBOT_BANNERS[STATE_ESTOP])
        if self.handActions or self.feederActions or not all(self.handStopped.values()):
            return self.refuse("Stop the hands first (space).")
        if self.armAction is not None:
            return self.refuse(f"Busy: {self.armAction.name}. Press space to cancel.")
        return self.ask("Home the arm? It moves up to its switches. A held block or a head next to a structure can "
                        "catch. (y/n)", self.answerHomeArm)

    def answerHomeArm(self, yes: object) -> Result:
        if not yes:
            return Result(False, "Arm home canceled.")
        self.armHomeRequestTick = self.tickCount + 1
        return Result(True, "Homing the arm. Press the E-Stop to abort.")

    def homeArmNow(self) -> bool:
        self.addLog("Homing the arm")
        homed = self.call("robot", "homeRobot", self.robot.homeRobot, True)
        if homed:
            self.homeCount += 1
            self.lastTarget = HOME_POSE
            self.jogPending = False
            self.addLog(f"Arm homed (home {self.homeCount} of this session)")
            return True
        self.addLog("Arm homing failed. Check the E-Stop and the limit switches.")
        return False

    # ---------------------------------------------------------------------------------
    #                                 Go to a point (3.7)
    # ---------------------------------------------------------------------------------

    def sampleSurfaceZ(self, sample: dict) -> float | None:
        arm = sample.get("arm") if isinstance(sample.get("arm"), dict) else None
        if arm is None or arm.get("z") is None:
            return None
        return arm["z"] - self.surfaceDropOf(sample.get("held"))

    def surfaceDropOf(self, held: str | None) -> float:
        """the held length below the magnet face when a sample was saved. Unlike dropOf, an unknown length gives
        the smallest sane length, so a go-to never stops below the real surface"""
        model = self.model
        if held == "block" and self.probe == "block":
            return teachReport.surfaceHeldDrop(teachReport.probeLength(model, "block"), "block")
        if held == "block":
            return teachReport.surfaceHeldDrop(model.clearPitch, "block")
        if held == "pointer":
            return teachReport.surfaceHeldDrop(teachReport.probeLength(model, "pointer"), "pointer")
        return 0.0

    def lastSavedSample(self, itemId: str) -> dict | None:
        samples = [s for s in self.samplesOf(itemId) if not s.get("skipped") and isinstance(s.get("arm"), dict)]
        return samples[-1] if samples else None

    def nominalTarget(self, item: Item, index: int) -> tuple[str, float, float, float | None, float,
                                                               tuple[float, float, float] | None] | str:
        """(label, x, y, z, hover, offset applied) of a sample, or the refusal text"""
        sample = item.samples[index] if index < item.repeats else None
        label = self.sampleName(item, index)
        computed = self.computedNominal(item, sample, index)
        if isinstance(computed, str) or computed is not None:
            return computed if isinstance(computed, str) else (label, *computed, None)
        if sample is not None and sample.nominal is not None:
            return self.convertNominal(label, sample.nominal)
        if item.id.endswith(".drift") or item.id in ("TIME.fastRepeat", "RF.pointer", "RF.repeat", "RF.rehome"):
            r0 = self.lastSavedSample("RF.ref")
            reference = next((s for s in reversed(self.samplesOf("RF.ref")) if s.get("index") == 1 and
                              not s.get("skipped")), None)
            reference = reference or r0
            if reference is not None:
                return label + " (R0)", reference["arm"]["x"], reference["arm"]["y"], \
                    self.sampleSurfaceZ(reference), 15.0, None
        last = self.lastSavedSample(item.id)
        if last is not None:
            return label + " (last sample)", last["arm"]["x"], last["arm"]["y"], self.sampleSurfaceZ(last), 15.0, None
        return "No target for this item. Use G."

    def convertNominal(self, label: str, nominal: Nominal):
        if nominal.userCoords:
            if self.model.rfOffset is None:
                return "Save RF.offset first"
            x, y, z = self.oldToRobot(nominal.r, nominal.theta, nominal.z)
            return label, x, y, z, nominal.hover, self.model.rfOffset
        x, y = fromPolar(nominal.r, nominal.theta)
        return label, x, y, nominal.z, nominal.hover, None

    def computedNominal(self, item: Item, sample: Sample | None, index: int):
        model = self.model
        if item.id.startswith("DIAL.r") and sample is not None and sample.nominal is not None:
            x, y = fromPolar(sample.nominal.r, sample.nominal.theta)
            return x, y, self.dialZ(x, y), sample.nominal.hover
        if item.id == "HR.cap":
            x, y = model.axis or (0.0, 0.0)
            return x, y, None, 30.0
        if item.feeder is not None and item.id.endswith(".surface") and sample is not None:
            pick = model.feeders[item.feeder].pick
            if pick is None:
                return "Save F{}.pick first: the surface targets come from it.".format(item.feeder)
            r, theta = toPolar(pick)
            theta += (0.0, 1.0, -1.0)[min(index, 2)] * math.degrees(50.0 / r)
            x, y = fromPolar(r - 50.0 if index == 0 else r, theta)
            return x, y, pick[2] - 30.0, 30.0
        if item.site is not None and sample is not None and (sample.along is not None or item.id.endswith(".place")):
            return self.siteNominal(item, sample, index)
        return None

    def dialZ(self, x: float, y: float) -> float | None:
        z = teachReport.dialZ(self.model, x, y)
        if z is not None:
            return z
        samples = [s for itemId in ("DIAL.r150", "DIAL.r250", "DIAL.r330", "DIAL.r450")
                   for s in self.samplesOf(itemId) if not s.get("skipped") and isinstance(s.get("arm"), dict)]
        samples.sort(key=lambda s: s.get("savedAt", ""))
        return self.sampleSurfaceZ(samples[-1]) if samples else None

    def siteEnds(self, n: int) -> tuple[tuple[float, float, float], tuple[float, float, float]] | str:
        site = self.model.sites[n]
        if site.inner is not None and site.outer is not None:
            return site.inner, site.outer
        if self.model.rfOffset is None:
            return "Save RF.offset first"
        (ri, ti, zi), (ro, to, zo) = OLD_SITE_LINES[n]
        inner = self.oldToRobot(ri - 15, ti, zi - 30)
        outer = self.oldToRobot(ro + 15, to, zo - 30)
        return (inner[0], inner[1], inner[2]), (outer[0], outer[1], outer[2])

    def siteNominal(self, item: Item, sample: Sample, index: int):
        n = item.site
        ends = self.siteEnds(n)
        if isinstance(ends, str):
            return ends
        inner, outer = ends
        length = math.dist(inner[:2], outer[:2])
        if length < 1:
            return f"S{n}.ends are too close together."
        ux, uy = (outer[0] - inner[0]) / length, (outer[1] - inner[1]) / length
        if item.id.endswith(".place"):
            along = 0.05 if index == 0 else 0.95
            x, y = inner[0] + along * length * ux, inner[1] + along * length * uy
            z = self.model.sites[n].surfaceZ(x, y)
            return x, y, z if z is not None else inner[2], 30.0
        width = next((s.get("value") for s in self.samplesOf(f"S{n}.size")
                      if s.get("index") == 0 and isinstance(s.get("value"), (int, float))), None)
        c = max(width / 2 - 5, 3.0) if width is not None else 10.0
        along, across = sample.along or 0.0, sample.across or 0
        x = inner[0] + along * length * ux - across * c * uy
        y = inner[1] + along * length * uy + across * c * ux
        return x, y, inner[2], 15.0

    def goToCurrent(self) -> Result:
        """g on the ARM page"""
        item = self.currentItem
        target = self.nominalTarget(item, self.sampleIndex)
        if isinstance(target, str):
            return self.refuse(target)
        label, x, y, z, hover, offset = target
        startBlocked = item.id.endswith(".touch")
        return self.startGoTo(label, (x, y), z, hover, offset, startBlocked)

    def promptGoTo(self) -> Result:
        """G on the ARM page"""
        return self.ask("Target (x y z | p r theta z | ITEM.ID[#k] | front):", self.goToTyped, kind="text")

    def goToTyped(self, text: object) -> Result:
        words = str(text).strip().split()
        try:
            if not words:
                return Result(False, "No target.")
            if words[0] == "front":
                x, y = fromPolar(*FRONT_TARGET)
                return self.startGoTo("front", (x, y), None, 0.0, None)
            if words[0] == "p" and len(words) == 4:
                r, theta, z = (float(word) for word in words[1:])
                if not all(math.isfinite(value) and abs(value) <= WIRE_LIMIT for value in (r, theta, z)):
                    return self.refuse(f"Cannot read the target: {text}")
                x, y = fromPolar(r, theta)
                return self.startGoTo(f"p {words[1]} {words[2]}", (x, y), z, 15.0, None)
            if len(words) == 3:
                x, y, z = (float(word) for word in words)
                if not all(math.isfinite(value) and abs(value) <= WIRE_LIMIT for value in (x, y, z)):
                    return self.refuse(f"Cannot read the target: {text}")
                return self.startGoTo(f"x {x:g} y {y:g}", (x, y), z, 15.0, None)
        except ValueError:
            return self.refuse(f"Cannot read the target: {text}")
        itemId, _, number = words[0].partition("#")
        if itemId not in ITEMS_BY_ID or len(words) != 1:
            return self.refuse(f"Cannot read the target: {text}")
        samples = [s for s in self.samplesOf(itemId) if not s.get("skipped") and isinstance(s.get("arm"), dict)]
        try:
            sample = samples[int(number) - 1] if number else samples[-1]
        except (ValueError, IndexError):
            return self.refuse(f"{itemId} has no saved sample {number or ''}".strip())
        return self.startGoTo(f"{itemId} {sample.get('label', '')}", (sample["arm"]["x"], sample["arm"]["y"]),
                              self.sampleSurfaceZ(sample), 15.0, None)

    def planGoTo(self, targetXY: tuple[float, float], z: float | None, hover: float,
                 speed: float = TRAVEL_SPEED, start: Sequence[float] | None = None) -> list[Segment] | str:
        if start is None:
            position, refusal = self.readStoppedPosition()
            if position is None:
                return refusal or "The arm position is unknown."
            start = position
        stopZ = None if z is None else z + hover + self.heldDrop
        travelZ = self.effectiveTravelZ
        segments = planPath(start, targetXY, stopZ, travelZ, self.limits.lowZoneZ, speed)
        return self.pathRefusal(start, segments) or segments

    def pathRefusal(self, start: Sequence[float], segments: Sequence[Segment]) -> str | None:
        """G1, G4 and G12 for every segment of a planned go-to"""
        travelZ = self.effectiveTravelZ
        previous = self.lastTargetForG1() or roundPoint(start)
        for k, segment in enumerate(segments):
            point = (segment.x, segment.y, segment.z)
            where = f"segment {k + 1} ({point[0]:.1f} {point[1]:.1f} {point[2]:.1f})"
            refusal = self.boardRefusal(point, previous)
            if refusal is not None:
                if abs(point[2] - roundToWire(travelZ)) < 0.05 and refusal.startswith("above the reachable ceiling"):
                    return f"Travel height {travelZ:.1f} is not reachable here: the hands are too tall for this path."
                return f"{where}: {refusal}"
            refusal = self.handMoveRefusal(point[2]) or self.zoneRefusal(previous, point, jog=False)
            if refusal is not None:
                return f"{where}: {refusal}"
            previous = point
        return None

    def startGoTo(self, label: str, targetXY: tuple[float, float], z: float | None, hover: float,
                  offset: tuple[float, float, float] | None, startBlocked: bool = False) -> Result:
        refusal = self.armBlocked()
        if refusal:
            return self.refuse(refusal)
        segments = self.planGoTo(targetXY, z, hover)
        if isinstance(segments, str):
            return self.refuse(f"Start point blocked: {segments}. Pick a start with jog." if startBlocked else segments)
        end = segments[-1] if segments else None
        if end is not None and end.z < self.handSafeZ + self.heldDrop:
            refusal = self.handsUnderHead(end.x, end.y)
            if refusal:
                return self.refuse(f"Start point blocked: {refusal}. Pick a start with jog." if startBlocked
                                   else refusal)
        if not segments:
            return self.refuse(f"The arm is already at {label}.")
        stop = f"Arm stops {hover:g} mm ABOVE the point." if z is not None and end.leg == "E" else \
            f"Arm stops at the travel height Z {end.z:.1f}."
        offsetText = f"({offset[0]:.1f}, {offset[1]:.1f}, {offset[2]:.1f})" if offset else "none"
        heldText = f" Holding a {self.held}: its bottom stops {hover:g} mm above the point." \
            if self.magnetOn and self.held != "nothing" and z is not None else ""
        text = (f"Go to {label}: {describePath(self.position.z if self.position else end.z, segments)}. {len(segments)} segments. {stop} Offset applied: "
                f"{offsetText}.{heldText} (y/n)")
        item, index = self.currentItem, self.sampleIndex

        def answer(yes: object) -> Result:
            if not yes:
                return Result(False, "Go-to canceled.")
            refusal = self.armBlocked()
            if refusal:
                return self.refuse(refusal)
            self.armAction = GoToAction(label, list(segments), item.id, index)
            return self.done(f"Go to {label}: {len(segments)} segments")

        return self.ask(text, answer)

    # ---------------------------------------------------------------------------------
    #                                  Hands (3.8)
    # ---------------------------------------------------------------------------------

    def selectHand(self, delta: int) -> Result:
        self.handIndex = (self.handIndex + delta) % len(HANDS)
        return Result(True, f"{self.selectedHand.name} hand")

    def setHandStep(self, index: int) -> Result:
        self.handStepIndex = max(0, min(index, len(HAND_JOG_STEPS) - 1))
        return Result(True, "")

    def toggleHandUnit(self) -> Result:
        self.handUnitDegrees = not self.handUnitDegrees
        return Result(True, "jog unit deg" if self.handUnitDegrees else "jog unit steps")

    def handJogSteps(self, hand: Hand) -> tuple[int, bool]:
        revolution = self.stepsPerRevolution(hand.name)[0]
        if self.handUnitDegrees:
            steps = max(1, round(HAND_JOG_DEGREES[self.handStepIndex] * revolution / 360))
        else:
            steps = HAND_JOG_STEPS[self.handStepIndex]
        quarter = int(revolution // 4)
        return min(steps, quarter), steps > quarter

    def restoreHandMotion(self, hand: Hand) -> bool:
        ok = self.handCommand(hand, "setSpeedInStepsPerSecond", self.stepper.setSpeedInStepsPerSecond, hand.pin,
                              hand.jogSpeed)
        return ok and self.handCommand(hand, "setAccelerationInStepsPerSecondPerSecond",
                                       self.stepper.setAccelerationInStepsPerSecondPerSecond, hand.pin,
                                       hand.acceleration)

    def handCommand(self, hand: Hand, label: str, function: Callable, *arguments) -> bool:
        ok, _ = self.attempt("stepper", label, function, *arguments)
        self.lastHandCommandAt = self.now()
        return ok

    def handBlocked(self, hands: Sequence[Hand]) -> str | None:
        if self.estopActive:
            return ROBOT_BANNERS[STATE_ESTOP]
        if "stepper" in self.faults:
            return self.faults["stepper"]
        if self.armAction is not None or self.armHomeRequestTick is not None or self.robotState != STATE_STOPPED:
            return "Wait until the arm stops."
        for hand in hands:
            if hand.name in self.handActions:
                return f"Busy: {self.handActions[hand.name].name} of the {hand.name} hand. Wait or press space."
            if not self.handStopped[hand.name]:
                return f"The {hand.name} hand is moving. Wait or press space."
        return None

    def raisedFeederQuestion(self, hands: Sequence[Hand]) -> str | None:
        """G13"""
        names = " and ".join(hand.name for hand in hands)
        bypass = self.sampleIndex if self.currentItem.id == "KNOCK.feederPass" else None
        for n in range(len(self.feeders)):
            if n == bypass:
                continue
            exit = self.readExit(n)
            raised = self.up[n] or n in self.feederActions or f"up{n}" in self.unknownOutputs or exit is not False
            if raised and not self.feederGapClear(n):
                return (f"Feeder {n} has a raised block. The {names} hand can hit it. Lower the pistons (U) first? "
                        "(y = lower and move, n = cancel)")
        return None

    def feederGapClear(self, n: int) -> bool:
        """G13: a raised block of feeder n cannot reach a hand"""
        gap = self.model.feederGaps.get(n)
        bypass = self.currentItem.id == "KNOCK.feederPass" and self.sampleIndex == n
        return bypass or (gap is not None and gap >= 5)

    def lowerForHands(self) -> bool:
        """y to G13: stop the feeder cycles, then lower every up piston"""
        for action in self.feederActions.values():
            action.cancel(self)
        self.feederActions.clear()
        return self.allUpPistonsDown().ok

    def feederRaiseRefusal(self, n: int) -> str | None:
        """G13 the other way: no raise of feeder n while a hand moves"""
        if (self.handActions or self.handMoving()) and not self.feederGapClear(n):
            return "Stop the hands first (space)."
        return None

    def lowArmQuestion(self, moves: dict[str, tuple[float, float]]) -> str | None:
        """G5: ask when the arm is low, unless the swept hand outlines miss the head (G14)"""
        limit = self.handSafeZ + self.heldDrop
        position = self.trustedPosition()
        lastZ = self.lastTarget[2] if self.lastTarget is not None else math.inf
        if position is not None and min(position.z, lastZ) >= limit:
            return None
        if position is not None:
            radius = self.headRadius() + 10.0
            overlaps = [teachReport.handSweepOverlapsCircle(self.model, name, start, end, position.x, position.y,
                                                            radius) if self.homedThisSession[name] else None
                        for name, (start, end) in moves.items()]
            if all(overlap is False for overlap in overlaps):
                return None
        where = f"at Z {min(position.z, lastZ):.1f}" if position is not None else "position unknown"
        return (f"The arm is {where}, below the hand safe height {limit:.1f}. A hand can hit the head. Move the hand "
                "anyway? (y/n)")

    def handMove(self, hands: Sequence[Hand], moves: dict[str, tuple[float, float]], start: Callable[[], Result],
                 confirm: str | None = None) -> Result:
        """every hand move: G10, G5, G13, then the questions in turn, then start"""
        refusal = self.handBlocked(hands)
        if refusal:
            return self.refuse(refusal)
        steps: list[tuple[str, Callable[[], bool]]] = []
        raised = self.raisedFeederQuestion(hands)
        if raised:
            steps.append((raised, self.lowerForHands))
        low = self.lowArmQuestion(moves)
        if low:
            steps.append((low, lambda: True))
        if confirm:
            steps.append((confirm, lambda: True))

        def run(index: int) -> Result:
            if index == len(steps):
                refusal = self.handBlocked(hands)
                return self.refuse(refusal) if refusal else start()
            text, onYes = steps[index]

            def answer(yes: object) -> Result:
                if not yes:
                    return Result(False, "Hand move canceled.")
                if not onYes():
                    return self.refuse("Hand move canceled: the pistons did not go down.")
                return run(index + 1)

            return self.ask(text, answer)

        return run(0)

    def jogHand(self, direction: int) -> Result:
        """right, left on the HANDS page"""
        hand = self.selectedHand
        if hand.name in self.handActions or not self.handStopped[hand.name]:
            return self.refuse(f"The {hand.name} hand is moving. Wait or press space.")
        homing = self.call("stepper", "getStepperHomingState", self.stepper.getStepperHomingState, hand.pin)
        if homing is None:
            return self.refuse(self.faults.get("stepper", "getStepperHomingState failed"))
        self.homingState[hand.name] = homing
        if homing in (HomingState.HOMING, HomingState.HOME_ERROR):
            return self.refuse(f"The board drops every move after a failed home. Home the {hand.name} hand with o.")
        steps, clamped = self.handJogSteps(hand)
        signed = direction * steps
        current = self.handSteps[hand.name]

        def start() -> Result:
            if not self.homedThisSession[hand.name]:
                self.addLog("not homed this session: angles are unknown")
            if clamped:
                self.addLog(f"Jog clamped to a quarter turn ({steps} steps)")
            ok = self.restoreHandMotion(hand) and self.handCommand(
                hand, "moveToRelativePositionInSteps", self.stepper.moveToRelativePositionInSteps, hand.pin, signed,
                False)
            return Result(ok, f"{hand.name} jog {signed:+d} steps" if ok else "The jog was not sent.")

        return self.handMove([hand], {hand.name: (current, current + signed)}, start)

    def handTargetSteps(self, hand: Hand, text: str) -> int | str:
        name = hand.name
        text = text.strip()
        try:
            fromHome = text.startswith("h")
            degrees = float(text[1:] if fromHome else text)
        except ValueError:
            return f"Cannot read the angle: {text}"
        if not math.isfinite(degrees) or abs(degrees) > 3600:
            return f"Cannot read the angle: {text}"
        if not self.homedThisSession[name]:
            return f"Home the {name} hand (o) first"
        if fromHome:
            if self.homingState[name] != HomingState.HOME_OK:
                return f"Home the {name} hand (o) first"
            base = 0.0
        else:
            base = self.model.hands[name].twelveSteps
            if base is None:
                return f"Save HF.{'min' if name == 'minute' else 'hr'}Twelve first or use h<deg>"
        revolution = self.stepsPerRevolution(name)[0]
        target = base + degrees * revolution / 360
        current = self.handSteps[name]
        target -= round((target - current) / revolution) * revolution
        return int(round(target))

    def promptHandAngle(self) -> Result:
        """g on the HANDS page"""
        return self.ask(f"{self.selectedHand.name} hand angle (clock degrees, or h<deg> from home):",
                        lambda text: self.handGoToAngle(self.selectedHand, str(text)), kind="text")

    def handGoToAngle(self, hand: Hand, text: str) -> Result:
        target = self.handTargetSteps(hand, text)
        if isinstance(target, str):
            return self.refuse(target)
        return self.handMove([hand], {hand.name: (self.handSteps[hand.name], target)},
                             lambda: self.startHandAbsolute({hand.name: target}))

    def startHandAbsolute(self, targets: dict[str, int]) -> Result:
        for name, target in targets.items():
            hand = HANDS_BY_NAME[name]
            ok = self.restoreHandMotion(hand) and self.handCommand(
                hand, "moveToAbsolutePositionInSteps", self.stepper.moveToAbsolutePositionInSteps, hand.pin, target,
                False)
            if not ok:
                return Result(False, f"The {name} move was not sent.")
        return self.done("Hands to " + ", ".join(f"{name} {target}" for name, target in targets.items()))

    def sampleXY(self) -> tuple[float, float] | None:
        target = self.nominalTarget(self.currentItem, self.sampleIndex)
        return None if isinstance(target, str) else (target[1], target[2])

    def moveHandsToTargets(self) -> Result:
        """a on the HANDS page: both hands to the hand targets of the current sample"""
        sample = self.currentSample()
        if sample is None:
            return self.refuse("This sample has no hand targets.")
        targets: list[tuple[str, float]] = list(sample.handTargets)
        if sample.oppositeOfSample:
            xy = self.sampleXY()
            axis = self.model.axis
            if xy is None or axis is None:
                return self.refuse("Hand targets need the HR fit (axis and phi0) and a target. Move the hands with g.")
            angle = math.degrees(math.atan2(xy[1] - axis[1], xy[0] - axis[0])) + 180.0
            for hand in HANDS:
                clock = teachReport.clockDegreesAt(self.model, hand.name, angle)
                if clock is None:
                    return self.refuse("Hand targets need the HR fit (axis and phi0). Move the hands with g.")
                targets.append((hand.name, clock))
        if not targets:
            return self.refuse("This sample has no hand targets.")
        steps: dict[str, int] = {}
        for name, degrees in targets:
            target = self.handTargetSteps(HANDS_BY_NAME[name], f"{degrees:.3f}")
            if isinstance(target, str):
                return self.refuse(target)
            steps[name] = target
        hands = [HANDS_BY_NAME[name] for name in steps]
        confirm = "Move the hands: " + ", ".join(f"{name} to clock {degrees:.1f}" for name, degrees in targets) + \
            "? (y/n)"
        moves = {name: (self.handSteps[name], target) for name, target in steps.items()}
        return self.handMove(hands, moves, lambda: self.startHandAbsolute(steps), confirm)

    def homeHand(self, hand: Hand | None = None, itemId: str | None = None, sampleIndex: int | None = None,
                 confirm: str | None = None) -> Result:
        """o on the HANDS page, and the handHome script"""
        hand = hand or self.selectedHand
        revolution = self.stepsPerRevolution(hand.name)[0]
        confirm = confirm or (f"Home the {hand.name} hand? It can turn a full revolution at {hand.homeSpeed:g} "
                              "steps/s. (y/n)")
        current = self.handSteps[hand.name]

        def start() -> Result:
            action = HandHomeAction(hand, itemId, sampleIndex)
            if not action.start(self):
                if itemId is not None:
                    self.saveScriptResult(action, {"ok": False, "homingState": self.homingState[hand.name].name,
                                                   "seconds": 0.0, "error": action.error}, False)
                return Result(False, action.error)
            self.handActions[hand.name] = action
            return Result(True, f"Homing the {hand.name} hand")

        return self.handMove([hand], {hand.name: (current, current + 1.1 * revolution)}, start, confirm)

    def startSweep(self, item: Item, index: int, confirm: str) -> Result:
        hand = HANDS_BY_NAME[item.hand]
        if not self.homedThisSession[hand.name]:
            return self.refuse(f"Home the {hand.name} hand (o) first.")
        revolutions = int(dict(item.scriptArgs).get("revolutions", 1)) if item.script == "handSweep" else 1
        expected = None
        if item.script == "handSweep":
            if not self.handAtHome[hand.name]:
                return self.refuse(f"The sweep starts on the home switch edge. Home the {hand.name} hand (o) again.")
        else:
            expected = teachReport.expectedEdgeOn(self.model, hand.name, self.handSteps[hand.name])
            if expected is None:
                return self.refuse(f"Save HF.{'min' if hand.name == 'minute' else 'hr'}Sweep first: the edge check "
                                   "needs its fit.")
        current = self.handSteps[hand.name]
        revolution = self.stepsPerRevolution(hand.name)[0]

        def start() -> Result:
            action = HandSweepAction(hand, revolutions, item.id, index, edgeCheck=item.script == "edgeCheck",
                                     expectedOn=expected)
            if not action.start(self):
                self.creeping = False
                return self.refuse(f"{action.name} of the {hand.name} hand did not start.")
            self.handActions[hand.name] = action
            return Result(True, f"{action.name} of the {hand.name} hand started")

        return self.handMove([hand], {hand.name: (current, current + (revolutions + 1) * revolution)}, start,
                             confirm)

    # ---------------------------------------------------------------------------------
    #                                Solenoids and feeders
    # ---------------------------------------------------------------------------------

    def switch(self, output: str, driver: int, on: bool) -> bool:
        ok, _ = self.attempt("solenoid", f"switch {output}", self.solenoid.switchDriverOnOrOff, driver, on)
        if ok:
            self.unknownOutputs.discard(output)
        else:
            self.unknownOutputs.add(output)
        return ok

    def setPiston(self, n: int, kind: Literal["side", "up"], on: bool) -> bool:
        side, up = FEEDER_SOLENOIDS[n]
        if not self.switch(f"{kind}{n}", side if kind == "side" else up, on):
            return False
        (self.side if kind == "side" else self.up)[n] = on
        return True

    def setMagnet(self, on: bool, held: Held) -> bool:
        if not self.switch("magnet", MAGNET_SOLENOID, on):
            if on:
                self.held = held              # the board may have switched: keep the larger drop until m
            return False
        self.magnetOn = on
        self.held = held if on else "nothing"
        return True

    def pistonsOff(self) -> bool:
        ok = True
        for n in range(4):
            ok = self.setPiston(n, "up", False) and ok
            ok = self.setPiston(n, "side", False) and ok
        return ok

    def solenoidRecord(self) -> dict:
        return {"magnet": None if "magnet" in self.unknownOutputs else self.magnetOn, "held": self.held,
                "rotation": None if "rotation" in self.unknownOutputs else ("place" if self.rotationPlace else "pick"),
                "pistons": self.pistonsRecord()}

    def pistonsRecord(self) -> dict:
        return {f"F{n}": {"side": None if f"side{n}" in self.unknownOutputs else self.side[n],
                          "up": None if f"up{n}" in self.unknownOutputs else self.up[n]} for n in range(4)}

    def magnetKey(self) -> Result:
        """m"""
        if not self.magnetOn:
            choices = ("b", "n") if self.probe == "block" else ("b", "p", "n")
            text = "What does the magnet hold? (b block, n nothing)" if self.probe == "block" else \
                "What does the magnet hold? (b block, p pointer, n nothing)"
            return self.ask(text, self.answerHeld, kind="held", choices=choices)
        low = self.robotState == STATE_STOPPED and self.position is not None and self.position.z < self.limits.lowZoneZ
        if low or self.held == "nothing":
            return self.magnetOff()
        return self.ask(f"Drop the {self.held}? (y/n)", lambda yes: self.magnetOff() if yes else
                        Result(False, "The magnet stays on."))

    def answerHeld(self, choice: object) -> Result:
        held: Held = {"b": "block", "p": "pointer"}.get(str(choice), "nothing")
        if not self.setMagnet(True, held):
            return self.refuse("Magnet: the solenoid call failed.")
        return self.done(f"Magnet ON, holding {'a ' + held if held != 'nothing' else 'nothing'}")

    def magnetOff(self) -> Result:
        if not self.setMagnet(False, "nothing"):
            return self.refuse("Magnet: the solenoid call failed.")
        return self.done("Magnet OFF")

    def rotationKey(self) -> Result:
        """t"""
        def rotate(yes: object = True) -> Result:
            if not yes:
                return Result(False, "Rotation canceled.")
            if self.estopActive:
                return self.refuse(ROBOT_BANNERS[STATE_ESTOP])
            if not self.switch("rotation", ROTATION_SOLENOID, not self.rotationPlace):
                return self.refuse("Rotation: the solenoid call failed.")
            self.rotationPlace = not self.rotationPlace
            return self.done(f"Rotation {'place' if self.rotationPlace else 'pick'}")

        position = self.position
        if position is None or position.z < self.limits.lowZoneZ:
            where = "position is unknown" if position is None else f"arm is below Z {self.limits.lowZoneZ:g}"
            return self.ask(f"The {where}. The rotation can swing the head into something. Rotate anyway? (y/n)",
                            rotate)
        return rotate()

    def allPistonsOff(self) -> Result:
        """!: every piston off, then offer the magnet"""
        ok = self.pistonsOff()
        self.addLog("All pistons off" if ok else "All pistons off: a solenoid call failed")
        if self.magnetOn:
            held = self.held if self.held != "nothing" else "held object"
            return self.ask(f"Magnet is ON. Switch it off too and drop the {held}? (y/n)",
                            lambda yes: self.magnetOff() if yes else Result(ok, "The magnet stays on."))
        return Result(ok, "All pistons off")

    def allUpPistonsDown(self) -> Result:
        """U"""
        ok = all([self.setPiston(n, "up", False) for n in range(4)])
        return self.done("All up pistons down") if ok else self.refuse("Up pistons: a solenoid call failed.")

    def selectFeeder(self, n: int) -> Result:
        self.selectedFeeder = max(0, min(n, len(self.feeders) - 1))
        return Result(True, f"Feeder {self.selectedFeeder}")

    def toggleSide(self) -> Result:
        n = self.selectedFeeder
        if self.estopActive:
            return self.refuse(ROBOT_BANNERS[STATE_ESTOP])
        if n in self.feederActions:
            return self.refuse(f"Busy: feeder {n} cycle. Wait or press space.")
        on = not self.side[n]
        if not self.setPiston(n, "side", on):
            return self.refuse("Side piston: the solenoid call failed.")
        return self.done(f"Feeder {n} side piston {'on' if on else 'off'}")

    def feederArmQuestion(self, n: int) -> str | None:
        """G8"""
        position = self.trustedPosition()
        if position is not None:
            pick = self.model.feeders[n].pick
            if pick is None:
                pick = self.oldToRobot(*OLD_FEEDER_PICKS[n])
            near = math.hypot(position.x - pick[0], position.y - pick[1]) < 120.0
            if not (near and position.z - self.heldDrop < -1420.0):
                return None
        return f"The arm is above feeder {n}. A raised block can hit the head. Raise it? (y/n)"

    def toggleUp(self) -> Result:
        """e"""
        n = self.selectedFeeder
        if n in self.feederActions:
            return self.refuse(f"Busy: feeder {n} cycle. Wait or press space.")
        if self.up[n]:
            return self.done(f"Feeder {n} up piston down") if self.setPiston(n, "up", False) else \
                self.refuse("Up piston: the solenoid call failed.")

        def raisePiston(yes: object = True) -> Result:
            if not yes:
                return Result(False, "The up piston stays down.")
            if self.estopActive:
                return self.refuse(ROBOT_BANNERS[STATE_ESTOP])
            refusal = self.feederRaiseRefusal(n)
            if refusal:
                return self.refuse(refusal)
            return self.done(f"Feeder {n} up piston up") if self.setPiston(n, "up", True) else \
                self.refuse("Up piston: the solenoid call failed.")

        if self.estopActive:
            return self.refuse(ROBOT_BANNERS[STATE_ESTOP])
        refusal = self.feederRaiseRefusal(n)
        if refusal:
            return self.refuse(refusal)
        question = self.feederArmQuestion(n)
        return self.ask(question, raisePiston) if question else raisePiston()

    def runFeederCycle(self, n: int | None = None, itemId: str | None = None, sampleIndex: int | None = None,
                       confirm: str | None = None) -> Result:
        """c on the FEED page, and the feederCycle script"""
        n = self.selectedFeeder if n is None else n
        if itemId is None and self.currentItem.id == f"F{n}.load":
            itemId, sampleIndex = self.currentItem.id, self.sampleIndex
        if self.estopActive:
            return self.refuse(ROBOT_BANNERS[STATE_ESTOP])
        if n in self.feederActions:
            return self.refuse(f"Busy: feeder {n} cycle. Wait or press space.")
        if f"feeder{n}" in self.faults or "solenoid" in self.faults:
            return self.refuse(self.faults.get(f"feeder{n}") or self.faults["solenoid"])
        refusal = self.feederRaiseRefusal(n)
        if refusal:
            return self.refuse(refusal)
        questions = [text for text in (confirm, self.feederArmQuestion(n)) if text]

        def start() -> Result:
            refusal = self.feederRaiseRefusal(n)
            if refusal:
                return self.refuse(refusal)
            action = FeederCycleAction(n, itemId, sampleIndex)
            if not action.start(self):
                return self.refuse(f"Feeder {n} cycle did not start: the sensors could not be read.")
            self.feederActions[n] = action
            return Result(True, f"Feeder {n} cycle started")

        def run(index: int) -> Result:
            if index == len(questions):
                return start()
            return self.ask(questions[index], lambda yes: run(index + 1) if yes else Result(False, "Canceled."))

        return run(0)

    def toggleArrow(self) -> Result:
        n = self.selectedFeeder
        on = not self.arrow[n]
        ok, _ = self.attempt(f"feeder{n}", "arrowToggle", self.feeders[n].arrowToggle, on)
        if ok:
            self.arrow[n] = on
        return Result(ok, f"Feeder {n} arrow {'on' if on else 'off'}")

    def pistonsDown(self, feeder: int | None) -> bool:
        feeders = range(4) if feeder is None else (feeder,)
        for n in feeders:
            if self.up[n] or f"up{n}" in self.unknownOutputs or self.readExit(n) is not False:
                return False
        return True

    # ---------------------------------------------------------------------------------
    #                              STOP, quit and cleanup
    # ---------------------------------------------------------------------------------

    def cancelAll(self, dropArmAction: bool = True) -> None:
        """cancel every action. The arm action ends after its current segment unless it is dropped at once"""
        if self.armAction is not None:
            self.armAction.cancel(self)
            if dropArmAction:
                self.armAction = None
        for action in [*self.handActions.values(), *self.feederActions.values()]:
            action.cancel(self)
        self.handActions.clear()
        self.feederActions.clear()
        self.busAction = None
        self.creeping = False
        if self.armHomeRequestTick is not None:
            self.armHomeRequestTick = None
            self.addLog("Arm home canceled.")

    def stop(self) -> Result:
        """space and Ctrl-C"""
        armMoving = self.armAction is not None or self.robotState in (STATE_PREPARING, STATE_MOVING) or self.jogPending
        self.cancelAll(dropArmAction=False)
        for hand in HANDS:
            self.call("stepper", "decelerateToAStop", self.stepper.decelerateToAStop, hand.pin)
            self.homingReadAt[hand.name] = -math.inf
        if armMoving:
            self.addLog("Arm: press the E-Stop to stop at once.")
        return self.done("STOP")

    def requestQuit(self) -> Result:
        """q: quit at once, or after a confirm if anything moves or the magnet is on (G11)"""
        if self.anythingMoves() or self.magnetOn:
            def answer(yes: object) -> Result:
                self.quitRequested = bool(yes)
                return Result(bool(yes), "Quit" if yes else "Quit canceled.")
            what = "Something moves" if self.anythingMoves() else "The magnet is ON"
            return self.ask(f"{what}. Quit anyway? (y/n)", answer)
        self.quitRequested = True
        return Result(True, "Quit")

    def cleanup(self) -> list[str]:
        """the finally block of spec 3.11, steps 1 to 3 and 5. Each call in its own try. Returns the lines to print"""
        for hand in HANDS:
            try:
                self.stepper.decelerateToAStop(hand.pin)
            except Exception:
                pass
        for n in range(4):
            for driver in FEEDER_SOLENOIDS[n]:
                try:
                    self.solenoid.switchDriverOnOrOff(driver, False)
                except Exception:
                    pass
        lines = [f"Saved {self.doneCount()} of {len(ITEMS)} items in {self.dataPath}."]
        if self.magnetOn:
            held = self.held if self.held != "nothing" else "held object"
            lines.append(f"The magnet is still ON. Hold the {held} before you switch it off.")
        return lines

    # ---------------------------------------------------------------------------------
    #                                  Questions
    # ---------------------------------------------------------------------------------

    def ask(self, text: str, handler: Callable[[object], Result], kind: str = "yesNo",
            choices: tuple[str, ...] = ()) -> Result:
        """open a question. A typed prompt opens only while nothing moves, so space can be typed in it"""
        refusal = self.promptAllowed() if kind in ("number", "text", "note") else None
        if refusal:
            return self.refuse(refusal)
        self.question = Question(kind, text, handler, choices)
        return Result(True, text)

    def answer(self, value: object) -> Result:
        """the screen's answer to session.question: a bool for yesNo, a str for the others"""
        question = self.question
        if question is None:
            return Result(False, "")
        if question.kind == "held" and value not in question.choices:
            return Result(False, "")
        self.question = None
        result = question.handler(value)
        if result.message and not result.ok and result.message not in "".join(self.log)[-400:]:
            self.addLog(result.message)
        return result

    def cancelQuestion(self) -> Result:
        question = self.question
        self.question = None
        if question is not None and question.kind == "yesNo":
            return question.handler(False)
        return Result(False, "Canceled.")

    # ---------------------------------------------------------------------------------
    #                              Items and navigation
    # ---------------------------------------------------------------------------------

    def itemRecord(self, itemId: str) -> dict | None:
        record = self.data["items"].get(itemId)
        return record if isinstance(record, dict) else None

    def samplesOf(self, itemId: str) -> list[dict]:
        record = self.itemRecord(itemId)
        samples = record.get("samples") if record else None
        return [s for s in samples if isinstance(s, dict)] if isinstance(samples, list) else []

    def savedIndexes(self, itemId: str) -> set[int]:
        return {s.get("index") for s in self.samplesOf(itemId)}

    def itemDone(self, item: Item) -> bool:
        record = self.itemRecord(item.id)
        if record is None:
            return False
        return record.get("status") == "skipped" or set(range(item.repeats)) <= self.savedIndexes(item.id)

    def doneCount(self) -> int:
        return sum(1 for item in ITEMS if self.itemDone(item))

    def firstUnsavedSample(self, item: Item) -> int:
        saved = self.savedIndexes(item.id)
        return next((k for k in range(item.repeats) if k not in saved), 0)

    def itemStatus(self, item: Item) -> str:
        record = self.itemRecord(item.id)
        if record is None:
            return ""
        if record.get("status") == "skipped":
            return "skipped"
        return "done" if self.itemDone(item) else f"{len(self.savedIndexes(item.id) & set(range(item.repeats)))}" \
                                                   f"/{item.repeats}"

    def nextPage(self) -> Result:
        """Tab"""
        self.page = PAGES[(PAGES.index(self.page) + 1) % len(PAGES)]
        return Result(True, self.page)

    def previousPage(self) -> Result:
        """Shift-Tab"""
        self.page = PAGES[(PAGES.index(self.page) - 1) % len(PAGES)]
        return Result(True, self.page)

    def goToItem(self, index: int) -> Result:
        self.itemIndex = max(0, min(index, len(ITEMS) - 1))
        self.sampleIndex = self.firstUnsavedSample(self.currentItem)
        self.quickLine = teachReport.quickCheck(self.model, self.currentItem.id)
        self.arrive()
        return Result(True, f"Item {self.currentItem.id}")

    def nextItem(self) -> Result:
        return self.goToItem(self.itemIndex + 1)

    def previousItem(self) -> Result:
        return self.goToItem(self.itemIndex - 1)

    def nextGroup(self) -> Result:
        group = self.currentItem.group
        index = next((i for i in range(self.itemIndex, len(ITEMS)) if ITEMS[i].group != group), self.itemIndex)
        return self.goToItem(index)

    def previousGroup(self) -> Result:
        groups = [g.id for g in GROUPS]
        position = groups.index(self.currentItem.group)
        first = next(i for i, item in enumerate(ITEMS) if item.group == self.currentItem.group)
        if self.itemIndex == first and position > 0:
            first = next(i for i, item in enumerate(ITEMS) if item.group == groups[position - 1])
        return self.goToItem(first)

    def jumpTo(self, itemId: str) -> Result:
        if itemId not in ITEMS_BY_ID:
            return self.refuse(f"Unknown item {itemId}")
        return self.goToItem(ITEMS.index(ITEMS_BY_ID[itemId]))

    def nextSample(self) -> Result:
        self.sampleIndex = (self.sampleIndex + 1) % self.currentItem.repeats
        return Result(True, self.sampleLabel(self.currentItem, self.sampleIndex))

    def previousSample(self) -> Result:
        self.sampleIndex = (self.sampleIndex - 1) % self.currentItem.repeats
        return Result(True, self.sampleLabel(self.currentItem, self.sampleIndex))

    def advance(self, item: Item) -> None:
        """after a save: the next sample, or the next item when the item is complete"""
        if self.currentItem is not item:
            return
        if self.itemDone(item):
            self.enterBlockedUntil = self.now() + 0.5
            if self.itemIndex < len(ITEMS) - 1:
                self.goToItem(self.itemIndex + 1)
            return
        self.sampleIndex = self.firstUnsavedSample(item)
        self.arrive()

    def arrive(self) -> None:
        """auto-skips of G12 (autoSkip keepOut) and KNOCK.feederPass (autoSkip feederGap)"""
        for _ in range(len(ITEMS) * 2):
            item = self.currentItem
            if item.autoSkip is None or self.sampleIndex in self.savedIndexes(item.id) or self.itemDone(item):
                return
            reason = self.autoSkipReason(item, self.sampleIndex)
            if reason is None:
                return
            self.saveSkip(item, self.sampleIndex, reason)

    def autoSkipReason(self, item: Item, index: int) -> str | None:
        if item.autoSkip == "feederGap":
            gap = self.model.feederGaps.get(index)
            if gap is None:
                return "do not run: computed gap unknown"
            return f"do not run: computed gap {gap:.1f} mm" if gap < 3 else None
        if item.autoSkip == "keepOut":
            target = self.nominalTarget(item, index)
            if isinstance(target, str):
                return None
            _, x, y, *_ = target
            for zone in self.zones():
                if zoneDistance(zone, (x, y), (x, y)) < 10.0:
                    return f"target is in a keep-out zone: {zone.name} ({zone.source})"
        return None

    # ---------------------------------------------------------------------------------
    #                           Records and the file (3.12)
    # ---------------------------------------------------------------------------------

    def baseSample(self, item: Item, index: int) -> dict:
        return {"index": index, "label": self.sampleLabel(item, index), "session": self.sessionId,
                "savedAt": timestamp(), "skipped": False}

    def handsRecord(self) -> dict:
        return {hand.name: {"steps": self.handSteps[hand.name], "homingState": self.homingState[hand.name].name,
                            "homedThisSession": self.homedThisSession[hand.name],
                            "stopped": self.handStopped[hand.name],
                            "clockDeg": None if self.clockDegrees(hand.name) is None else
                            round(self.clockDegrees(hand.name), 3)} for hand in HANDS}

    def armRecord(self, position: Sequence[float]) -> dict:
        r, theta = toPolar(position)
        return {"x": position[0], "y": position[1], "z": position[2], "r": round(r, 2), "theta": round(theta, 3),
                "state": self.robotStateName(), "homeCount": self.homeCount,
                "lastTarget": list(self.lastTarget) if self.lastTarget is not None else None}

    def writeData(self) -> bool:
        self.data["updatedAt"] = timestamp()
        try:
            writeTeachFile(self.dataPath, self.data)
        except OSError as error:
            self.writeError = str(error)
            self.addLog(f"NOT SAVED: {error}")
            return False
        self.writeError = None
        return True

    def storeSample(self, item: Item, sample: dict) -> None:
        record = self.data["items"].setdefault(item.id, {"status": "partial", "skipReason": None, "samples": []})
        record["samples"].append(sample)
        if record.get("status") != "skipped":
            record["status"] = "done" if set(range(item.repeats)) <= self.savedIndexes(item.id) else "partial"
        self.serial += 1
        self.saveSerial[item.id] = self.serial
        self.sampleSerial[id(sample)] = self.serial
        self.writeData()
        self.refreshModel()

    def saveSkip(self, item: Item, index: int, reason: str) -> Result:
        sample = self.baseSample(item, index) | {"skipped": True, "skipReason": reason, "note": ""}
        self.storeSample(item, sample)
        self.addLog(f"Skipped {self.sampleName(item, index)}: {reason}")
        self.advance(item)
        return Result(True, f"Skipped {item.id}")

    def saveScriptResult(self, action: Action, result: dict, ok: bool) -> None:
        if action.itemId is None:
            return
        item = ITEMS_BY_ID[action.itemId]
        if ok:
            self.serial += 1
            self.scriptOkSerial[item.id] = self.serial
        if item.kind != "script":
            self.pendingScriptResult = result
            return
        index = action.sampleIndex if action.sampleIndex is not None else self.firstUnsavedSample(item)
        self.storeSample(item, self.baseSample(item, index) | {"result": result, "note": ""})
        self.addLog(f"Saved {self.sampleName(item, index)}: {'ok' if ok else 'FAILED'}")
        self.advance(item)

    # ---------------------------------------------------------------------------------
    #                          Enter, skip, delete (3.10)
    # ---------------------------------------------------------------------------------

    def otherActionBusy(self) -> str | None:
        busy = self.busy()
        return f"Busy: {busy[0]}. Wait or press space." if busy else None

    def promptAllowed(self) -> str | None:
        if self.busy() or not all(self.handStopped.values()):
            return "Wait until the actions end and the hands stop (space stops them)."
        return None

    def enter(self) -> Result:
        """Enter: do the current item"""
        if self.now() < self.enterBlockedUntil:
            return Result(False, "")
        item, index = self.currentItem, self.sampleIndex
        if item.kind == "script":
            refusal = self.otherActionBusy()
            return self.refuse(refusal) if refusal else self.startScript(item, index)
        if item.kind in ("number", "text", "yesNo"):
            refusal = self.promptAllowed()
            if refusal:
                return self.refuse(refusal)
        else:
            boundElsewhere = [action for action in self.allActions() if action.itemId not in (None, item.id)]
            if boundElsewhere:
                action = boundElsewhere[0]
                return self.refuse(f"Busy: {action.name} for {action.itemId}. Wait or press space.")
        if index in self.savedIndexes(item.id) and set(range(item.repeats)) <= self.savedIndexes(item.id):
            return self.ask(f"All {item.repeats} samples are saved. Add an extra sample? (y/n)",
                            lambda yes: self.enterSample(item, self.extraIndex(item)) if yes else
                            Result(False, "No extra sample."))
        return self.enterSample(item, index)

    def allActions(self) -> list[Action]:
        actions: list[Action] = [*self.handActions.values(), *self.feederActions.values()]
        return actions + [a for a in (self.armAction, self.busAction) if a is not None]

    def extraIndex(self, item: Item) -> int:
        return max([item.repeats - 1, *[i for i in self.savedIndexes(item.id) if isinstance(i, int)]]) + 1

    def enterSample(self, item: Item, index: int) -> Result:
        if item.kind == "teachArm":
            if item.script == "fastLoop" and self.scriptOkSerial.get(item.id, 0) <= self.saveSerial.get(item.id, 0):
                refusal = self.otherActionBusy()
                return self.refuse(refusal) if refusal else self.startFastLoop(item, index)
            return self.saveArmSample(item, index)
        if item.kind == "teachHand":
            return self.saveHandSample(item, index)
        if item.kind == "number":
            return self.askNumber(item, index)
        if item.kind == "text":
            return self.ask(f"{self.sampleName(item, index)}:",
                            lambda text: self.saveText(item, index, str(text)), kind="text")
        return self.askYesNo(item, index)

    def unmetNeeds(self, item: Item, index: int) -> list[str]:
        sample = item.samples[index] if index < item.repeats else None
        contact = (sample.contact if sample and sample.contact else item.contact)
        needs = ["armHomed", *item.needs, *(sample.needs if sample else ())]
        held = CONTACT_HELD.get(contact)
        if held is not None:
            needs.append({"nothing": "holdNothing", "block": "holdBlock", "pointer": "holdPointer"}[held])
        unmet = []
        for need in dict.fromkeys(needs):
            text = self.needText(need, item)
            if text:
                unmet.append(text)
        return unmet

    def needText(self, need: str, item: Item) -> str | None:
        n = item.feeder
        if need == "armHomed":
            return None if self.robotState == STATE_STOPPED and self.position is not None else \
                "the arm must be stopped at a known position (h homes it)"
        if need == "freshHome":
            previous = self.lastSavedSample(item.id)
            if previous is None or previous.get("session") != self.sessionId:
                return None if self.homeCount >= 1 else "home the arm (h) first"
            return None if self.homeCount > previous["arm"].get("homeCount", 0) else \
                "home the arm (h) before this sample"
        if need == "freshCycle":
            return None if n is not None and self.cycleOkSerial[n] > self.saveSerial.get(item.id, 0) else \
                f"run a new cycle on feeder {n} (c) before this sample"
        if need == "scriptRan":
            return None if self.scriptOkSerial.get(item.id, 0) > self.saveSerial.get(item.id, 0) else \
                "run the script first (Enter)"
        if need == "holdNothing":
            if self.holds("nothing"):
                return None
            return "take the pointer off (G front, m)" if self.held == "pointer" else "switch the magnet off (m)"
        if need == "holdBlock":
            return None if self.holds("block") else "hold a block (m, b)"
        if need == "holdPointer":
            return None if self.holds("pointer") else "put the pointer on (G front, m, p)"
        if need == "rotationPick":
            return None if not self.rotationPlace and "rotation" not in self.unknownOutputs else \
                "set the rotation to pick (t)"
        if need == "rotationPlace":
            return None if self.rotationPlace and "rotation" not in self.unknownOutputs else \
                "set the rotation to place (t)"
        if need == "handsHomed":
            ok = all(self.homingState[h.name] == HomingState.HOME_OK and self.homedThisSession[h.name] for h in HANDS)
            return None if ok else "home both hands in this session (o on the HANDS page)"
        if need == "handsStopped":
            return None if all(self.handStopped.values()) else "wait until both hands stop"
        if need == "pistonsDown":
            if self.pistonsDown(n):
                return None
            return f"lower the up piston of feeder {n} (e) and clear its exit" if n is not None else \
                "lower the up pistons (U) and clear every exit"
        if need == "feederExit":
            return None if n is not None and self.readExit(n) else f"feeder {n} has no block at the exit"
        return None

    def armRunsRefusal(self) -> str | None:
        """an arm action or a jog can be between two waypoints while the board reads STOPPED"""
        if self.armAction is not None or self.jogPending:
            return "Not saved: the arm moves. Wait until the arm stops, or press space."
        return None

    def saveArmSample(self, item: Item, index: int) -> Result:
        refusal = self.armRunsRefusal()
        if refusal:
            return self.refuse(refusal)
        position, refusal = self.readStoppedPosition()
        unmet = self.unmetNeeds(item, index)
        if position is None and refusal and not unmet:
            unmet = [refusal]
        if not unmet and item.id == "RF.ref" and index == 1:
            unmet = [problem for problem in [self.refLengthProblem(position)] if problem]
        if unmet:
            return self.refuse(notSaved(unmet))
        if CONTACT_HELD.get(self.sampleContact(item, index)) is None and item.contact == "headEdge":
            return self.ask("Which part touched? (hexagon side, hexagon corner, tube):",
                            lambda note: self.storeArmSample(item, index, position, str(note)), kind="note")
        return self.storeArmSample(item, index, position, "")

    def refLengthProblem(self, position: Sequence[float]) -> str | None:
        """the RF.ref tip sample must lie over the bare sample and give a sane probe length (section 4.2)"""
        samples = self.data["items"].get("RF.ref", {}).get("samples", [])
        bare = next((s for s in reversed(samples)
                     if isinstance(s, dict) and s.get("index") == 0 and not s.get("skipped")), None)
        bareArm = teachReport.armOf(bare)
        if bareArm is None:
            return None
        problem = teachReport.refLengthProblem(bareArm, position, self.probe)
        return f"{problem}. Jog back to the mark, or delete sample 1 (u) and take it again" if problem else None

    def sampleContact(self, item: Item, index: int) -> str:
        sample = item.samples[index] if index < item.repeats else None
        return sample.contact if sample and sample.contact else item.contact

    def storeArmSample(self, item: Item, index: int, position: Sequence[float], note: str) -> Result:
        sample = self.baseSample(item, index) | {
            "contact": self.sampleContact(item, index), "probe": self.probe, "arm": self.armRecord(position),
            "magnetOn": self.magnetOn, "held": self.held if self.magnetOn else "nothing",
            "rotation": "place" if self.rotationPlace else "pick", "pistons": self.pistonsRecord(),
            "hands": self.handsRecord(),
            "limits": {"effectiveTravelZ": round(self.effectiveTravelZ, 2), "handSafeZ": round(self.handSafeZ, 2),
                       "heldDrop": round(self.heldDrop, 2)},
            "note": note,
        }
        if item.feeder is not None:
            sensors = self.readFeederSensors(item.feeder)
            sample["feederSensors"] = sensors
            sample["feederCycles"] = self.feederCycles[item.feeder]
            if index == 3 and item.id.endswith(".pick"):
                exitAfterLift = self.readExit(item.feeder)
                sample["exitAfterLift"] = exitAfterLift
                sample["liftOk"] = exitAfterLift is False
        if item.script == "fastLoop":
            sample["result"] = getattr(self, "pendingScriptResult", None)
        self.storeSample(item, sample)
        lift = ""
        if "liftOk" in sample:
            lift = ", lift ok: the exit is clear" if sample["liftOk"] else \
                ", LIFT FAILED: the block is still in the exit"
        self.addLog(f"Saved {self.sampleName(item, index)}: x {position[0]:.1f} y {position[1]:.1f} "
                    f"z {position[2]:.1f}{lift}")
        self.advance(item)
        return Result(True, f"Saved {item.id}")

    def saveHandSample(self, item: Item, index: int) -> Result:
        hand = HANDS_BY_NAME[item.hand]
        unmet = [text for text in (self.needText(need, item) for need in item.needs) if text]
        steps = self.call("stepper", "getCurrentPositionInSteps", self.stepper.getCurrentPositionInSteps, hand.pin)
        if steps is None:
            unmet.append("the stepper board does not answer")
        else:
            self.readHandStatus(hand, steps, fresh=True)
        if self.homingState[hand.name] != HomingState.HOME_OK or not self.homedThisSession[hand.name]:
            unmet.append(f"home the {hand.name} hand in this session (o)")
        if not self.handStopped[hand.name]:
            unmet.append(f"wait until the {hand.name} hand stops")
        if unmet:
            return self.refuse(notSaved(unmet))
        position = self.position if self.robotState == STATE_STOPPED else None
        sample = self.baseSample(item, index) | {
            "hand": hand.name, "steps": steps, "homingState": self.homingState[hand.name].name,
            "stepsPerRevolution": self.stepsPerRevolution(hand.name)[0], "hands": self.handsRecord(),
            "arm": self.armRecord(position) if position is not None else None, "note": "",
        }
        self.storeSample(item, sample)
        self.addLog(f"Saved {self.sampleName(item, index)}: {hand.name} {steps} steps")
        self.advance(item)
        return Result(True, f"Saved {item.id}")

    def askNumber(self, item: Item, index: int) -> Result:
        unit = f" ({item.unit})" if item.unit else ""
        return self.ask(f"{self.sampleName(item, index)}{unit}:",
                        lambda text: self.answerNumber(item, index, str(text)), kind="number")

    def answerNumber(self, item: Item, index: int, text: str) -> Result:
        text = text.strip()
        if text in item.words:
            return self.saveValue(item, index, text)
        try:
            value = float(text)
            if not math.isfinite(value):
                raise ValueError
        except ValueError:
            words = f" or {', '.join(item.words)}" if item.words else ""
            return self.refuse(f"Not saved: {text!r} is not a number{words}.")
        low, high = item.minValue, item.maxValue
        if (low is not None and value < low) or (high is not None and value > high):
            return self.ask(f"Value {value:g} is outside {low:g} to {high:g}. Save anyway? (y/n)",
                            lambda yes: self.saveValue(item, index, value) if yes else
                            Result(False, "Value discarded."))
        return self.saveValue(item, index, value)

    def saveValue(self, item: Item, index: int, value: float | str) -> Result:
        sample = self.baseSample(item, index) | {"value": value, "unit": item.unit, "note": ""}
        self.storeSample(item, sample)
        self.addLog(f"Saved {self.sampleName(item, index)}: {value} {item.unit}".rstrip())
        self.advance(item)
        return Result(True, f"Saved {item.id}")

    def saveText(self, item: Item, index: int, text: str) -> Result:
        text = text.strip()
        if not text:
            return self.refuse("Not saved: the text is empty.")
        if len(text) > 300:
            return self.refuse("Not saved: the text is longer than 300 characters.")
        sample = self.baseSample(item, index) | {"text": text, "note": ""}
        self.storeSample(item, sample)
        self.addLog(f"Saved {self.sampleName(item, index)}")
        self.advance(item)
        return Result(True, f"Saved {item.id}")

    def askYesNo(self, item: Item, index: int) -> Result:
        asked = next((sentence[:-1] for sentence in re.split(r"(?<=[.?])\s+", item.instruction)
                      if sentence.endswith("?")), None)
        label = self.sampleLabel(item, index) or asked or item.title

        def question() -> Result:
            return self.ask(f"{label}? (y/n)", lambda yes: self.ask(
                "Note (Enter for none):", lambda note: self.saveAnswer(item, index, bool(yes), str(note)),
                kind="note"))

        if item.id == "EST.scope" and not self.saveSerial.get(item.id):
            failed = [text for text in (self.needText("pistonsDown", item),
                                        None if self.holds("block") else "the magnet holds no block") if text]
            if failed:
                return self.ask(f"Check before EST.scope: {'. '.join(failed)}. Answer anyway? (y/n)",
                                lambda yes: question() if yes else Result(False, "Canceled."))
        return question()

    def saveAnswer(self, item: Item, index: int, answer: bool, note: str) -> Result:
        sample = self.baseSample(item, index) | {"answer": answer, "note": note.strip()}
        if item.id == "EST.scope":
            sample["estop"] = dict(self.estopSnapshots)
        self.storeSample(item, sample)
        self.addLog(f"Saved {self.sampleName(item, index)}: {'yes' if answer else 'no'}")
        self.advance(item)
        return Result(True, f"Saved {item.id}")

    def skipSample(self) -> Result:
        """x"""
        item, index = self.currentItem, self.sampleIndex
        return self.ask(f"Reason to skip {self.sampleName(item, index)}:",
                        lambda reason: self.saveSkip(item, index, str(reason).strip()) if str(reason).strip()
                        else self.refuse("Not skipped: type a reason."), kind="text")

    def skipItem(self) -> Result:
        """X"""
        item = self.currentItem

        def answer(reason: object) -> Result:
            reason = str(reason).strip()
            if not reason:
                return self.refuse("Not skipped: type a reason.")
            record = self.data["items"].setdefault(item.id, {"status": "skipped", "skipReason": None, "samples": []})
            record["status"], record["skipReason"] = "skipped", reason
            self.writeData()
            self.refreshModel()
            self.addLog(f"Skipped item {item.id}: {reason}")
            self.advance(item)
            return Result(True, f"Skipped {item.id}")

        return self.ask(f"Reason to skip the whole item {item.id}:", answer, kind="text")

    def deleteLastSample(self) -> Result:
        """u"""
        item = self.currentItem
        samples = self.samplesOf(item.id)
        if not samples:
            return self.refuse(f"{item.id} has no saved sample.")
        last = samples[-1]

        def answer(yes: object) -> Result:
            if not yes:
                return Result(False, "Nothing deleted.")
            record = self.data["items"][item.id]
            record["samples"].remove(last)
            self.sampleSerial.pop(id(last), None)
            self.saveSerial[item.id] = max((self.sampleSerial.get(id(s), 0) for s in record["samples"]), default=0)
            if not record["samples"] and record.get("status") != "skipped":
                del self.data["items"][item.id]
            elif record.get("status") != "skipped":
                record["status"] = "done" if self.itemDone(item) else "partial"
            self.writeData()
            self.refreshModel()
            self.sampleIndex = last.get("index", 0) if isinstance(last.get("index"), int) and \
                last["index"] < item.repeats else self.firstUnsavedSample(item)
            return self.done(f"Deleted {item.id} sample {last.get('index', 0) + 1}")

        return self.ask(f"Delete sample {last.get('index', 0) + 1} ({last.get('label', '')}, saved "
                        f"{last.get('savedAt', '?')})? (y/n)", answer)

    # ---------------------------------------------------------------------------------
    #                                    Scripts
    # ---------------------------------------------------------------------------------

    def scriptConfirm(self, item: Item) -> str:
        if item.script == "handHome":
            hand = HANDS_BY_NAME[item.hand]
            return (f"Start {item.id}: the {hand.name} hand turns up to 1.1 turns at {hand.homeSpeed:g} steps/s to "
                    "its home switch. (y/n)")
        if item.script == "handSweep":
            hand = HANDS_BY_NAME[item.hand]
            revolutions = int(dict(item.scriptArgs).get("revolutions", 1))
            revolution = self.stepsPerRevolution(hand.name)[0]
            minutes = revolutions * revolution / hand.sweepSpeed / 60 + revolutions * 2 * \
                (200 + 0.005 * revolution) * 2 / hand.creepSpeed / 60
            return (f"Start {item.id}: the {hand.name} hand turns {revolutions} turns at {hand.sweepSpeed:g} "
                    f"steps/s, creep {hand.creepSpeed:g} steps/s at each edge, about {minutes:.0f} min. (y/n)")
        if item.script == "edgeCheck":
            hand = HANDS_BY_NAME[item.hand]
            return (f"Start {item.id}: the {hand.name} hand turns forward up to one turn at {hand.sweepSpeed:g} "
                    f"steps/s, then creeps at {hand.creepSpeed:g} steps/s through the next switch edge. (y/n)")
        if item.script == "feederCycle":
            return (f"Start {item.id}: feeder {item.feeder} runs one cycle. The pistons move, each wait times out "
                    f"after {FEEDER_TIMEOUT:g} s. (y/n)")
        return f"Start {item.id}? (y/n)"

    def startScript(self, item: Item, index: int) -> Result:
        if item.script == "robotOffset":
            return self.runRobotOffset(item, index)
        if item.script == "busTiming":
            action = BusTimingAction(item.id, index)
            action.start(self)
            self.busAction = action
            return self.done("Bus timing started. Nothing moves.")
        confirm = self.scriptConfirm(item)
        if item.script == "handHome":
            return self.homeHand(HANDS_BY_NAME[item.hand], item.id, index, confirm)
        if item.script in ("handSweep", "edgeCheck"):
            return self.startSweep(item, index, confirm)
        if item.script == "feederCycle":
            return self.runFeederCycle(item.feeder, item.id, index, confirm)
        return self.refuse(f"Unknown script {item.script}")

    def runRobotOffset(self, item: Item, index: int) -> Result:
        refusal = self.armRunsRefusal()
        if refusal:
            return self.refuse(refusal)
        unmet = self.unmetNeeds(item, index)
        if unmet:
            return self.refuse(notSaved(unmet))
        user = self.call("robot", "getCurrentPosition", self.robot.getCurrentPosition)
        robot = self.call("robot", "getCurrentPosition_RobotCoords", self.robot.getCurrentPosition_RobotCoords)
        if user is None or robot is None:
            return self.refuse("Not saved: the robot did not give both positions.")
        offset = [round(u - r, 3) for u, r in zip(user, robot)]
        sample = self.baseSample(item, index) | {
            "result": {"user": list(user), "robot": list(robot), "offset": offset}, "note": ""}
        self.serial += 1
        self.scriptOkSerial[item.id] = self.serial
        self.storeSample(item, sample)
        self.addLog(f"Saved {item.id}: offset {offset[0]:.1f} {offset[1]:.1f} {offset[2]:.1f}")
        self.advance(item)
        return Result(True, f"Saved {item.id}")

    def startFastLoop(self, item: Item, index: int) -> Result:
        """TIME.fastRepeat: 10 loops at FAST_LOOP_SPEED at the travel height, then above R0"""
        refusal = self.armBlocked()
        if refusal:
            return self.refuse(refusal)
        reference = next((s for s in reversed(self.samplesOf("RF.ref")) if s.get("index") == 1 and
                          not s.get("skipped") and isinstance(s.get("arm"), dict)), None)
        if reference is None:
            return self.refuse("Save RF.ref first: the fast loop starts at R0.")
        position, refusal = self.readStoppedPosition()
        if position is None:
            return self.refuse(refusal or "The arm position is unknown.")
        arm = reference["arm"]
        travelZ = self.effectiveTravelZ
        first = (arm["x"], arm["y"])
        r0Theta = toPolar(first)[1]
        second = fromPolar(300.0, r0Theta + 120.0)
        segments = planPath(position, first, None, travelZ, self.limits.lowZoneZ)
        cursor = (first[0], first[1], travelZ)
        loopEnds = []
        for _ in range(FAST_LOOPS):
            for target in (second, first):
                segments += planPath(cursor, target, None, travelZ, self.limits.lowZoneZ, FAST_LOOP_SPEED)
                cursor = (target[0], target[1], travelZ)
            loopEnds.append(len(segments))
        surface = self.sampleSurfaceZ(reference)
        stopZ = None if surface is None else surface + 15.0 + self.heldDrop
        segments += planPath(cursor, first, stopZ, travelZ, self.limits.lowZoneZ)
        refusal = self.pathRefusal(position, segments)
        if refusal:
            return self.refuse(refusal)
        startedAt = self.now()

        def onDone(session: "TeachSession", ok: bool) -> None:
            loops = sum(1 for end in loopEnds if action.index >= end)
            result = {"ok": ok, "loops": loops, "seconds": round(session.now() - startedAt, 2)}
            session.saveScriptResult(action, result, ok)
            session.addLog(f"Fast loop {'done' if ok else 'stopped'}: {loops} loops. Touch R0 and save (Enter).")

        action = GoToAction("TIME.fastRepeat loop", segments, item.id, index, onDone, name="fast loop")
        r, theta = toPolar(second)
        text = (f"Move {FAST_LOOPS} times at {FAST_LOOP_SPEED:g} mm/s between R0 and r {r:.0f} theta {theta:.0f} at "
                f"Z {travelZ:.1f}. Then the arm stops above R0. {len(segments)} segments. (y/n)")

        def answer(yes: object) -> Result:
            if not yes:
                return Result(False, "Fast loop canceled.")
            refusal = self.armBlocked()
            if refusal:
                return self.refuse(refusal)
            self.armAction = action
            return self.done("Fast loop started. Stand clear.")

        return self.ask(text, answer)
