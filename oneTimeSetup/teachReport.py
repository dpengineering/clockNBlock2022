#      ******************************************************************
#      *                                                                *
#      *     Report and fits for the data that the teach tool saves     *
#      *                                                                *
#      *            Arnav Wadhwa                     12/15/2026         *
#      *                                                                *
#      ******************************************************************
#
# Run from the repository root:
#     uv run -m oneTimeSetup.teach --report [--file PATH]
#
# No curses and no boards. The tool also calls buildModel after each save for its guards.
#

import json
import math
import re
import statistics
from collections.abc import Sequence
from dataclasses import dataclass, field
from pathlib import Path

from oneTimeSetup import LinearDeltaRobotSetup as deltaSetup
from oneTimeSetup.teachPoints import (
    GROUPS,
    ITEMS,
    ITEMS_BY_ID,
    OLD_FEEDER_PICKS,
    OLD_HEAD_RADIUS,
    OLD_SITE_LINES,
    OLD_SITE_ROWS,
    ZONES,
    HandName,
)

HAND_NAMES: tuple[HandName, HandName] = ("minute", "hour")
HAND_PREFIX = {"minute": "min", "hour": "hr"}
DEFAULT_STEPS_PER_REVOLUTION = {"minute": 327052, "hour": 8290}
MOTOR_STEPS_PER_REVOLUTION = 1600          # 200 full steps at 8 microsteps
HOME_Z = -1203.84
OLD_TRAVEL_RING = 350.0
DRIFT_ITEMS = ("HR.drift", "DIAL.drift", "FEED.drift", "SITE.drift", "POLE.drift", "EST.drift")
DIAL_ITEMS = ("DIAL.r150", "DIAL.r250", "DIAL.r330", "DIAL.r450")
POINTER_CONTACTS = ("pointer", "pointerOver")
BLOCK_PROBE_NOTE = "NOTE: block probe, XY is by eye (about 2 mm)"
REF_XY_TOLERANCE = 2.0                     # mm. The two RF.ref samples must lie on one mark
PROBE_LENGTH_RANGE = {"pointer": (ITEMS_BY_ID["HEAD.pointer"].minValue, ITEMS_BY_ID["HEAD.pointer"].maxValue),
                      "block": (25.0, 35.0)}
DEFAULT_HELD_DROP = {"pointer": 80.0, "block": 31.0}     # section 0.5, when the data gives no sane length
# A typed value under minValue makes a guard less strict: a smaller head, a thinner or shorter hand, a smaller
# margin. The report ignores it with a WARN. A larger value only makes the guards stricter, so it stays
GUARD_LOW_IDS = frozenset({
    "HEAD.corner", "HEAD.rotor", "HEAD.tubeSwing", "HEAD.tubeDrop", "BLK.width", "MAG.rotShift", "EST.drop",
    *(f"KB.{prefix}{name}" for prefix in ("min", "hr")
      for name in ("Length", "Width", "Tail", "TailWidth", "Thick", "TailThick")),
})
# For these items a value over maxValue also makes a guard less strict, so the report ignores it too
GUARD_RANGE_IDS = frozenset({"HEAD.pointer", "HEAD.flats", "HEAD.stickOut", "BLK.height", "BLK.stack"})
SYS_LCD_FIELDS = (
    "robotType", "stepsPerMM", "armLength", "towerRadius", "endEffectorRadius", "minZ", "maxZ",
    "userOffsetX", "userOffsetY", "userOffsetZ", "defaultAccel", "junctionDeviation", "homingSpeed",
    "maxHomingDistance", "microStepping", "reverseStepDirection",
)


def _ids() -> frozenset[str]:
    ids = {
        "SYS.pi", "SYS.net", "SYS.lcd", "BLK.height", "BLK.width", "BLK.stack",
        "HEAD.corner", "HEAD.flats", "HEAD.stickOut", "HEAD.height", "HEAD.rotor", "HEAD.tubeDrop",
        "HEAD.tubeSwing", "HEAD.rotAngle", "HEAD.pointer", "HEAD.rodDia",
        "KB.stack", "KB.capDia", "KB.capHeight", "KB.hrGears", "KB.minGears",
        "RF.offset", "RF.front", "RF.corner", "RF.ref", "RF.pointer", "RF.repeat", "RF.rehome",
        "HF.gap", "HR.cap", "DIAL.rim", "KNOCK.feederPass", "KNOCK.tower", "KNOCK.lostSteps", "KNOCK.minCheck",
        "MAG.rotShift", "MAG.rotClear", "MAG.release", "MAG.onTime", "MAG.offTime", "MAG.rotTime",
        "ENC.walls", "ENC.ceiling", "ENC.inside", "ENC.cables", "TIME.bus", "TIME.fastRepeat",
        "EST.scope", "EST.drop", *DRIFT_ITEMS, *DIAL_ITEMS,
    }
    for prefix in HAND_PREFIX.values():
        ids |= {f"KB.{prefix}{name}" for name in ("Length", "Tail", "TailWidth", "TailThick", "Width", "Thick")}
        ids |= {f"HF.{prefix}{name}" for name in ("Home", "Sweep", "Twelve")}
        ids |= {f"HR.{prefix}{name}" for name in ("Tip", "Profile", "Tail")}
    for n in range(4):
        ids |= {f"F{n}.{name}" for name in ("load", "reach", "pick", "yaw", "surface", "tallest", "outline")}
        ids |= {f"S{n}.{name}" for name in ("size", "beside", "ends", "grid", "place", "yaw", "slide")}
    for zone in ZONES:
        ids |= {f"{zone}.{name}" for name in ("what", "touch", "top", "rodGap")}
    return frozenset(ids)


REQUIRED_IDS: frozenset[str] = _ids()


# ---------------------------------------------------------------------------------
#                                      Fits
# ---------------------------------------------------------------------------------

@dataclass(frozen=True)
class PlaneFit:
    a: float                      # z = a + b x + c y
    b: float
    c: float
    stdErrors: tuple[float, float, float]
    rms: float
    maxResidual: float
    count: int

    def z(self, x: float, y: float) -> float:
        return self.a + self.b * x + self.c * y


@dataclass(frozen=True)
class CircleFit:
    x: float
    y: float
    radius: float
    stdErrorX: float
    stdErrorY: float
    centerStdError: float         # hypot of the two center standard errors
    rms: float
    maxResidual: float
    count: int


@dataclass(frozen=True)
class LineFit:
    intercept: float              # y = intercept + slope x
    slope: float
    interceptStdError: float
    slopeStdError: float
    rms: float
    maxResidual: float
    count: int


def _solve(matrix: list[list[float]], vector: list[float]) -> list[float] | None:
    size = len(vector)
    rows = [list(matrix[i]) + [vector[i]] for i in range(size)]
    for column in range(size):
        pivot = max(range(column, size), key=lambda row: abs(rows[row][column]))
        if abs(rows[pivot][column]) < 1e-12:
            return None
        rows[column], rows[pivot] = rows[pivot], rows[column]
        for row in range(size):
            if row != column:
                factor = rows[row][column] / rows[column][column]
                rows[row] = [value - factor * pivotValue for value, pivotValue in zip(rows[row], rows[column])]
    return [rows[i][size] / rows[i][i] for i in range(size)]


def _leastSquares(design: list[list[float]], values: list[float]) \
        -> tuple[list[float], list[float], list[float]] | None:
    """parameters, residuals and standard errors of an ordinary least squares fit"""
    count = len(values)
    size = len(design[0]) if design else 0
    if size == 0 or count < size:
        return None
    normal = [[sum(row[i] * row[j] for row in design) for j in range(size)] for i in range(size)]
    right = [sum(row[i] * value for row, value in zip(design, values)) for i in range(size)]
    parameters = _solve(normal, right)
    if parameters is None:
        return None
    residuals = [value - sum(p * x for p, x in zip(parameters, row)) for row, value in zip(design, values)]
    variance = sum(r * r for r in residuals) / (count - size) if count > size else 0.0
    errors = []
    for i in range(size):
        unit = [1.0 if j == i else 0.0 for j in range(size)]
        column = _solve(normal, unit)
        errors.append(math.sqrt(max(0.0, variance * column[i])) if column else 0.0)
    return parameters, residuals, errors


def _rms(values: Sequence[float]) -> float:
    return math.sqrt(sum(v * v for v in values) / len(values)) if values else 0.0


def fitPlane(points: Sequence[tuple[float, float, float]]) -> PlaneFit | None:
    """z = a + b x + c y, or None with fewer than 3 points or points on a line"""
    if len(points) < 3 or _nearlyOnALine([(x, y) for x, y, _ in points]):
        return None
    solved = _leastSquares([[1.0, x, y] for x, y, _ in points], [z for _, _, z in points])
    if solved is None:
        return None
    (a, b, c), residuals, errors = solved
    return PlaneFit(a, b, c, (errors[0], errors[1], errors[2]), _rms(residuals),
                    max(abs(r) for r in residuals), len(points))


def _nearlyOnALine(points: Sequence[tuple[float, float]]) -> bool:
    """True if the XY spread across the best line is under 5 % of the spread along it"""
    meanX = statistics.fmean(x for x, _ in points)
    meanY = statistics.fmean(y for _, y in points)
    xx = statistics.fmean((x - meanX) ** 2 for x, _ in points)
    yy = statistics.fmean((y - meanY) ** 2 for _, y in points)
    xy = statistics.fmean((x - meanX) * (y - meanY) for x, y in points)
    middle, half = (xx + yy) / 2, math.sqrt(((xx - yy) / 2) ** 2 + xy * xy)
    smallest, largest = max(0.0, middle - half), middle + half
    return largest == 0 or math.sqrt(smallest) < 0.05 * math.sqrt(largest)


def fitCircle(points: Sequence[tuple[float, float]]) -> CircleFit | None:
    """Kasa least squares circle. The center standard error comes from the geometric residuals"""
    if len(points) < 3:
        return None
    solved = _leastSquares([[x, y, 1.0] for x, y in points], [x * x + y * y for x, y in points])
    if solved is None:
        return None
    (twiceX, twiceY, constant), _, _ = solved
    centerX, centerY = twiceX / 2, twiceY / 2
    radius = math.sqrt(max(0.0, constant + centerX * centerX + centerY * centerY))
    distances = [math.hypot(x - centerX, y - centerY) for x, y in points]
    residuals = [d - radius for d in distances]
    errorX = errorY = 0.0
    if len(points) > 3:
        jacobian = [[-(x - centerX) / d if d else 0.0, -(y - centerY) / d if d else 0.0, -1.0]
                    for (x, y), d in zip(points, distances)]
        variance = sum(r * r for r in residuals) / (len(points) - 3)
        normal = [[sum(row[i] * row[j] for row in jacobian) for j in range(3)] for i in range(3)]
        columnX = _solve(normal, [1.0, 0.0, 0.0])
        columnY = _solve(normal, [0.0, 1.0, 0.0])
        if columnX and columnY:
            errorX = math.sqrt(max(0.0, variance * columnX[0]))
            errorY = math.sqrt(max(0.0, variance * columnY[1]))
    return CircleFit(centerX, centerY, radius, errorX, errorY, math.hypot(errorX, errorY), _rms(residuals),
                     max(abs(r) for r in residuals), len(points))


def fitLine(xs: Sequence[float], ys: Sequence[float]) -> LineFit | None:
    """y = intercept + slope x, or None with fewer than 2 points or one x"""
    if len(xs) < 2 or len(xs) != len(ys):
        return None
    solved = _leastSquares([[1.0, x] for x in xs], list(ys))
    if solved is None:
        return None
    (intercept, slope), residuals, errors = solved
    return LineFit(intercept, slope, errors[0], errors[1], _rms(residuals), max(abs(r) for r in residuals),
                   len(xs))


def spread(points: Sequence[Sequence[float]]) -> float:
    """max distance from the mean point, in as many dimensions as the points have"""
    if not points:
        return 0.0
    mean = [statistics.fmean(axis) for axis in zip(*points)]
    return max(math.dist(point, mean) for point in points)


def _wrap180(angle: float) -> float:
    return (angle + 180.0) % 360.0 - 180.0


def _circularMean(angles: Sequence[float]) -> float:
    sine = sum(math.sin(math.radians(a)) for a in angles)
    cosine = sum(math.cos(math.radians(a)) for a in angles)
    return math.degrees(math.atan2(sine, cosine)) % 360.0


def _polar(x: float, y: float, center: tuple[float, float] = (0.0, 0.0)) -> tuple[float, float]:
    dx, dy = x - center[0], y - center[1]
    return math.hypot(dx, dy), math.degrees(math.atan2(dy, dx)) % 360.0


def _fromPolar(r: float, theta: float, center: tuple[float, float] = (0.0, 0.0)) -> tuple[float, float]:
    return center[0] + r * math.cos(math.radians(theta)), center[1] + r * math.sin(math.radians(theta))


def _segmentDistance(point: tuple[float, float], start: tuple[float, float], end: tuple[float, float]) -> float:
    dx, dy = end[0] - start[0], end[1] - start[1]
    lengthSquared = dx * dx + dy * dy
    t = 0.0 if lengthSquared == 0 else ((point[0] - start[0]) * dx + (point[1] - start[1]) * dy) / lengthSquared
    t = min(1.0, max(0.0, t))
    return math.hypot(point[0] - start[0] - t * dx, point[1] - start[1] - t * dy)


def _convexHull(points: Sequence[tuple[float, float]]) -> tuple[tuple[float, float], ...]:
    unique = sorted(set(points))
    if len(unique) <= 2:
        return tuple(unique)

    def cross(o, a, b) -> float:
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower: list[tuple[float, float]] = []
    upper: list[tuple[float, float]] = []
    for point in unique:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], point) <= 0:
            lower.pop()
        lower.append(point)
    for point in reversed(unique):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], point) <= 0:
            upper.pop()
        upper.append(point)
    return tuple(lower[:-1] + upper[:-1])


# ---------------------------------------------------------------------------------
#                                      Model
# ---------------------------------------------------------------------------------

@dataclass(frozen=True)
class SweepFit:
    stepsPerRevolution: float
    stdError: float
    jitter: float                 # residual RMS of the window centers, steps
    width: float                  # mean window width, steps
    firstCenter: float            # center of window 0 in the steps of the sweep (0 at the home edge)
    windows: int


@dataclass
class HandModel:
    name: str
    stepsPerRevolution: float | None = None   # the sweep fit, else the gears (section 4.6)
    stepsSource: str = ""                     # "gears" or "sweep fit"
    stepsInUse: float | None = None           # what the tool used when it saved the data
    sweep: SweepFit | None = None
    twelveSteps: float | None = None
    backlashSteps: float | None = None
    circle: CircleFit | None = None
    phi0: float | None = None                 # robot angle of 12 o'clock about the axis
    sign: int | None = None                   # robot angle = phi0 + sign * clock degrees
    frameResidualMax: float | None = None
    top: float | None = None
    underside: float | None = None
    tailTop: float | None = None
    tailUnderside: float | None = None
    length: float | None = None
    widths: tuple[float, ...] = ()
    tailLength: float | None = None
    tailWidth: float | None = None
    droop: LineFit | None = None


@dataclass
class FeederModel:
    n: int
    pick: tuple[float, float, float] | None = None
    spreadXY: float | None = None
    spreadZ: float | None = None
    liftOk: bool | None = None
    pocketYaw: float | None = None
    surfaceZ: float | None = None
    raised: float | None = None
    tallestZ: float | None = None
    hull: tuple[tuple[float, float], ...] = ()
    hullTopZ: float | None = None
    gap: float | None = None
    cycleSeconds: float | None = None


@dataclass
class SiteModel:
    n: int
    inner: tuple[float, float, float] | None = None   # surface z
    outer: tuple[float, float, float] | None = None
    length: float | None = None
    lineAngle: float | None = None
    plane: PlaneFit | None = None                      # z = z0 + radial u + cross v
    z0: float | None = None
    radialSlope: float | None = None                   # mm/mm
    crossSlope: float | None = None

    def surfaceZ(self, x: float, y: float) -> float | None:
        if self.plane is None or self.inner is None or self.lineAngle is None:
            return None
        u, v = _siteUV(self, x, y)
        return self.plane.z(u, v)

    def cell(self, along: float) -> tuple[float, float] | None:
        if self.inner is None or self.outer is None:
            return None
        return (self.inner[0] + along * (self.outer[0] - self.inner[0]),
                self.inner[1] + along * (self.outer[1] - self.inner[1]))


@dataclass
class Section:
    number: str
    title: str
    lines: list[str] = field(default_factory=list)
    warnings: list[str] = field(default_factory=list)
    missing: list[str] = field(default_factory=list)


@dataclass
class Model:
    data: dict
    sections: dict[str, Section] = field(default_factory=dict)
    warnings: list[tuple[str, str]] = field(default_factory=list)   # (id, text)
    missing: list[tuple[str, str]] = field(default_factory=list)    # (id, value)
    readIds: set[str] = field(default_factory=set)
    rfOffset: tuple[float, float, float] | None = None
    r0: tuple[float, float, float] | None = None
    pointerLength: float | None = None
    pointerLengthSource: str = ""                                    # "RF.ref" or "HEAD.pointer"
    probeLengths: dict[str, float] = field(default_factory=dict)     # "pointer" and "block"
    clearPitch: float | None = None
    placePitch: float | None = None
    blockCorner: float | None = None
    rCorner: float | None = None
    rFlat: float | None = None
    cornerAngle: float | None = None
    rotAngle: float | None = None
    headRadiusBare: float | None = None
    headRadius: float | None = None
    stickOut: float | None = None
    lowestBare: float | None = None
    lowestHeld: float | None = None
    axis: tuple[float, float] | None = None
    dialPlane: PlaneFit | None = None
    bowl: float | None = None
    capDia: float | None = None
    capTop: float | None = None
    hands: dict[str, HandModel] = field(default_factory=lambda: {name: HandModel(name) for name in HAND_NAMES})
    handsTop: float | None = None
    margin: float = 10.0
    zClearBare: float | None = None
    zClearHeld: float | None = None
    feeders: dict[int, FeederModel] = field(default_factory=lambda: {n: FeederModel(n) for n in range(4)})
    sites: dict[int, SiteModel] = field(default_factory=lambda: {n: SiteModel(n) for n in range(4)})
    feederGaps: dict[int, float | None] = field(default_factory=dict)
    feederHulls: dict[int, tuple[tuple[float, float], ...]] = field(default_factory=dict)
    feederHullTopZ: dict[int, float | None] = field(default_factory=dict)
    zoneFaces: dict[str, tuple[tuple[float, float], ...]] = field(default_factory=dict)
    zoneTopZ: dict[str, float | None] = field(default_factory=dict)   # None: up to the ceiling or unknown


# ---------------------------------------------------------------------------------
#                                  Data access
# ---------------------------------------------------------------------------------

def loadData(path: Path) -> dict:
    """the teach file as a dict. Raises OSError or ValueError if it cannot be read as a JSON object"""
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError("the file does not hold a JSON object")
    return data


def _item(model: Model, itemId: str) -> dict | None:
    model.readIds.add(itemId)
    items = model.data.get("items")
    item = items.get(itemId) if isinstance(items, dict) else None
    return item if isinstance(item, dict) else None


def _allSamples(model: Model, itemId: str) -> list[dict]:
    item = _item(model, itemId)
    samples = item.get("samples") if item else None
    return [s for s in samples if isinstance(s, dict)] if isinstance(samples, list) else []


def _samples(model: Model, itemId: str) -> list[dict]:
    return [s for s in _allSamples(model, itemId) if not s.get("skipped")]


def _skipped(model: Model, itemId: str) -> bool:
    item = _item(model, itemId)
    if item is None:
        return False
    return item.get("status") == "skipped" or any(s.get("skipped") for s in _allSamples(model, itemId))


def _byIndex(samples: list[dict], index: int) -> dict | None:
    found = [s for s in samples if s.get("index") == index]
    return found[-1] if found else None


def _float(value) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    return float(value) if math.isfinite(value) else None


def guardProblem(itemId: str, value: float) -> str | None:
    """why the guards must ignore this typed value, or None if they can use it"""
    item = ITEMS_BY_ID.get(itemId)
    if item is None or item.minValue is None or item.maxValue is None:
        return None
    if itemId in GUARD_RANGE_IDS and not item.minValue <= value <= item.maxValue:
        return f"{value:g} is outside {item.minValue:g} to {item.maxValue:g} {item.unit}"
    if itemId in GUARD_LOW_IDS and value < item.minValue:
        return f"{value:g} is below {item.minValue:g} {item.unit}"
    return None


def _rawNumbers(model: Model, itemId: str) -> list[float]:
    return [v for v in (_float(s.get("value")) for s in _samples(model, itemId)) if v is not None]


def _numbers(model: Model, itemId: str) -> list[float]:
    """the typed numbers the model may use: a value that makes a guard less strict is left out (section 4.1)"""
    return [v for v in _rawNumbers(model, itemId) if guardProblem(itemId, v) is None]


def _number(model: Model, itemId: str, index: int | None = None) -> float | None:
    samples = _samples(model, itemId)
    if index is not None:
        sample = _byIndex(samples, index)
        value = _float(sample.get("value")) if sample else None
        return None if value is None or guardProblem(itemId, value) else value
    values = _numbers(model, itemId)
    return values[-1] if values else None


def _word(model: Model, itemId: str) -> str | None:
    for sample in reversed(_samples(model, itemId)):
        if isinstance(sample.get("value"), str):
            return sample["value"]
    return None


def _text(model: Model, itemId: str) -> str | None:
    for sample in reversed(_samples(model, itemId)):
        if isinstance(sample.get("text"), str):
            return sample["text"]
    return None


def _answer(model: Model, itemId: str, index: int | None = None) -> bool | None:
    samples = _samples(model, itemId)
    sample = _byIndex(samples, index) if index is not None else (samples[-1] if samples else None)
    answer = sample.get("answer") if sample else None
    return answer if isinstance(answer, bool) else None


def _result(sample: dict | None) -> dict:
    result = sample.get("result") if sample else None
    return result if isinstance(result, dict) else {}


def _xyz(value) -> tuple[float, float, float] | None:
    if isinstance(value, dict):
        value = [value.get("x"), value.get("y"), value.get("z")]
    if isinstance(value, (list, tuple)) and len(value) == 3:
        numbers = [_float(v) for v in value]
        if all(v is not None for v in numbers):
            return numbers[0], numbers[1], numbers[2]
    return None


def _arm(sample: dict | None) -> tuple[float, float, float] | None:
    return _xyz(sample.get("arm")) if isinstance(sample, dict) else None


armOf = _arm


def _probe(sample: dict) -> str:
    return "block" if sample.get("probe") == "block" else "pointer"


def _contact(itemId: str, sample: dict) -> str:
    contact = sample.get("contact")
    if isinstance(contact, str):
        return contact
    item = ITEMS_BY_ID.get(itemId)
    index = sample.get("index")
    if item and isinstance(index, int) and 0 <= index < item.repeats and item.samples[index].contact:
        return item.samples[index].contact
    return item.contact if item else "none"


def probeLength(model: Model, probe: str) -> float | None:
    """how far the probe tip reaches below the magnet face, or None if the data does not give it"""
    return model.probeLengths.get(probe)


def saneProbeLength(probe: str, value) -> float | None:
    """the value if it is a finite length inside the sane range of this probe, else None"""
    low, high = PROBE_LENGTH_RANGE[probe]
    value = _float(value)
    return value if value is not None and low <= value <= high else None


def safeHeldDrop(value, held: str) -> float:
    """a heldDrop the guards can trust: the value if it is finite and at least the smallest sane length of the
    held object, else the default of section 0.5. A held object never makes the guards lower than the magnet"""
    value = _float(value)
    if value is None or value < PROBE_LENGTH_RANGE[held][0]:
        return DEFAULT_HELD_DROP[held]
    return value


def surfaceHeldDrop(value, held: str) -> float:
    """the held length to take off a saved sample to find its surface. The large default of safeHeldDrop is
    safe for a guard but puts a surface too low. So an unknown or insane length gives the smallest sane length
    here, and the derived surface errs high"""
    sane = saneProbeLength(held, value)
    return PROBE_LENGTH_RANGE[held][0] if sane is None else sane


def refLengthProblem(bare: Sequence[float], tip: Sequence[float], probe: str) -> str | None:
    """why the two RF.ref samples cannot give the probe length, or None if they can"""
    apart = math.hypot(tip[0] - bare[0], tip[1] - bare[1])
    if apart > REF_XY_TOLERANCE:
        return (f"the RF.ref samples are {apart:.1f} mm apart in XY, more than {REF_XY_TOLERANCE:g} mm. "
                "Both must be on the R0 mark")
    length = tip[2] - bare[2]
    low, high = PROBE_LENGTH_RANGE[probe]
    if not low <= length <= high:
        return (f"the RF.ref {probe} length is {length:.1f} mm, outside {low:g} to {high:g} mm. The tip sample "
                "must be higher than the bare magnet sample by the probe length")
    return None


def _surfaceZ(model: Model, itemId: str, sample: dict) -> float | None:
    """the surface height of a teach-arm sample in the magnet-face frame (section 0.2)"""
    arm = _arm(sample)
    if arm is None:
        return None
    contact = _contact(itemId, sample)
    if contact in POINTER_CONTACTS:
        length = probeLength(model, _probe(sample))
        return None if length is None else arm[2] - length
    if contact == "block":
        return None if model.placePitch is None else arm[2] - model.placePitch
    return arm[2]


def _surfacePoints(model: Model, itemId: str, samples: list[dict] | None = None) \
        -> list[tuple[float, float, float]]:
    points = []
    for sample in samples if samples is not None else _samples(model, itemId):
        arm, z = _arm(sample), _surfaceZ(model, itemId, sample)
        if arm is not None and z is not None:
            points.append((arm[0], arm[1], z))
    return points


def _probes(model: Model, itemId: str) -> set[str]:
    return {_probe(s) for s in _samples(model, itemId) if _contact(itemId, s) in POINTER_CONTACTS}


# ---------------------------------------------------------------------------------
#                                 Report lines
# ---------------------------------------------------------------------------------

def _fmt(value: float | None, digits: int = 2) -> str:
    return "?" if value is None else f"{value:.{digits}f}"


def _section(model: Model, number: str, title: str) -> Section:
    section = Section(number, title)
    model.sections[number] = section
    return section


def _line(section: Section, name: str, value: str, unit: str = "", sources: Sequence[str] = (),
          count: int | None = None, rms: float | None = None, maxResidual: float | None = None,
          extra: str = "") -> None:
    details = [", ".join(sources)] if sources else []
    if count is not None:
        details.append(f"n={count}")
    if rms is not None:
        details.append(f"rms {_fmt(rms, 3)}")
    if maxResidual is not None:
        details.append(f"max {_fmt(maxResidual, 3)}")
    if extra:
        details.append(extra)
    text = f"{name}: {value}" + (f" {unit}" if unit else "")
    section.lines.append(text + (f"  ({', '.join(details)})" if details else ""))


def _warn(model: Model, section: Section, itemId: str, text: str) -> None:
    if (itemId, text) in model.warnings:
        return
    model.warnings.append((itemId, text))
    section.warnings.append(f"WARN {itemId}: {text}")


def _missing(model: Model, section: Section, itemId: str, value: str) -> None:
    if (itemId, value) in model.missing:
        return
    model.missing.append((itemId, value))
    section.missing.append(f"MISSING {itemId}: needed for {value}")


def _need(model: Model, section: Section, itemId: str, value: str, found) -> bool:
    if found is None or found == [] or found == ():
        _missing(model, section, itemId, value)
        return False
    return True


def _probeNote(model: Model, section: Section, itemIds: Sequence[str], xy: bool) -> str:
    probes = set().union(*(_probes(model, itemId) for itemId in itemIds)) if itemIds else set()
    for itemId in itemIds:
        if len(_probes(model, itemId)) > 1:
            _warn(model, section, itemId, "mixes pointer and block probe samples")
    if xy and "block" in probes and BLOCK_PROBE_NOTE not in section.lines:
        section.lines.append(BLOCK_PROBE_NOTE)
    return f"probe {'+'.join(sorted(probes))}" if probes else ""


def _oldToRobot(model: Model, r: float, theta: float, z: float) -> tuple[float, float, float] | None:
    if model.rfOffset is None:
        return None
    x, y = _fromPolar(r, theta)
    return x - model.rfOffset[0], y - model.rfOffset[1], z - model.rfOffset[2]


def _xyzText(point: Sequence[float] | None) -> str:
    return "?" if point is None else f"x {point[0]:.1f} y {point[1]:.1f} z {point[2]:.1f}"


def _texts(model: Model, section: Section, itemIds: Sequence[str]) -> None:
    """print each typed text or value of these items: '<id> <label>: <text>'"""
    for itemId in itemIds:
        for sample in _samples(model, itemId):
            value = sample.get("text") if isinstance(sample.get("text"), str) else sample.get("value")
            if value is None:
                continue
            label = f" {sample['label']}" if sample.get("label") else ""
            section.lines.append(f"{itemId}{label}: {value}")


# ---------------------------------------------------------------------------------
#                              4.1 Data health
# ---------------------------------------------------------------------------------

def _health(model: Model) -> None:
    section = _section(model, "4.1", "Data health")
    items = model.data.get("items") if isinstance(model.data.get("items"), dict) else {}
    for group in GROUPS:
        counts = {"done": 0, "partial": 0, "skipped": 0, "missing": 0}
        for item in group.items:
            status = items.get(item.id, {}).get("status") if isinstance(items.get(item.id), dict) else None
            counts[status if status in counts else "missing"] += 1
        section.lines.append(f"{group.id}: " + ", ".join(f"{count} {name}" for name, count in counts.items()))
    for item in ITEMS:
        record = items.get(item.id) if isinstance(items.get(item.id), dict) else {}
        if record.get("status") == "skipped":
            section.lines.append(f"SKIPPED {item.id} {item.title}: {record.get('skipReason') or 'no reason'}")
        samples = record.get("samples") if isinstance(record.get("samples"), list) else []
        for sample in samples:
            if isinstance(sample, dict) and sample.get("skipped"):
                index = sample.get("index") if isinstance(sample.get("index"), int) else 0
                label = sample.get("label") or f"sample {index + 1}"
                section.lines.append(f"SKIPPED {item.id} {label}: {sample.get('skipReason') or 'no reason'}")
    _guardInputs(model, section)
    pi = _text(model, "SYS.pi")
    section.lines.append(f"Pi: {pi or '?'}   network: {_text(model, 'SYS.net') or '?'}")
    _sessions(model, section)
    _sysLcd(model, section)
    offset = _xyz(_result(_byIndex(_samples(model, "RF.offset"), 0) or
                          (_samples(model, "RF.offset") or [None])[-1]).get("offset"))
    model.rfOffset = offset
    if _need(model, section, "RF.offset", "the old nominals in robot coordinates", offset):
        _line(section, "RF.offset (user - robot)", _xyzText(offset), "mm", ["RF.offset"])
        if any(abs(v) > 0.0 for v in offset):
            _warn(model, section, "RF.offset", f"the user offset is not 0.0 ({_xyzText(offset)})")
    front = _answer(model, "RF.front")
    if _need(model, section, "RF.front", "the robot frame check", front):
        _line(section, "RF.front", "yes" if front else "no", sources=["RF.front"])
        if not front:
            _warn(model, section, "RF.front", "the head did not move to the front middle: the robot frame is wrong")


def _guardInputs(model: Model, section: Section) -> None:
    """WARN on each typed value that the guards ignore, so no guard gets less strict in silence"""
    for itemId in sorted(GUARD_LOW_IDS | GUARD_RANGE_IDS):
        item = ITEMS_BY_ID[itemId]
        for sample in _samples(model, itemId):
            raw = sample.get("value")
            if raw is None or (isinstance(raw, str) and raw in item.words):
                continue
            value = _float(raw)
            problem = f"{raw!r} is not a number" if value is None else guardProblem(itemId, value)
            if problem:
                label = sample.get("label") or "the value"
                _warn(model, section, itemId, f"{label}: {problem}. The guards ignore it. Measure it again")


def _sessions(model: Model, section: Section) -> None:
    sessions = [s for s in model.data.get("sessions", []) if isinstance(s, dict)] \
        if isinstance(model.data.get("sessions"), list) else []
    versions = sorted({str(s.get("dpeaDPiVersion")) for s in sessions})
    probes = sorted({str(s.get("probe", "pointer")) for s in sessions})
    section.lines.append(f"sessions: {len(sessions)}   dpeaDPi {', '.join(versions) or '?'}   "
                         f"simulated {model.data.get('simulated')}   probe {', '.join(probes) or '?'}")
    if not sessions:
        _missing(model, section, "sessions", "the session records")
        return
    first = sessions[0]
    for session in sessions[1:]:
        if session.get("robotConfig") != first.get("robotConfig"):
            _warn(model, section, "sessions", f"session {session.get('id')} has a different robotConfig "
                                              f"than session {first.get('id')}")
        for hand in HAND_NAMES:
            now = (session.get("hands") or {}).get(hand, {}).get("stepsPerRevolution")
            then = (first.get("hands") or {}).get(hand, {}).get("stepsPerRevolution")
            if now != then:
                _warn(model, section, "sessions", f"session {session.get('id')} uses {hand} steps/rev {now}, "
                                                  f"session {first.get('id')} used {then}")
    changes = [s.get("id") for s in sessions if s.get("configChangedAfter") and isinstance(s.get("id"), int)]
    if not changes:
        return
    items = model.data.get("items") if isinstance(model.data.get("items"), dict) else {}
    for itemId, item in items.items():
        definition = ITEMS_BY_ID.get(itemId)
        if definition is None or definition.kind != "teachArm" or not isinstance(item, dict):
            continue
        for sample in item.get("samples", []):
            if not isinstance(sample, dict) or sample.get("skipped") or not isinstance(sample.get("session"), int):
                continue
            later = [c for c in changes if c > sample["session"]]
            if later:
                _warn(model, section, itemId, f"sample {sample.get('index')} ({sample.get('label', '')}) was "
                                              f"taken before the robot configuration changed in session {later[0]}")


def _parseFlag(text: str) -> float | None:
    words = {"true": 1.0, "yes": 1.0, "on": 1.0, "false": 0.0, "no": 0.0, "off": 0.0}
    if text.lower() in words:
        return words[text.lower()]
    try:
        return float(text)
    except ValueError:
        return None


def _sysLcd(model: Model, section: Section) -> None:
    text = _text(model, "SYS.lcd")
    if not _need(model, section, "SYS.lcd", "the board configuration check", text):
        return
    fields = [part.strip() for part in text.split(",")]
    if len(fields) != len(SYS_LCD_FIELDS):
        _warn(model, section, "SYS.lcd", f"{len(fields)} values typed, expected {len(SYS_LCD_FIELDS)}")
        return
    expected = dict(deltaSetup.robotConfig())
    expected |= {"userOffsetX": 0.0, "userOffsetY": 0.0, "userOffsetZ": 0.0}
    for name, typed in zip(SYS_LCD_FIELDS, fields):
        value = _parseFlag(typed)
        want = float(expected[name])
        _line(section, f"SYS.lcd {name}", typed, extra=f"setup {want:g}")
        if value is None or abs(value - want) > 0.01:
            _warn(model, section, "SYS.lcd", f"{name} is {typed} on the board, LinearDeltaRobotSetup has {want:g}")
    notOnLcd = [name for name in expected if name not in SYS_LCD_FIELDS]
    section.lines.append("not on the LCD: " + ", ".join(notOnLcd))


# ---------------------------------------------------------------------------------
#                       4.2 Reference, pointer and drift
# ---------------------------------------------------------------------------------

def _reference(model: Model) -> None:
    section = _section(model, "4.2", "Reference, pointer and drift")
    samples = _samples(model, "RF.ref")
    bare, tip = _byIndex(samples, 0), _byIndex(samples, 1)
    model.r0 = _arm(tip)
    headPointer = _number(model, "HEAD.pointer")
    refProbe = _probe(tip) if tip else "pointer"
    measured = model.r0 is not None and _arm(bare) is not None
    problem = refLengthProblem(_arm(bare), model.r0, refProbe) if measured else None
    if problem:
        _warn(model, section, "RF.ref", f"{problem}. The guards do not use it. Take RF.ref again")
    if measured and not problem:
        model.pointerLength = model.r0[2] - _arm(bare)[2]
        model.pointerLengthSource = "RF.ref"
        model.probeLengths[refProbe] = model.pointerLength
        _line(section, "pointerLength", _fmt(model.pointerLength, 3), "mm", ["RF.ref"], 2,
              extra=f"probe {refProbe}")
        if refProbe == "pointer" and headPointer is not None and abs(model.pointerLength - headPointer) > 0.3:
            _warn(model, section, "RF.ref", f"pointerLength {model.pointerLength:.2f} differs from HEAD.pointer "
                                            f"{headPointer:.2f} by more than 0.3 mm")
    elif headPointer is not None:
        model.pointerLength = headPointer
        model.pointerLengthSource = "HEAD.pointer"
        _line(section, "pointerLength", _fmt(headPointer, 3), "mm", ["HEAD.pointer"], 1)
        _warn(model, section, "RF.ref", POINTER_FROM_CALIPERS)
    else:
        _missing(model, section, "RF.ref", "pointerLength")
    if "pointer" not in model.probeLengths and headPointer is not None:
        model.probeLengths["pointer"] = headPointer
    if "block" not in model.probeLengths and model.clearPitch is not None:
        blockLength = saneProbeLength("block", model.clearPitch)
        if blockLength is None:
            _warn(model, section, "BLK.height", f"clearPitch {model.clearPitch:.2f} is outside "
                                                f"{PROBE_LENGTH_RANGE['block'][0]:g} to "
                                                f"{PROBE_LENGTH_RANGE['block'][1]:g} mm: the block probe length is "
                                                "unknown")
        else:
            model.probeLengths["block"] = blockLength
    _probeLengthCheck(model, section, refProbe)
    if _need(model, section, "RF.ref", "R0", model.r0):
        _line(section, "R0", _xyzText(model.r0), "mm", ["RF.ref"], 1)
    _pointerOffset(model, section)
    _drifts(model, section)


def _probeLengthCheck(model: Model, section: Section, refProbe: str) -> None:
    items = model.data.get("items") if isinstance(model.data.get("items"), dict) else {}
    used = set()
    for itemId in sorted(REQUIRED_IDS & set(items) - {"RF.ref"}):
        used |= _probes(model, itemId)
    for probe in sorted(used - {refProbe}):
        if model.pointerLengthSource == "RF.ref":
            _warn(model, section, "RF.ref", f"samples use the {probe} probe, but RF.ref measured the {refProbe} "
                                            f"probe. Their heights use {_fmt(probeLength(model, probe))} mm")


def _pointerOffset(model: Model, section: Section) -> None:
    samples = _samples(model, "RF.pointer")
    first, second = _arm(_byIndex(samples, 0)), _arm(_byIndex(samples, 1))
    model.rotAngle = _number(model, "HEAD.rotAngle")
    if not (_need(model, section, "RF.pointer", "the pointer offset", first and second)
            and _need(model, section, "HEAD.rotAngle", "the pointer offset", model.rotAngle)):
        return
    divisor = 2 * math.sin(math.radians(model.rotAngle) / 2)
    if abs(divisor) < 1e-6:
        section.lines.append("pointer offset: unknown (HEAD.rotAngle is 0)")
        return
    offset = math.hypot(second[0] - first[0], second[1] - first[1]) / abs(divisor)
    _line(section, "pointer offset", _fmt(offset, 3), "mm", ["RF.pointer", "HEAD.rotAngle"], 2,
          extra=_probeNote(model, section, ["RF.pointer"], xy=False))
    if offset > 0.5:
        _warn(model, section, "RF.pointer", f"pointer offset {offset:.2f} mm: re-seat the pointer, its XY is off")


def _deltaToR0(model: Model, sample: dict) -> tuple[float, float, float, float] | None:
    arm = _arm(sample)
    if arm is None or model.r0 is None:
        return None
    dx, dy, dz = (arm[i] - model.r0[i] for i in range(3))
    return dx, dy, dz, math.sqrt(dx * dx + dy * dy + dz * dz)


def _deltaText(delta: tuple[float, float, float, float]) -> str:
    return f"dx {delta[0]:.2f} dy {delta[1]:.2f} dz {delta[2]:.2f} |d| {delta[3]:.2f}"


def _drifts(model: Model, section: Section) -> None:
    if model.r0 is None:
        return
    for itemId in ("RF.repeat", "RF.rehome", *DRIFT_ITEMS):
        samples = _samples(model, itemId)
        if not samples:
            _missing(model, section, itemId, "the drift checks")
        for sample in samples:
            delta = _deltaToR0(model, sample)
            if delta is None:
                continue
            _line(section, f"{itemId} {sample.get('label') or ''}".rstrip(), _deltaText(delta), "mm", [itemId])
            if delta[3] > 0.3:
                _warn(model, section, itemId, f"{delta[3]:.2f} mm from R0: the arm lost steps or the frame moved")
    for itemId in ("RF.repeat", "RF.rehome"):
        points = [a for a in (_arm(s) for s in _samples(model, itemId)) if a is not None]
        if len(points) >= 2:
            value = spread(points)
            _line(section, f"{itemId} repeatability", _fmt(value, 3), "mm", [itemId], len(points))
            if value > 0.3:
                _warn(model, section, itemId, f"repeatability {value:.2f} mm is more than 0.3 mm")
    drifts = []
    for itemId in DRIFT_ITEMS:
        samples = _samples(model, itemId)
        delta = _deltaToR0(model, samples[-1]) if samples else None
        if delta is not None:
            drifts.append(delta[3])
    if len(drifts) >= 2 and all(later - earlier >= 0.1 for earlier, later in zip(drifts, drifts[1:])):
        _warn(model, section, "drift", "the drift grows over the survey: " + ", ".join(f"{d:.2f}" for d in drifts))
    fast = _samples(model, "TIME.fastRepeat")
    delta = _deltaToR0(model, fast[-1]) if fast else None
    if fast and delta is not None:
        _line(section, "TIME.fastRepeat", _deltaText(delta), "mm", ["TIME.fastRepeat"])
        if delta[3] > 0.3:
            _warn(model, section, "TIME.fastRepeat", f"{delta[3]:.2f} mm from R0: steps lost at 120 mm/s")


# ---------------------------------------------------------------------------------
#                                  4.3 Blocks
# ---------------------------------------------------------------------------------

def _blocks(model: Model) -> None:
    section = _section(model, "4.3", "Blocks")
    heights = _numbers(model, "BLK.height")
    if _need(model, section, "BLK.height", "clearPitch", heights):
        mean = statistics.fmean(heights)
        sd = statistics.stdev(heights) if len(heights) > 1 else 0.0
        model.clearPitch = max(heights)
        _line(section, "block height", f"mean {mean:.3f} sd {sd:.3f} max {max(heights):.3f}", "mm",
              ["BLK.height"], len(heights))
        _line(section, "clearPitch", _fmt(model.clearPitch, 3), "mm", ["BLK.height"], len(heights))
        if not 29.5 <= mean <= 30.5:
            _warn(model, section, "BLK.height", f"mean height {mean:.2f} is outside 29.5 to 30.5")
        if sd > 0.2:
            _warn(model, section, "BLK.height", f"height sd {sd:.2f} is more than 0.2")
        if max(heights) - min(heights) > 0.6:
            _warn(model, section, "BLK.height", f"heights spread {max(heights) - min(heights):.2f} mm, over 0.6")
    stacks = _numbers(model, "BLK.stack")
    if stacks:
        model.placePitch = statistics.fmean(stacks) / 8
        _line(section, "placePitch", _fmt(model.placePitch, 3), "mm", ["BLK.stack"], len(stacks))
    elif heights:
        model.placePitch = statistics.fmean(heights)
        _missing(model, section, "BLK.stack", "placePitch (the mean block height stands in)")
        _line(section, "placePitch", _fmt(model.placePitch, 3), "mm", ["BLK.height"], len(heights))
    else:
        _missing(model, section, "BLK.stack", "placePitch")
    if model.clearPitch is not None and model.placePitch is not None \
            and model.clearPitch - model.placePitch > 0.5:
        _warn(model, section, "BLK.stack", f"clearPitch - placePitch is {model.clearPitch - model.placePitch:.2f} "
                                           "mm, more than 0.5")
    widths = _numbers(model, "BLK.width")
    if _need(model, section, "BLK.width", "the block corner radius", widths):
        model.blockCorner = max(widths) * math.sqrt(2) / 2
        _line(section, "block width max", _fmt(max(widths), 3), "mm", ["BLK.width"], len(widths))
        _line(section, "block corner radius", _fmt(model.blockCorner, 2), "mm", ["BLK.width"], len(widths))


# ---------------------------------------------------------------------------------
#                             4.4 Head circle and support
# ---------------------------------------------------------------------------------

def headSupport(direction: float, model: Model) -> float:
    """distance from the magnet center to the hexagon edge in this robot direction (deg)"""
    if model.rFlat is None or model.cornerAngle is None:
        return model.rCorner if model.rCorner is not None else OLD_HEAD_RADIUS
    fromNormal = (direction - model.cornerAngle - 30.0) % 60.0
    angle = min(fromNormal, 60.0 - fromNormal)
    return model.rFlat / math.cos(math.radians(angle))


def _head(model: Model) -> None:
    section = _section(model, "4.4", "Head circle and support")
    corners = _numbers(model, "HEAD.corner")
    flats = _numbers(model, "HEAD.flats")
    if _need(model, section, "HEAD.corner", "rCorner and the head circle", corners):
        model.rCorner = max(corners)
        _line(section, "rCorner", _fmt(model.rCorner), "mm", ["HEAD.corner"], len(corners))
    if _need(model, section, "HEAD.flats", "rFlat and the structure faces", flats):
        model.rFlat = statistics.fmean(flats) / 2
        _line(section, "rFlat", _fmt(model.rFlat), "mm", ["HEAD.flats"], len(flats))
    if model.rCorner is not None and model.rFlat:
        ratio = model.rCorner / model.rFlat
        _line(section, "rCorner / rFlat", _fmt(ratio, 3), extra="regular hexagon 1.155")
        if not 1.10 <= ratio <= 1.21:
            _warn(model, section, "HEAD.flats", f"rCorner / rFlat is {ratio:.3f}, not a regular hexagon "
                                                "(1.10 to 1.21)")
        if model.rCorner < model.rFlat:
            _warn(model, section, "HEAD.corner", "rCorner is smaller than rFlat")
    elif model.rFlat is not None:
        _warn(model, section, "HEAD.flats", "HEAD.corner is missing, so no check confirms rFlat. The head circle "
                                            "grows to the corner that the flats imply. Measure HEAD.corner.")
    model.cornerAngle = _number(model, "RF.corner")
    if _need(model, section, "RF.corner", "the hexagon orientation (rCorner stands in)", model.cornerAngle):
        _line(section, "hexagon corner angle", _fmt(model.cornerAngle, 1), "deg", ["RF.corner"])
    rotShift = _numbers(model, "MAG.rotShift")
    _need(model, section, "MAG.rotShift", "rBlock", rotShift)
    rBlock = None if model.blockCorner is None else model.blockCorner + max(rotShift, default=0.0)
    terms = {"rCorner": model.rCorner, "HEAD.rotor": _number(model, "HEAD.rotor"),
             "HEAD.tubeSwing": _number(model, "HEAD.tubeSwing")}
    for name, itemId in (("HEAD.rotor", "HEAD.rotor"), ("HEAD.tubeSwing", "HEAD.tubeSwing")):
        _need(model, section, itemId, "headRadiusBare", terms[name])
    known = {name: value for name, value in terms.items() if value is not None}
    if model.rFlat is not None:
        # The structure faces use rFlat as the support distance, so the head circle covers the corner it implies
        known["rFlat corner"] = model.rFlat * 2 / math.sqrt(3)
    sources = list(known)
    if model.rCorner is None:
        # The old radius stands in for the missing corner term only. A larger measured term still wins
        known["old head radius"] = OLD_HEAD_RADIUS
    winner = max(known, key=lambda name: known[name])
    model.headRadiusBare = known[winner]
    partial = "" if all(value is not None for value in terms.values()) else ", some terms are missing"
    _line(section, "headRadiusBare", _fmt(model.headRadiusBare), "mm", sources, extra=f"{winner} wins{partial}")
    if rBlock is not None:
        model.headRadius = max(model.headRadiusBare, rBlock)
        winner = "rBlock" if rBlock > model.headRadiusBare else winner
        _line(section, "rBlock", _fmt(rBlock), "mm", ["BLK.width", "MAG.rotShift"])
        _line(section, "headRadius", _fmt(model.headRadius), "mm", extra=f"{winner} wins")
    _headHeights(model, section)


def _headHeights(model: Model, section: Section) -> None:
    model.stickOut = _number(model, "HEAD.stickOut")
    height = _number(model, "HEAD.height")
    tubeDrop = _number(model, "HEAD.tubeDrop")
    _need(model, section, "HEAD.height", "the head top", height)
    if not (_need(model, section, "HEAD.stickOut", "the head underside", model.stickOut)
            and _need(model, section, "HEAD.tubeDrop", "the lowest point of the bare head", tubeDrop)):
        return
    tubeLow = model.stickOut - tubeDrop
    model.lowestBare = min(0.0, model.stickOut, tubeLow)
    _line(section, "underside", _fmt(model.stickOut, 1), "mm above the magnet face", ["HEAD.stickOut"])
    if height is not None:
        _line(section, "top", _fmt(model.stickOut + height, 1), "mm above the magnet face",
              ["HEAD.stickOut", "HEAD.height"])
    _line(section, "tubeLow", _fmt(tubeLow, 1), "mm above the magnet face", ["HEAD.tubeDrop"])
    _line(section, "lowestBare", _fmt(model.lowestBare, 1), "mm above the magnet face")
    if model.clearPitch is not None:
        model.lowestHeld = min(model.lowestBare, -model.clearPitch)
        _line(section, "lowestHeld", _fmt(model.lowestHeld, 2), "mm above the magnet face",
              ["BLK.height", "HEAD.stickOut", "HEAD.tubeDrop"], extra="the lower of the block bottom and the bare head")
    if tubeLow < 0:
        _warn(model, section, "HEAD.tubeDrop", "a hanging tube is lower than the magnet face")


# ---------------------------------------------------------------------------------
#                          4.5 Clock axis and dial plane
# ---------------------------------------------------------------------------------

def dialZ(model: Model, x: float, y: float) -> float | None:
    """dial height (magnet-face frame) at this XY from the dial plane, or None"""
    return None if model.dialPlane is None else model.dialPlane.z(x, y)


def _axisAndDial(model: Model) -> None:
    section = _section(model, "4.5", "Clock axis and dial plane")
    circles = {}
    for hand in HAND_NAMES:
        itemId = f"HR.{HAND_PREFIX[hand]}Tip"
        points = [(a[0], a[1]) for a in (_arm(s) for s in _samples(model, itemId)) if a is not None]
        circle = fitCircle(points) if len(points) >= 5 else None
        if not _need(model, section, itemId, "the clock axis", circle):
            continue
        circles[hand] = circle
        model.hands[hand].circle = circle
        _line(section, f"{hand} tip circle center", f"x {circle.x:.2f} y {circle.y:.2f} r {circle.radius:.2f}",
              "mm", [itemId], circle.count, circle.rms, circle.maxResidual,
              f"se {circle.centerStdError:.3f}, {_probeNote(model, section, [itemId], xy=True)}".rstrip(", "))
        if circle.maxResidual > 1.0:
            _warn(model, section, itemId, f"circle residual max {circle.maxResidual:.2f} mm is more than 1 mm")
        length = _number(model, f"KB.{HAND_PREFIX[hand]}Length")
        if length is not None and abs(circle.radius + 20 - length) > 10:
            _warn(model, section, itemId, f"tip mark radius + 20 is {circle.radius + 20:.1f}, "
                                          f"KB.{HAND_PREFIX[hand]}Length is {length:.1f}")
    if circles:
        model.axis = (statistics.fmean(c.x for c in circles.values()),
                      statistics.fmean(c.y for c in circles.values()))
        _line(section, "clock axis", f"x {model.axis[0]:.2f} y {model.axis[1]:.2f}", "mm",
              [f"HR.{HAND_PREFIX[h]}Tip" for h in circles])
    if len(circles) == 2:
        minute, hour = circles["minute"], circles["hour"]
        difference = math.hypot(minute.x - hour.x, minute.y - hour.y)
        combined = math.hypot(minute.centerStdError, hour.centerStdError)
        _line(section, "center difference", _fmt(difference, 3), "mm", extra=f"combined se {combined:.3f}")
        if difference > 2.0 or (difference > 2 * combined and difference > 0.1):
            _warn(model, section, "HR.hrTip", f"the minute and hour circles disagree by {difference:.2f} mm")
    _cap(model, section)
    _dialPlane(model, section)


def _cap(model: Model, section: Section) -> None:
    samples = _samples(model, "HR.cap")
    arm = _arm(samples[-1]) if samples else None
    model.capDia = _number(model, "KB.capDia")
    if arm is not None and model.axis is not None:
        distance = math.hypot(arm[0] - model.axis[0], arm[1] - model.axis[1])
        _line(section, "HR.cap XY vs axis", _fmt(distance, 2), "mm", ["HR.cap"])
        if distance > 2.0:
            _warn(model, section, "HR.cap", f"the cap is {distance:.2f} mm from the fitted axis")


def _dialPlane(model: Model, section: Section) -> None:
    points = []
    for itemId in DIAL_ITEMS:
        found = _surfacePoints(model, itemId)
        _need(model, section, itemId, "the dial plane", found)
        points += found
    plane = fitPlane(points)
    if plane is None:
        return
    model.dialPlane = plane
    tilt = math.degrees(math.atan(math.hypot(plane.b, plane.c)))
    downhill = (math.degrees(math.atan2(plane.c, plane.b)) + 180.0) % 360.0
    center = model.axis or (0.0, 0.0)
    _line(section, "dial plane z at the axis", _fmt(plane.z(*center), 2), "mm", DIAL_ITEMS, plane.count,
          plane.rms, plane.maxResidual, _probeNote(model, section, DIAL_ITEMS, xy=False))
    _line(section, "dial tilt", f"{tilt:.3f} deg, downhill toward {downhill:.1f}", "deg")
    if plane.rms > 0.3:
        _warn(model, section, "DIAL.r330", f"dial plane residual RMS {plane.rms:.2f} mm is more than 0.3 mm")
    if len(points) >= 5:
        design = [[1.0, x, y, (x - center[0]) ** 2 + (y - center[1]) ** 2] for x, y, _ in points]
        solved = _leastSquares(design, [z for _, _, z in points])
        if solved is not None:
            model.bowl = solved[0][3] * 330.0 ** 2
            _line(section, "bowl at r 330", _fmt(model.bowl, 3), "mm", DIAL_ITEMS, len(points))
            if abs(model.bowl) > 0.5:
                _warn(model, section, "DIAL.r330", f"bowl {model.bowl:.2f} mm at r 330: delta calibration error "
                                                   "likely: check arm length and tower radius")
    rim = _number(model, "DIAL.rim", 0)
    if _need(model, section, "DIAL.rim", "the dial radius", rim):
        lip = _number(model, "DIAL.rim", 1)
        _line(section, "dial radius", _fmt(rim, 1), "mm", ["DIAL.rim"], extra=f"rim {_fmt(lip, 1)} mm")
        covered = any(_polar(x, y, center)[0] > rim for x, y, _ in points)
        section.lines.append(f"floor past r {rim:.0f}: {'sampled' if covered else 'unknown'}")


# ---------------------------------------------------------------------------------
#                    4.6 Hand angle frame and steps per revolution
# ---------------------------------------------------------------------------------

GEAR_PAIR = r"([1-9]\d*)\s*:\s*([1-9]\d*)"
GEAR_TEXT = rf"(?:ratio\s*)?{GEAR_PAIR}(?:\s*(?:,|then|and|x|\*)?\s*(?:ratio\s*)?{GEAR_PAIR})*"
GEAR_PLAUSIBLE = (0.5, 2.0)                # steps/rev from the gears or the sweep, as a part of the steps/rev in use


def parseGearRatio(text: str | None) -> float | None:
    """an exact reduction from whole 'a:b' tooth pairs (driven:driver), or from a plain list of teeth (motor
    first), else None. The text holds only pairs, joined by ',', 'then', 'and', 'x' or '*', with an optional
    'ratio' before a pair. A decimal ratio such as 204.4:1 is a rounded datasheet value, not exact. A product
    under 1 is no reduction, so a time such as 10:30 is not a ratio"""
    if not isinstance(text, str):
        return None
    clean = text.strip().lower()
    ratio = None
    if re.fullmatch(GEAR_TEXT, clean):
        ratio = math.prod(int(driven) / int(driver) for driven, driver in re.findall(GEAR_PAIR, clean))
    elif re.fullmatch(r"[\d\s,]+", clean):
        teeth = [int(t) for t in re.findall(r"\d+", clean)]
        if len(teeth) >= 2 and len(teeth) % 2 == 0 and all(teeth):
            ratio = math.prod(teeth[i + 1] / teeth[i] for i in range(0, len(teeth), 2))
    return ratio if ratio is not None and ratio >= 1.0 else None


def _stepsInUse(model: Model, hand: str, result: dict | None = None) -> float:
    value = _float((result or {}).get("stepsPerRevolution"))
    if value:
        return value
    sessions = model.data.get("sessions") if isinstance(model.data.get("sessions"), list) else []
    for session in reversed(sessions):
        value = _float(((session.get("hands") or {}).get(hand) or {}).get("stepsPerRevolution")) \
            if isinstance(session, dict) else None
        if value:
            return value
    return float(DEFAULT_STEPS_PER_REVOLUTION[hand])


def _revolution(model: Model, hand: str) -> float:
    handModel = model.hands[hand]
    return handModel.stepsPerRevolution or handModel.stepsInUse or float(DEFAULT_STEPS_PER_REVOLUTION[hand])


def _edges(result: dict) -> list[tuple[float, float, str]]:
    edges = []
    for edge in result.get("edges") or []:
        if isinstance(edge, (list, tuple)) and len(edge) == 3 and edge[2] in ("on", "off"):
            before, after = _float(edge[0]), _float(edge[1])
            if before is not None and after is not None:
                edges.append((before, after, edge[2]))
    return edges


def _sweepFit(model: Model, section: Section, hand: str) -> None:
    itemId = f"HF.{HAND_PREFIX[hand]}Sweep"
    samples = _samples(model, itemId)
    result = _result(samples[-1] if samples else None)
    handModel = model.hands[hand]
    handModel.stepsInUse = _stepsInUse(model, hand, result)
    edges = _edges(result)
    if not _need(model, section, itemId, f"the {hand} steps/rev fit", edges or None):
        return
    for before, after, kind in edges:
        if abs(after - before) > 4:
            _warn(model, section, itemId, f"edge bracket {before:.0f} to {after:.0f} ({kind}) is wider than 4 steps")
    windows = []
    for i, (before, after, kind) in enumerate(edges):
        if kind != "on":
            continue
        following = next((e for e in edges[i + 1:] if e[2] == "off"), None)
        if following is not None:
            on, off = (before + after) / 2, (following[0] + following[1]) / 2
            windows.append(((on + off) / 2, off - on))
    if len(windows) < 4:
        _warn(model, section, itemId, f"only {len(windows)} switch windows, need 4 or more")
    if len(windows) < 2:
        return
    guess = handModel.stepsInUse
    turns = [round((center - windows[0][0]) / guess) for center, _ in windows]
    if turns != list(range(len(windows))):
        # the switch fires once a revolution, so each window must be one turn of the guess after the one before
        _warn(model, section, itemId, f"the switch windows are not one revolution apart with {guess:.0f} "
                                      f"steps/rev. The report does not use the sweep")
        return
    line = fitLine(turns, [center for center, _ in windows])
    if line is None:
        return
    widths = [width for _, width in windows]
    handModel.sweep = SweepFit(line.slope, line.slopeStdError, line.rms, statistics.fmean(widths), line.intercept,
                               len(windows))
    _line(section, f"{hand} steps/rev sweep fit", _fmt(line.slope, 2), "steps", [itemId], len(windows), line.rms,
          line.maxResidual, f"se {line.slopeStdError:.3f}, window {statistics.fmean(widths):.1f} steps")
    if max(widths) > 1.05 * min(widths):
        _warn(model, section, itemId, f"switch windows differ by more than 5 percent ({min(widths):.0f} to "
                                      f"{max(widths):.0f} steps)")


def _validSweep(model: Model, section: Section, hand: str, inUse: float) -> SweepFit | None:
    """the sweep fit when it may set the steps/rev, else None. A valid fit has its switch windows one revolution
    apart (_sweepFit keeps no fit otherwise), 4 or more windows, a finite value and standard error, and a value
    in GEAR_PLAUSIBLE of the steps/rev in use"""
    sweep = model.hands[hand].sweep
    if sweep is None or sweep.windows < 4:
        return None
    if not (math.isfinite(sweep.stepsPerRevolution) and math.isfinite(sweep.stdError)
            and GEAR_PLAUSIBLE[0] * inUse <= sweep.stepsPerRevolution <= GEAR_PLAUSIBLE[1] * inUse):
        _warn(model, section, f"HF.{HAND_PREFIX[hand]}Sweep", f"the sweep fit gives {sweep.stepsPerRevolution:.0f} "
              f"steps/rev, not plausible for the {hand} hand ({inUse:.0f} in use). The report does not use it")
        return None
    return sweep


def _stepsPerRevolution(model: Model, section: Section, hand: str) -> None:
    """a valid sweep fit sets the steps/rev. The gears only cross-check it, and stand in when no valid fit exists"""
    handModel = model.hands[hand]
    gearsId = f"KB.{HAND_PREFIX[hand]}Gears"
    inUse = handModel.stepsInUse or _stepsInUse(model, hand)
    ratio = parseGearRatio(_text(model, gearsId))
    gears = MOTOR_STEPS_PER_REVOLUTION * ratio if ratio is not None else None
    if gears is not None and not GEAR_PLAUSIBLE[0] * inUse <= gears <= GEAR_PLAUSIBLE[1] * inUse:
        _warn(model, section, gearsId, f"the gears give {gears:.0f} steps/rev, not plausible for the {hand} "
                                       f"hand ({inUse:.0f} in use). The report does not use them")
        gears = None
    sweep = _validSweep(model, section, hand, inUse)
    if sweep is not None:
        handModel.stepsPerRevolution, handModel.stepsSource = sweep.stepsPerRevolution, "sweep fit"
        if gears is not None and abs(sweep.stepsPerRevolution - gears) > 3 * sweep.stdError:
            _line(section, f"{hand} steps/rev from gears", _fmt(gears, 3), "steps", [gearsId], extra="a check only")
            _warn(model, section, gearsId, f"gears give {gears:.2f} steps/rev, the sweep fit "
                                           f"{sweep.stepsPerRevolution:.2f} (more than 3 standard errors). The "
                                           f"sweep fit is in use")
        elif gears is not None:
            _line(section, f"{hand} steps/rev from gears", _fmt(gears, 3), "steps", [gearsId],
                  extra="agrees with the sweep fit within 3 standard errors")
    elif gears is not None:
        handModel.stepsPerRevolution, handModel.stepsSource = gears, "gears"
        _line(section, f"{hand} steps/rev from gears", _fmt(gears, 3), "steps", [gearsId], extra="not measured")
        _warn(model, section, gearsId, f"no valid HF.{HAND_PREFIX[hand]}Sweep fit, so the report uses the gears. "
                                       f"This steps/rev is not measured")
    if handModel.stepsPerRevolution is None:
        return
    value = handModel.stepsPerRevolution
    error = (value - handModel.stepsInUse) / value * 86400
    _line(section, f"{hand} time error with {handModel.stepsInUse:.0f} steps/rev", _fmt(error, 2), "s/day",
          extra=f"value from {handModel.stepsSource}")
    if sweep is not None and handModel.stepsSource == "sweep fit":
        errorPerDay = sweep.stdError / value * 86400
        _line(section, f"{hand} steps/rev standard error", _fmt(errorPerDay, 3), "s/day")
        if errorPerDay > 1.0:
            _warn(model, section, f"HF.{HAND_PREFIX[hand]}Sweep", "steps/rev cannot be resolved to 1 s/day")
    if abs(error) > 1.0:
        _warn(model, section, f"HF.{HAND_PREFIX[hand]}Sweep", f"the {hand} hand drifts {error:.1f} s/day with "
                                                              f"{handModel.stepsInUse:.0f} steps/rev in use")


def _steps(sample: dict | None, hand: str) -> float | None:
    if not sample:
        return None
    if sample.get("hand") == hand and _float(sample.get("steps")) is not None:
        return _float(sample.get("steps"))
    hands = sample.get("hands") if isinstance(sample.get("hands"), dict) else {}
    return _float((hands.get(hand) or {}).get("steps"))


def _twelve(model: Model, section: Section, hand: str) -> None:
    itemId = f"HF.{HAND_PREFIX[hand]}Twelve"
    samples = _samples(model, itemId)
    forward, backward = _steps(_byIndex(samples, 0), hand), _steps(_byIndex(samples, 1), hand)
    found = [s for s in (forward, backward) if s is not None]
    if not _need(model, section, itemId, f"the {hand} twelve o'clock steps", found):
        return
    rev = _revolution(model, hand)
    handModel = model.hands[hand]
    handModel.twelveSteps = statistics.fmean(found) % rev
    _line(section, f"{hand} twelveSteps", _fmt(handModel.twelveSteps, 1), "steps", [itemId], len(found))
    if forward is not None and backward is not None:
        handModel.backlashSteps = abs(forward - backward)
        degrees = handModel.backlashSteps * 360 / rev
        _line(section, f"{hand} backlash", f"{handModel.backlashSteps:.0f} steps, {degrees:.3f}", "deg", [itemId])
        if degrees > 0.5:
            _warn(model, section, itemId, f"backlash {degrees:.2f} deg is more than 0.5 deg")


def clockDegrees(model: Model, hand: str, steps: float) -> float | None:
    """clock degrees of a hand from its steps (section 0.6), or None before the twelve item"""
    handModel = model.hands.get(hand)
    if handModel is None or handModel.twelveSteps is None:
        return None
    rev = _revolution(model, hand)
    return 360.0 * ((steps - handModel.twelveSteps) % rev) / rev


def _angleFrame(model: Model, section: Section, hand: str) -> None:
    itemId = f"HR.{HAND_PREFIX[hand]}Tip"
    handModel = model.hands[hand]
    if model.axis is None or handModel.twelveSteps is None:
        return
    pairs = []
    for sample in _samples(model, itemId):
        arm, steps = _arm(sample), _steps(sample, hand)
        if arm is not None and steps is not None:
            pairs.append((_polar(arm[0], arm[1], model.axis)[1], clockDegrees(model, hand, steps)))
    if len(pairs) < 3:
        _missing(model, section, itemId, f"the {hand} angle frame (phi0)")
        return
    best = None
    for sign in (-1, 1):
        phi0 = _circularMean([phi - sign * clock for phi, clock in pairs])
        residuals = [abs(_wrap180(phi - sign * clock - phi0)) for phi, clock in pairs]
        if best is None or _rms(residuals) < best[2]:
            best = (sign, phi0, _rms(residuals), max(residuals))
    handModel.sign, handModel.phi0, rms, handModel.frameResidualMax = best
    _line(section, f"{hand} robot angle of 12 o'clock (phi0)", _fmt(handModel.phi0, 3), "deg", [itemId],
          len(pairs), rms, handModel.frameResidualMax, f"s {handModel.sign:+d}")
    if handModel.frameResidualMax > 0.5:
        _warn(model, section, itemId, f"angle frame residual max {handModel.frameResidualMax:.2f} deg is over 0.5")
    if handModel.sign > 0:
        _warn(model, section, itemId, "s is +1: the hand turns counterclockwise in robot angles, expected -1")


def _knock(model: Model, section: Section) -> None:
    results = [_result(s) for s in _samples(model, "KNOCK.lostSteps")]
    lost = [v for v in (_float(r.get("lostSteps")) for r in results) if v is not None]
    jitter = model.hands["minute"].sweep.jitter if model.hands["minute"].sweep else 0.0
    limit = 2 * max(jitter, 1.0)
    previous = 0.0
    for k, value in enumerate(lost):
        step = value - previous
        previous = value
        _line(section, f"KNOCK.lostSteps knock {k + 1}", f"{step:.0f}", "steps", ["KNOCK.lostSteps"],
              extra=f"cumulative {value:.0f}")
        if abs(step) > limit:
            _warn(model, section, "KNOCK.lostSteps", f"knock {k + 1} lost {step:.0f} steps: the minute hand skips "
                                                     "when it hits a tower")
    check = _steps((_samples(model, "KNOCK.minCheck") or [None])[-1], "minute")
    forward = _steps(_byIndex(_samples(model, "HF.minTwelve"), 0), "minute")
    if check is not None and forward is not None:
        rev = _revolution(model, "minute")
        difference = _wrap180(360.0 * ((check - forward) % rev) / rev)
        _line(section, "KNOCK.minCheck vs HF.minTwelve", _fmt(difference, 3), "deg", ["KNOCK.minCheck"])
        if abs(difference) > 0.2:
            _warn(model, section, "KNOCK.minCheck", f"{difference:.2f} deg off twelve: the minute hand slips on "
                                                    "its shaft")


def _handHome(model: Model, section: Section, hand: str) -> None:
    itemId = f"HF.{HAND_PREFIX[hand]}Home"
    samples = _samples(model, itemId)
    if not _need(model, section, itemId, f"the {hand} home check", samples):
        return
    result = _result(samples[-1])
    _line(section, f"{hand} home", f"ok {result.get('ok')} {result.get('homingState')} in "
                                   f"{_fmt(_float(result.get('seconds')), 1)} s", sources=[itemId])
    if result.get("ok") is not True:
        _warn(model, section, itemId, f"the {hand} hand did not home: "
                                      f"{result.get('error') or result.get('homingState')}")


def _handFrame(model: Model) -> None:
    section = _section(model, "4.6", "Hand angle frame and steps per revolution")
    for hand in HAND_NAMES:
        _handHome(model, section, hand)
        _sweepFit(model, section, hand)
        _stepsPerRevolution(model, section, hand)
        _twelve(model, section, hand)
        _angleFrame(model, section, hand)
    minute, hour = model.hands["minute"], model.hands["hour"]
    if minute.phi0 is not None and hour.phi0 is not None and abs(_wrap180(minute.phi0 - hour.phi0)) > 1.0:
        _warn(model, section, "HF.hrTwelve", f"minute phi0 {minute.phi0:.2f} and hour phi0 {hour.phi0:.2f} differ "
                                             "by more than 1 deg: the twelve marks disagree")
    _knock(model, section)
    _texts(model, section, ["KNOCK.tower"])


# ---------------------------------------------------------------------------------
#                               4.7 Hand heights
# ---------------------------------------------------------------------------------

def _handHeights(model: Model) -> None:
    section = _section(model, "4.7", "Hand heights")
    for hand in HAND_NAMES:
        _handHeight(model, section, hand)
    _stack(model, section)
    _capTop(model, section)
    center = model.axis or (0.0, 0.0)
    dial = dialZ(model, *center)
    if dial is not None:
        heights = {f"{h} top": model.hands[h].top for h in HAND_NAMES}
        heights |= {f"{h} tail top": model.hands[h].tailTop for h in HAND_NAMES}
        heights["cap top"] = model.capTop
        for name, value in heights.items():
            if value is not None:
                _line(section, f"{name} above the dial", _fmt(value - dial, 2), "mm")


def _handHeight(model: Model, section: Section, hand: str) -> None:
    prefix = HAND_PREFIX[hand]
    handModel = model.hands[hand]
    tipId, profileId, tailId = f"HR.{prefix}Tip", f"HR.{prefix}Profile", f"HR.{prefix}Tail"
    tips, profile = _surfacePoints(model, tipId), _surfacePoints(model, profileId)
    handModel.length = _number(model, f"KB.{prefix}Length")
    handModel.widths = tuple(_numbers(model, f"KB.{prefix}Width"))
    handModel.tailLength = _number(model, f"KB.{prefix}Tail")
    handModel.tailWidth = _number(model, f"KB.{prefix}TailWidth")
    for itemId, value, name in ((f"KB.{prefix}Length", handModel.length, "the hand outline"),
                                (f"KB.{prefix}Width", handModel.widths, "the hand outline"),
                                (f"KB.{prefix}Tail", handModel.tailLength, "the hand outline"),
                                (f"KB.{prefix}TailWidth", handModel.tailWidth, "the hand outline")):
        _need(model, section, itemId, name, value)
    if not _need(model, section, tipId, f"the {hand} top", tips):
        return
    handModel.top = max(z for _, _, z in tips + profile)
    tipSpread = max(z for _, _, z in tips) - min(z for _, _, z in tips)
    _line(section, f"{hand} top", _fmt(handModel.top, 2), "mm", [tipId, profileId], len(tips) + len(profile),
          extra=_probeNote(model, section, [tipId, profileId], xy=False))
    if len(tips) >= 3 and tipSpread > 1.0:
        _warn(model, section, tipId, f"the tip samples spread {tipSpread:.2f} mm in Z: axis tilt or bent hand")
    if model.axis is not None and len(tips) + len(profile) >= 2:
        points = tips + profile
        handModel.droop = fitLine([_polar(x, y, model.axis)[0] for x, y, _ in points], [z for _, _, z in points])
        if handModel.droop is not None:
            _line(section, f"{hand} droop", _fmt(handModel.droop.slope * 1000, 3), "mm per m", [tipId, profileId],
                  handModel.droop.count, handModel.droop.rms, handModel.droop.maxResidual)
    thick = _numbers(model, f"KB.{prefix}Thick")
    if _need(model, section, f"KB.{prefix}Thick", f"the {hand} underside", thick):
        handModel.underside = handModel.top - max(thick)
        _line(section, f"{hand} underside", _fmt(handModel.underside, 2), "mm", [tipId, f"KB.{prefix}Thick"])
    _tail(model, section, hand)


def _tail(model: Model, section: Section, hand: str) -> None:
    prefix = HAND_PREFIX[hand]
    handModel = model.hands[hand]
    tailId = f"HR.{prefix}Tail"
    tailThick = _number(model, f"KB.{prefix}TailThick")
    if handModel.tailLength == 0:
        section.lines.append(f"{hand} tail: none (KB.{prefix}Tail is 0)")
        return
    points = _surfacePoints(model, tailId)
    if points:
        handModel.tailTop = max(z for _, _, z in points)
        _line(section, f"{hand} tail top", _fmt(handModel.tailTop, 2), "mm", [tailId], len(points))
    elif _skipped(model, tailId) and handModel.top is not None and tailThick is not None:
        handModel.tailTop = handModel.top + tailThick
        _line(section, f"{hand} tail top", _fmt(handModel.tailTop, 2), "mm", [f"KB.{prefix}TailThick"],
              extra="estimated")
        _warn(model, section, tailId, "tail height estimated from the hand top and the tail thickness")
    else:
        _missing(model, section, tailId, f"the {hand} tail top")
    if handModel.tailTop is not None and _need(model, section, f"KB.{prefix}TailThick", f"the {hand} tail underside",
                                               tailThick):
        handModel.tailUnderside = handModel.tailTop - tailThick
        _line(section, f"{hand} tail underside", _fmt(handModel.tailUnderside, 2), "mm")


def _stack(model: Model, section: Section) -> None:
    minute, hour = model.hands["minute"], model.hands["hour"]
    minuteUnder = _answer(model, "KB.stack")
    if not _need(model, section, "KB.stack", "the stack check", minuteUnder):
        return
    lower, upper = (minute, hour) if minuteUnder else (hour, minute)
    if lower.top is None or upper.underside is None:
        return
    gap = upper.underside - lower.top
    hubGap = _number(model, "HF.gap", 0)
    _line(section, "computed gap between the hands", _fmt(gap, 2), "mm", ["HR.minTip", "HR.hrTip", "KB.stack"],
          extra=f"HF.gap {_fmt(hubGap)}")
    if gap < 0:
        _warn(model, section, "KB.stack", f"the {lower.name} top is above the {upper.name} underside by "
                                          f"{-gap:.2f} mm: the taught heights contradict KB.stack")
    if hubGap is not None and abs(gap - hubGap) > 1.0:
        _warn(model, section, "HF.gap", f"computed gap {gap:.2f} mm, feeler gauge {hubGap:.2f} mm")


def _capTop(model: Model, section: Section) -> None:
    taught = _surfacePoints(model, "HR.cap")
    capHeight = _number(model, "KB.capHeight")
    hourTop = model.hands["hour"].top
    estimate = None if hourTop is None or capHeight is None else hourTop + capHeight
    if taught:
        model.capTop = taught[-1][2]
        _line(section, "cap top", _fmt(model.capTop, 2), "mm", ["HR.cap"], 1, extra=f"KB.capHeight {_fmt(estimate)}")
        if estimate is not None and abs(estimate - model.capTop) > 1.0:
            _warn(model, section, "HR.cap", f"cap top {model.capTop:.2f} differs from hour top + KB.capHeight "
                                            f"{estimate:.2f} by more than 1 mm")
    elif estimate is not None:
        model.capTop = estimate
        _line(section, "cap top", _fmt(estimate, 2), "mm", ["KB.capHeight"], extra="estimated")
    else:
        _missing(model, section, "HR.cap", "the cap top")


def _handSegments(handModel: HandModel, unknownTail: bool = False) -> list[tuple[float, float, float]] | None:
    """(angle offset, length, half width) of the hand band and of the tail

    With unknownTail, a missing tail length gives a tail as long and as wide as the band. G14 uses this outline,
    so a missing KB tail never drops the band check. The G5 sweep keeps None and asks instead.
    """
    if handModel.length is None or not handModel.widths:
        return None
    bandHalf = max(handModel.widths) / 2
    segments = [(0.0, handModel.length, bandHalf)]
    if handModel.tailLength is None:
        if not unknownTail:
            return None
        segments.append((180.0, handModel.length, max(bandHalf, (handModel.tailWidth or 0.0) / 2)))
    elif handModel.tailLength:
        segments.append((180.0, handModel.tailLength, (handModel.tailWidth or max(handModel.widths)) / 2))
    return segments


def handRobotAngle(model: Model, hand: str, steps: float) -> float | None:
    """robot angle about the axis that the hand points to, or None before the HR fit"""
    handModel = model.hands.get(hand)
    clock = clockDegrees(model, hand, steps)
    if handModel is None or clock is None or handModel.phi0 is None or handModel.sign is None:
        return None
    return (handModel.phi0 + handModel.sign * clock) % 360.0


def clockDegreesAt(model: Model, hand: str, robotAngle: float) -> float | None:
    """clock degrees that point the hand at this robot angle about the axis, or None before the HR fit"""
    handModel = model.hands.get(hand)
    if handModel is None or handModel.phi0 is None or handModel.sign is None:
        return None
    return (handModel.sign * (robotAngle - handModel.phi0)) % 360.0


def handOutline(model: Model, hand: str, steps: float) -> tuple[tuple[tuple[float, float], ...], ...] | None:
    """plan polygons of the hand band and its tail in robot XY, or None if the data does not give them"""
    angle = handRobotAngle(model, hand, steps)
    segments = _handSegments(model.hands[hand]) if hand in model.hands else None
    if angle is None or segments is None or model.axis is None:
        return None
    polygons = []
    for offset, length, halfWidth in segments:
        direction = math.radians(angle + offset)
        ux, uy = math.cos(direction), math.sin(direction)
        nx, ny = -uy * halfWidth, ux * halfWidth
        ax, ay = model.axis
        tipX, tipY = ax + ux * length, ay + uy * length
        polygons.append(((ax + nx, ay + ny), (tipX + nx, tipY + ny), (tipX - nx, tipY - ny), (ax - nx, ay - ny)))
    return tuple(polygons)


def _handHitsAt(model: Model, segments, angle: float, x: float, y: float, radius: float) -> bool:
    for offset, length, halfWidth in segments:
        tip = _fromPolar(length, angle + offset, model.axis)
        if _segmentDistance((x, y), model.axis, tip) < radius + halfWidth:
            return True
    return False


def handOverlapsCircle(model: Model, hand: str, steps: float, x: float, y: float, radius: float) -> bool | None:
    """True if the plan outline of the stopped hand overlaps the circle, None if the data does not tell

    An unknown tail counts as long as the band, so the G14 check of the band still runs.
    """
    angle = handRobotAngle(model, hand, steps)
    segments = _handSegments(model.hands[hand], unknownTail=True) if hand in model.hands else None
    if angle is None or segments is None or model.axis is None:
        return None
    return _handHitsAt(model, segments, angle, x, y, radius)


def handSweepOverlapsCircle(model: Model, hand: str, fromSteps: float, toSteps: float,
                            x: float, y: float, radius: float) -> bool | None:
    """True if the hand outline overlaps the circle anywhere on the move, None if the data does not tell"""
    start = handRobotAngle(model, hand, fromSteps)
    handModel = model.hands.get(hand)
    segments = _handSegments(handModel) if handModel else None
    if start is None or segments is None or model.axis is None:
        return None
    turn = handModel.sign * (toSteps - fromSteps) * 360.0 / _revolution(model, hand)
    if abs(turn) >= 360.0:
        turn = 360.0
    stepDegrees = 0.5
    count = max(1, math.ceil(abs(turn) / stepDegrees))
    # The samples lie stepDegrees apart, so grow the circle by the chord the tip moves in half a step
    grown = radius + max(length for _, length, _ in segments) * math.sin(math.radians(stepDegrees / 2))
    return any(_handHitsAt(model, segments, start + turn * k / count, x, y, grown) for k in range(count + 1))


# ---------------------------------------------------------------------------------
#                                 4.10 Feeders
# ---------------------------------------------------------------------------------

def _feeders(model: Model) -> None:
    section = _section(model, "4.10", "Feeders")
    for n in range(4):
        _feeder(model, section, n)
    _texts(model, section, [f"F{n}.reach" for n in range(4)])
    picks = {n: model.feeders[n].pick for n in range(4) if model.feeders[n].pick is not None}
    if model.axis is not None and len(picks) == 4:
        for n in range(4):
            here = _polar(picks[n][0], picks[n][1], model.axis)[1]
            there = _polar(picks[(n + 1) % 4][0], picks[(n + 1) % 4][1], model.axis)[1]
            angle = (here - there) % 360.0
            _line(section, f"angle F{n} to F{(n + 1) % 4}", _fmt(angle, 2), "deg", extra="about the axis")
            if not 85.0 <= angle <= 95.0:
                _warn(model, section, f"F{n}.pick", f"F{n} to F{(n + 1) % 4} is {angle:.1f} deg about the axis, "
                                                    "outside 85 to 95")


def _feeder(model: Model, section: Section, n: int) -> None:
    feeder = model.feeders[n]
    pickId = f"F{n}.pick"
    samples = _samples(model, pickId)
    cycles = [a for a in (_arm(s) for s in samples if s.get("index") != 3 and s.get("label") != "pick test")
              if a is not None]
    if _need(model, section, pickId, f"the F{n} pick", cycles):
        feeder.pick = tuple(statistics.fmean(axis) for axis in zip(*cycles))
        feeder.spreadXY = spread([(x, y) for x, y, _ in cycles])
        feeder.spreadZ = max(abs(z - feeder.pick[2]) for _, _, z in cycles)
        old = _oldToRobot(model, *OLD_FEEDER_PICKS[n])
        polar = f", r {_polar(*feeder.pick[:2], model.axis)[0]:.1f} th {_polar(*feeder.pick[:2], model.axis)[1]:.2f}" \
                f" about the axis" if model.axis else ""
        _line(section, f"F{n} pick", _xyzText(feeder.pick) + (f" (old z {old[2]:.1f})" if old else ""), "mm",
              [pickId], len(cycles), extra=f"spread xy {feeder.spreadXY:.2f} z {feeder.spreadZ:.2f}{polar}")
        if feeder.spreadZ > 0.5 or feeder.spreadXY > 1.5:
            _warn(model, section, pickId, f"pick spread xy {feeder.spreadXY:.2f} mm, z {feeder.spreadZ:.2f} mm")
    test = _byIndex(samples, 3)
    if test is not None and isinstance(test.get("liftOk"), bool):
        feeder.liftOk = test["liftOk"]
        _line(section, f"F{n} pick test", "lifted" if feeder.liftOk else "FAILED", sources=[pickId])
        if not feeder.liftOk:
            _warn(model, section, pickId, "the pick test failed: the magnet did not lift the block at the taught Z")
    else:
        _missing(model, section, pickId, f"the F{n} pick test")
    _feederShape(model, section, n)
    load = _samples(model, f"F{n}.load")
    if _need(model, section, f"F{n}.load", f"the F{n} cycle time", load):
        result = _result(load[-1])
        steps = [_float(step[1]) for step in result.get("steps") or [] if isinstance(step, (list, tuple))
                 and len(step) == 2]
        feeder.cycleSeconds = sum(s for s in steps if s is not None) if steps else None
        _line(section, f"F{n} cycle", _fmt(feeder.cycleSeconds), "s", [f"F{n}.load"],
              extra="ok" if result.get("ok") else f"failed at {result.get('failedAt')}")
        if not result.get("ok"):
            _warn(model, section, f"F{n}.load", f"the feeder cycle failed at {result.get('failedAt')}")


def _feederShape(model: Model, section: Section, n: int) -> None:
    feeder = model.feeders[n]
    yawSamples = _samples(model, f"F{n}.yaw")
    left, right = _arm(_byIndex(yawSamples, 0)), _arm(_byIndex(yawSamples, 1))
    if _need(model, section, f"F{n}.yaw", f"the F{n} pocket yaw", left and right):
        feeder.pocketYaw = math.degrees(math.atan2(right[1] - left[1], right[0] - left[0])) % 360.0
        _line(section, f"F{n} pocket yaw", _fmt(feeder.pocketYaw, 2), "deg", [f"F{n}.yaw"], 2,
              extra=_probeNote(model, section, [f"F{n}.yaw"], xy=True))
    surface = _surfacePoints(model, f"F{n}.surface")
    if _need(model, section, f"F{n}.surface", f"the F{n} surface", surface):
        feeder.surfaceZ = statistics.fmean(z for _, _, z in surface)
        _line(section, f"F{n} surface", _fmt(feeder.surfaceZ), "mm", [f"F{n}.surface"], len(surface))
        if feeder.pick is not None:
            feeder.raised = feeder.pick[2] - feeder.surfaceZ
            _line(section, f"F{n} raised block height", _fmt(feeder.raised), "mm")
            if not 0.0 <= feeder.raised <= 40.0:
                _warn(model, section, f"F{n}.surface", f"raised height {feeder.raised:.1f} mm is outside 0 to 40")
    tallest = _surfacePoints(model, f"F{n}.tallest")
    if tallest:
        feeder.tallestZ = max(z for _, _, z in tallest)
        if feeder.pick is not None:
            above = feeder.tallestZ - feeder.pick[2]
            _line(section, f"F{n} tallest above pick", _fmt(above), "mm", [f"F{n}.tallest"])
            if above > 0:
                _warn(model, section, f"F{n}.tallest", f"a part sticks up above the raised block: the side slide "
                                                       f"must clear {above:.1f} mm")
    elif not _skipped(model, f"F{n}.tallest"):
        _missing(model, section, f"F{n}.tallest", f"the F{n} obstacle height")
    outline = _surfacePoints(model, f"F{n}.outline")
    if _need(model, section, f"F{n}.outline", f"the F{n} obstacle outline", outline):
        feeder.hull = _convexHull([(x, y) for x, y, _ in outline])
        feeder.hullTopZ = max([z for _, _, z in outline] + ([feeder.tallestZ] if feeder.tallestZ is not None else []))
        corners = " ".join(f"({x:.0f}, {y:.0f})" for x, y in feeder.hull)
        _line(section, f"F{n} obstacle", f"hull {corners} top {feeder.hullTopZ:.1f}", "mm", [f"F{n}.outline"],
              len(outline), extra=_probeNote(model, section, [f"F{n}.outline"], xy=True))
    model.feederHulls[n] = feeder.hull
    model.feederHullTopZ[n] = feeder.hullTopZ


# ---------------------------------------------------------------------------------
#                          4.8 Clearance above the hands
# ---------------------------------------------------------------------------------

def _ringCeiling(model: Model, radius: float) -> float | None:
    center = model.axis or (0.0, 0.0)
    ceilings = [deltaSetup.ceilingZ(*_fromPolar(radius, angle, center)) for angle in range(360)]
    found = [c for c in ceilings if c is not None]
    return min(found) if len(found) == len(ceilings) else None


def _clearance(model: Model) -> None:
    section = _section(model, "4.8", "Clearance above the hands")
    minute, hour = model.hands["minute"], model.hands["hour"]
    tops = {"minute top": minute.top, "hour top": hour.top, "cap top": model.capTop}
    for hand in (minute, hour):
        if hand.tailLength != 0:
            tops[f"{hand.name} tail top"] = hand.tailTop
    drop = _number(model, "EST.drop")
    if _word(model, "EST.drop") == "pad":
        _warn(model, section, "EST.drop", "the head falls freely on E-Stop: no hover margin is safe over the hands")
    elif drop is None:
        _missing(model, section, "EST.drop", "the hover margin (10 mm without it)")
    model.margin = 10.0 + (drop or 0.0)
    _line(section, "margin", _fmt(model.margin, 1), "mm", ["EST.drop"])
    unknown = [name for name, value in tops.items() if value is None]
    if unknown:
        _missing(model, section, "HR.minTip", "handsTop (unknown: " + ", ".join(unknown) + ")")
    else:
        model.handsTop = max(tops.values())
        _line(section, "handsTop", _fmt(model.handsTop), "mm", extra=f"{max(tops, key=lambda k: tops[k])} wins")
    if model.handsTop is not None and model.lowestBare is not None:
        model.zClearBare = model.handsTop - model.lowestBare + model.margin
        _line(section, "zClearBare", _fmt(model.zClearBare), "mm", extra="the bare head passes over the hands")
    if model.handsTop is not None and model.lowestHeld is not None:
        model.zClearHeld = model.handsTop - model.lowestHeld + model.margin
        _line(section, "zClearHeld", _fmt(model.zClearHeld), "mm", extra="a held block passes over the hands")
    _feederGaps(model, section)


def _clearanceRoom(model: Model) -> None:
    # Runs after the sites, so it knows their radii. Its lines go to section 4.8
    section = model.sections.get("4.8") or _section(model, "4.8", "Clearance above the hands")
    _ceilingRoom(model, section)


def _ceilingRoom(model: Model, section: Section) -> None:
    if model.zClearHeld is None or model.axis is None:
        return
    places = []
    for n, site in model.sites.items():
        for name, point in (("inner", site.inner), ("outer", site.outer)):
            if point is not None:
                places.append((f"B{n} {name}", _polar(point[0], point[1], model.axis)[0]))
    for n, feeder in model.feeders.items():
        if feeder.pick is not None:
            places.append((f"F{n}", _polar(feeder.pick[0], feeder.pick[1], model.axis)[0]))
    for place, radius in places:
        ceiling = _ringCeiling(model, radius)
        room = None if ceiling is None else ceiling - model.zClearHeld
        _line(section, f"room over the hands at {place} (r {radius:.0f})", _fmt(room), "mm",
              extra=f"ring ceiling {_fmt(ceiling)}")
        if room is None or room < 0:
            _warn(model, section, "HR.minTip", f"a held block cannot pass over the hands at {place}")


def _feederGaps(model: Model, section: Section) -> None:
    underside = model.hands["minute"].underside
    for n, feeder in model.feeders.items():
        feeder.gap = None if underside is None or feeder.pick is None else underside - feeder.pick[2]
        model.feederGaps[n] = feeder.gap
        if feeder.gap is None:
            continue
        measured = _number(model, "KNOCK.feederPass", n)
        _line(section, f"gap_{n} minute underside over the raised F{n} block", _fmt(feeder.gap), "mm",
              ["KB.minThick", f"F{n}.pick"], extra=f"KNOCK.feederPass {_fmt(measured)}")
        if feeder.gap < 5.0:
            _warn(model, section, f"F{n}.pick", f"gap_{n} is {feeder.gap:.1f} mm: the minute hand can hit a raised "
                                                "block")
        if measured is not None and abs(measured - feeder.gap) > 1.0:
            _warn(model, section, "KNOCK.feederPass", f"F{n} gap measured {measured:.1f} mm, computed "
                                                      f"{feeder.gap:.1f} mm")


# ---------------------------------------------------------------------------------
#                                 4.9 Build sites
# ---------------------------------------------------------------------------------

def _siteUV(site: SiteModel, x: float, y: float) -> tuple[float, float]:
    ux, uy = math.cos(math.radians(site.lineAngle)), math.sin(math.radians(site.lineAngle))
    dx, dy = x - site.inner[0], y - site.inner[1]
    return dx * ux + dy * uy, -dx * uy + dy * ux


def siteSurfaceZ(model: Model, n: int, x: float, y: float) -> float | None:
    """the site plane height at this XY, or None before S{n}.ends and S{n}.grid"""
    return model.sites[n].surfaceZ(x, y) if n in model.sites else None


def _sites(model: Model) -> None:
    section = _section(model, "4.9", "Build sites")
    _texts(model, section, [f"S{n}.{name}" for n in range(4) for name in ("size", "beside")])
    for n in range(4):
        _siteLine(model, section, n)
        _sitePlane(model, section, n)
        _siteRows(model, section, n)
        _siteYaw(model, section, n)
        _siteSlide(model, section, n)
    slopes = [model.sites[n].radialSlope for n in range(4)]
    if all(s is not None for s in slopes) and (all(s > 0 for s in slopes) or all(s < 0 for s in slopes)) \
            and model.bowl is not None and abs(model.bowl) > 0.5:
        _warn(model, section, "S0.grid", "every site slopes the same way and the dial has a bowl: site slant may "
                                         "be the calibration error")


def _siteLine(model: Model, section: Section, n: int) -> None:
    site = model.sites[n]
    endsId = f"S{n}.ends"
    samples = _samples(model, endsId)
    inner = _surfacePoints(model, endsId, [s for s in [_byIndex(samples, 0)] if s])
    outer = _surfacePoints(model, endsId, [s for s in [_byIndex(samples, 1)] if s])
    if not _need(model, section, endsId, f"the B{n} site line", inner and outer):
        return
    site.inner, site.outer = inner[0], outer[0]
    site.length = math.hypot(site.outer[0] - site.inner[0], site.outer[1] - site.inner[1])
    site.lineAngle = math.degrees(math.atan2(site.outer[1] - site.inner[1], site.outer[0] - site.inner[0])) % 360
    old = [_oldToRobot(model, *point) for point in OLD_SITE_LINES[n]]
    for name, point, oldPoint in (("inner", site.inner, old[0]), ("outer", site.outer, old[1])):
        polar = _polar(point[0], point[1])
        axisPolar = f", r {_polar(point[0], point[1], model.axis)[0]:.1f} th " \
                    f"{_polar(point[0], point[1], model.axis)[1]:.2f} about the axis" if model.axis else ""
        oldText = f" (old x {oldPoint[0]:.1f} y {oldPoint[1]:.1f})" if oldPoint else ""
        _line(section, f"B{n} {name} end", _xyzText(point) + oldText, "mm", [endsId],
              extra=f"r {polar[0]:.1f} th {polar[1]:.2f} about the origin{axisPolar}")
    _line(section, f"B{n} line", f"length {site.length:.1f} angle {site.lineAngle:.2f}", "mm, deg", [endsId],
          extra=_probeNote(model, section, [endsId], xy=True))


def _sitePlane(model: Model, section: Section, n: int) -> None:
    site = model.sites[n]
    gridId = f"S{n}.grid"
    points = _surfacePoints(model, gridId)
    if not _need(model, section, gridId, f"the B{n} site plane", points) or site.inner is None:
        return
    plane = fitPlane([(*_siteUV(site, x, y), z) for x, y, z in points])
    if plane is None:
        _missing(model, section, gridId, f"the B{n} site plane (the grid samples lie on one line, save samples at "
                                         "2 along positions)")
        return
    site.plane, site.z0, site.radialSlope, site.crossSlope = plane, plane.a, plane.b, plane.c
    radial, cross = math.degrees(math.atan(plane.b)), math.degrees(math.atan(plane.c))
    _line(section, f"B{n} plane", f"z0 {plane.a:.2f} radial {radial:.3f} deg cross {cross:.3f} deg", "", [gridId],
          plane.count, plane.rms, plane.maxResidual, f"radial {plane.b:.5f} cross {plane.c:.5f} mm/mm")
    if abs(radial) > 1.0 or abs(cross) > 1.0:
        _warn(model, section, gridId, f"site slope radial {radial:.2f} deg, cross {cross:.2f} deg, more than 1 deg")
    if plane.maxResidual > 0.3:
        _warn(model, section, gridId, f"site plane residual max {plane.maxResidual:.2f} mm is more than 0.3 mm")
    middle = site.cell(0.5)
    dial = dialZ(model, *middle)
    if dial is not None:
        _line(section, f"B{n} height above the dial at the middle", _fmt(site.surfaceZ(*middle) - dial), "mm")
    placeSamples = _samples(model, f"S{n}.place")
    for sample in placeSamples:
        arm, surface = _arm(sample), _surfaceZ(model, f"S{n}.place", sample)
        if arm is None or surface is None:
            continue
        error = surface - site.surfaceZ(arm[0], arm[1])
        _line(section, f"B{n} seat error {sample.get('label', '')}", _fmt(error), "mm", [f"S{n}.place"])
        if abs(error) > 1.0:
            _warn(model, section, f"S{n}.place", f"seat error {error:.2f} mm is more than 1 mm")
    if not placeSamples:
        _missing(model, section, f"S{n}.place", f"the B{n} seat error")


def _siteRows(model: Model, section: Section, n: int) -> None:
    site = model.sites[n]
    if site.plane is None or model.placePitch is None:
        return
    rows = OLD_SITE_ROWS[n]
    pitch = model.placePitch
    inner = [site.z0 + k * pitch for k in range(1, rows + 1)]
    outer = [site.z0 + site.radialSlope * site.length + k * pitch for k in range(1, rows + 1)]
    section.lines.append(f"B{n} place Z inner: " + " ".join(f"{z:.1f}" for z in inner))
    section.lines.append(f"B{n} place Z outer: " + " ".join(f"{z:.1f}" for z in outer))
    refusal = deltaSetup.reachRefusal(site.outer[0], site.outer[1], outer[0])
    ceilings = [deltaSetup.ceilingZ(site.inner[0], site.inner[1]), deltaSetup.ceilingZ(site.outer[0], site.outer[1])]
    _line(section, f"B{n} ceiling", f"inner {_fmt(ceilings[0], 1)} outer {_fmt(ceilings[1], 1)}", "mm")
    if refusal is not None:
        _warn(model, section, f"S{n}.ends", f"the outer end with a row 1 block is not reachable: {refusal}")
    if ceilings[0] is not None and model.clearPitch is not None:
        maxRows = math.floor((ceilings[0] - inner[0] - model.margin) / model.clearPitch)
        _line(section, f"B{n} rows that a carried block can still pass over", str(maxRows), "",
              extra=f"old app built {rows}")
        if maxRows < rows:
            _warn(model, section, f"S{n}.grid", f"a carried block passes over {maxRows} rows, the old app "
                                                f"built {rows}")


def _siteYaw(model: Model, section: Section, n: int) -> None:
    site = model.sites[n]
    if site.lineAngle is None or model.rotAngle is None:
        return
    for m, feeder in model.feeders.items():
        if feeder.pocketYaw is None:
            continue
        misalign = ((feeder.pocketYaw + model.rotAngle - site.lineAngle) + 45.0) % 90.0 - 45.0
        _line(section, f"F{m} block on B{n} turned", _fmt(misalign), "deg", [f"F{m}.yaw", "HEAD.rotAngle"])
        if abs(misalign) > 1.5:
            _warn(model, section, f"F{m}.yaw", f"a block from F{m} lands turned {misalign:.1f} deg on B{n}")
    yawSamples = _samples(model, f"S{n}.yaw")
    if yawSamples and _float(yawSamples[-1].get("value")) is not None:
        note = str(yawSamples[-1].get("note") or "")
        found = re.search(r"F([0-3])", note, re.IGNORECASE)
        section.lines.append(f"B{n} measured yaw {yawSamples[-1]['value']:.2f} deg (note: {note or 'none'})")
        if found and model.feeders[int(found.group(1))].pocketYaw is not None:
            m = int(found.group(1))
            predicted = ((model.feeders[m].pocketYaw + model.rotAngle - site.lineAngle) + 45.0) % 90.0 - 45.0
            section.lines.append(f"B{n} predicted yaw for F{m}: {predicted:.2f} deg")


def _siteSlide(model: Model, section: Section, n: int) -> None:
    site = model.sites[n]
    slideId = f"S{n}.slide"
    samples = _allSamples(model, slideId)
    center = model.axis or (0.0, 0.0)
    if not _need(model, section, slideId, f"the B{n} side slide room", samples) or site.inner is None:
        return
    lengths: dict[str, list[float]] = {"inner cell": [], "outer cell": []}
    for sample in samples:
        index = sample.get("index") if isinstance(sample.get("index"), int) else -1
        cellName = "inner cell" if index in (0, 1) else "outer cell"
        cell = site.cell(0.05 if cellName == "inner cell" else 0.95)
        arm = _arm(sample)
        if sample.get("skipped") or arm is None:
            length = 0.0
        else:
            radius, angle = _polar(cell[0], cell[1], center)
            length = radius * abs(math.radians(_wrap180(_polar(arm[0], arm[1], center)[1] - angle)))
        lengths[cellName].append(length)
        _line(section, f"B{n} slide {sample.get('label', '')}", _fmt(length, 1), "mm", [slideId])
    if model.headRadius is None:
        return
    for cellName, values in lengths.items():
        if len(values) >= 2 and all(v < model.headRadius + 20 for v in values):
            _warn(model, section, slideId, f"no side slide possible at B{n} {cellName}")


# ---------------------------------------------------------------------------------
#                          4.11 Structures and enclosure
# ---------------------------------------------------------------------------------

def _rods(x: float, y: float, z: float) -> list[tuple[tuple[float, float, float], tuple[float, float, float]]]:
    joints = deltaSetup.jointPositions(x, y, z)
    if joints is None:
        return []
    rods = []
    for angle, carriageZ in zip(deltaSetup.towerAnglesDegrees, joints):
        cx, cy = _fromPolar(deltaSetup.towerRadius, angle)
        ex, ey = (x + v for v in _fromPolar(deltaSetup.endEffectorRadius, angle))
        rods.append(((ex, ey, z), (cx, cy, carriageZ)))
    return rods


def _rodToPrism(rod, faces: tuple[tuple[float, float], ...], bottom: float, top: float | None) -> float:
    (x0, y0, z0), (x1, y1, z1) = rod
    nearest = math.inf
    for k in range(41):
        t = k / 40
        x, y, z = x0 + t * (x1 - x0), y0 + t * (y1 - y0), z0 + t * (z1 - z0)
        if len(faces) == 1:
            plan = math.hypot(x - faces[0][0], y - faces[0][1])
        else:
            plan = min(_segmentDistance((x, y), faces[i], faces[i + 1]) for i in range(len(faces) - 1))
        above = 0.0 if top is None or z <= top else z - top
        below = 0.0 if z >= bottom else bottom - z
        nearest = min(nearest, math.hypot(plan, max(above, below)))
    return nearest


def _faceDirection(model: Model, label: str, x: float, y: float) -> float | None:
    radial = _polar(x, y, model.axis or (0.0, 0.0))[1]
    return {"outward": radial, "from counterclockwise": radial - 90.0,
            "from clockwise": radial + 90.0}.get(label)


def _structures(model: Model) -> None:
    section = _section(model, "4.11", "Structures and enclosure")
    _texts(model, section, [*(f"{zone}.what" for zone in ZONES), "ENC.inside", "ENC.cables"])
    center = model.axis or (0.0, 0.0)
    for zone in ZONES:
        _zone(model, section, zone, center)
    _rodClearance(model, section)
    walls = _numbers(model, "ENC.walls")
    if _need(model, section, "ENC.walls", "the enclosure walls", walls):
        _line(section, "nearest wall", _fmt(min(walls), 0), "mm from the axis", ["ENC.walls"], len(walls))
    ceiling = _number(model, "ENC.ceiling")
    stickOut, height = _number(model, "HEAD.stickOut"), _number(model, "HEAD.height")
    dial = dialZ(model, *center)
    if _need(model, section, "ENC.ceiling", "the ceiling height", ceiling) and dial is not None \
            and stickOut is not None and height is not None:
        ceilingZ = dial + ceiling
        headTop = HOME_Z + stickOut + height
        _line(section, "enclosure ceiling", _fmt(ceilingZ, 1), "mm", ["ENC.ceiling", "DIAL.r150"],
              extra=f"head top at home {headTop:.1f}")
        if ceilingZ - headTop < 20:
            _warn(model, section, "ENC.ceiling", f"the head top at home is {ceilingZ - headTop:.1f} mm under the "
                                                 "ceiling, less than 20 mm")


def _zone(model: Model, section: Section, zone: str, center: tuple[float, float]) -> None:
    touchId = f"{zone}.touch"
    faces = []
    for sample in _samples(model, touchId):
        arm = _arm(sample)
        direction = _faceDirection(model, str(sample.get("label", "")), *arm[:2]) if arm else None
        if direction is None:
            continue
        note = str(sample.get("note") or "").lower()
        if "tube" in note:
            support = _number(model, "HEAD.tubeSwing") or headSupport(direction, model)
        elif "corner" in note:
            support = model.rCorner if model.rCorner is not None else headSupport(direction, model)
        else:
            support = headSupport(direction, model)
        faces.append((arm[0] + support * math.cos(math.radians(direction)),
                      arm[1] + support * math.sin(math.radians(direction))))
    if not faces:
        if not _skipped(model, touchId):
            _missing(model, section, touchId, f"the {zone} faces")
        return
    model.zoneFaces[zone] = tuple(faces)
    polars = [_polar(x, y, center) for x, y in faces]
    angles = [a for _, a in polars]
    span = max(abs(_wrap180(a - b)) for a in angles for b in angles)
    points = " ".join(f"({x:.0f}, {y:.0f})" for x, y in faces)
    _line(section, f"{zone} faces", points, "mm", [touchId], len(faces),
          extra=f"nearest r {min(r for r, _ in polars):.1f}, span {span:.1f} deg about the axis")
    top = _number(model, f"{zone}.top")
    dial = dialZ(model, *faces[0])
    if _word(model, f"{zone}.top") == "ceiling":
        model.zoneTopZ[zone] = None
        section.lines.append(f"{zone} top: ceiling (no top)")
    elif top is not None and dial is not None:
        model.zoneTopZ[zone] = dial + top
        _line(section, f"{zone} obstacle top", _fmt(dial + top, 1), "mm (robot Z)", [f"{zone}.top"])
    else:
        model.zoneTopZ[zone] = None
        _missing(model, section, f"{zone}.top", f"the {zone} obstacle top")
    _faceKeepOut(model, section, zone, faces, center)


def _faceKeepOut(model: Model, section: Section, zone: str, faces: list, center: tuple[float, float]) -> None:
    if model.headRadius is None:
        return
    limit = model.headRadius + 10
    for x, y in faces:
        near = []
        for n, site in model.sites.items():
            if site.inner and site.outer and _segmentDistance((x, y), site.inner[:2], site.outer[:2]) < limit:
                near.append(f"the B{n} line")
        for n, feeder in model.feeders.items():
            if feeder.pick and math.hypot(x - feeder.pick[0], y - feeder.pick[1]) < limit:
                near.append(f"the F{n} pick")
        if abs(_polar(x, y, center)[0] - OLD_TRAVEL_RING) < limit:
            near.append("the old travel ring r 350")
        for thing in near:
            _warn(model, section, f"{zone}.touch", f"face point ({x:.0f}, {y:.0f}) is within {limit:.0f} mm of "
                                                   f"{thing}")


def _derivedPoints(model: Model) -> list[tuple[str, tuple[float, float, float]]]:
    points = []
    for n, feeder in model.feeders.items():
        if feeder.pick is not None:
            points.append((f"F{n} pick", feeder.pick))
    for n, site in model.sites.items():
        if site.plane is None or model.placePitch is None:
            continue
        rows = OLD_SITE_ROWS[n]
        for name, point, rise in (("inner", site.inner, 0.0), ("outer", site.outer, site.radialSlope * site.length)):
            first = site.z0 + rise + model.placePitch
            points.append((f"B{n} {name} row 1", (point[0], point[1], first)))
            points.append((f"B{n} {name} row 1 + 30", (point[0], point[1], first + 30.0)))
            points.append((f"B{n} {name} row {rows}", (point[0], point[1], first + (rows - 1) * model.placePitch)))
    if model.r0 is not None:
        points.append(("R0", model.r0))
    return points


def _rodClearance(model: Model, section: Section) -> None:
    rodDia = _number(model, "HEAD.rodDia")
    if not _need(model, section, "HEAD.rodDia", "the rod clearance", rodDia):
        return
    limit = rodDia / 2 + 10
    for zone in ZONES:
        gap = _number(model, f"{zone}.rodGap")
        if gap is not None:
            _line(section, f"{zone} rod gap", _fmt(gap, 1), "mm", [f"{zone}.rodGap"])
            if gap < limit:
                _warn(model, section, f"{zone}.rodGap", f"rod gap {gap:.1f} mm is less than {limit:.1f} mm")
        faces = model.zoneFaces.get(zone)
        if not faces:
            continue
        bottom = dialZ(model, *faces[0])
        if bottom is None:
            continue
        for name, (x, y, z) in _derivedPoints(model):
            nearest = min((_rodToPrism(rod, faces, bottom, model.zoneTopZ.get(zone)) for rod in _rods(x, y, z)),
                          default=math.inf)
            if nearest < limit:
                _warn(model, section, f"{zone}.touch", f"a rod comes within {nearest:.1f} mm of {zone} at {name}")


# ---------------------------------------------------------------------------------
#                       4.12 Reach summary, 4.13 Timing and E-Stop
# ---------------------------------------------------------------------------------

def _reach(model: Model) -> None:
    section = _section(model, "4.12", "Reach summary")
    for name, (x, y, z) in _derivedPoints(model):
        refusal = deltaSetup.reachRefusal(x, y, z)
        _line(section, name, _xyzText((x, y, z)), "mm",
              extra=f"ceiling {_fmt(deltaSetup.ceilingZ(x, y), 1)} floor {_fmt(deltaSetup.floorZ(x, y), 1)}, "
                    f"{'reachable' if refusal is None else 'NOT reachable'}")
        if refusal is not None:
            _warn(model, section, "reach", f"{name} is not reachable: {refusal}")


def _timing(model: Model) -> None:
    section = _section(model, "4.13", "Timing and E-Stop")
    for itemId in ("MAG.onTime", "MAG.offTime", "MAG.rotTime"):
        values = _numbers(model, itemId)
        if _need(model, section, itemId, "the magnet dwell times", values):
            _line(section, itemId, " ".join(f"{v:.2f}" for v in values), "s", [itemId], len(values))
    release = _answer(model, "MAG.release")
    if _need(model, section, "MAG.release", "the clean release check", release):
        _line(section, "MAG.release", "yes" if release else "no", sources=["MAG.release"])
        if release is False:
            _warn(model, section, "MAG.release", "the block does not always fall free: residual magnetism can "
                                                 "leave a block on the head")
    _texts(model, section, ["MAG.rotClear"])
    for n, feeder in model.feeders.items():
        if feeder.cycleSeconds is not None:
            _line(section, f"F{n}.load cycle", _fmt(feeder.cycleSeconds), "s", [f"F{n}.load"])
    bus = _result((_samples(model, "TIME.bus") or [None])[-1])
    commands = bus.get("commands") if isinstance(bus.get("commands"), dict) else {}
    if _need(model, section, "TIME.bus", "the bus timing", commands or None):
        for name, timing in commands.items():
            mean = _float((timing or {}).get("meanMs"))
            maxMs = _float((timing or {}).get("maxMs"))
            _line(section, f"bus {name}", f"mean {_fmt(mean)} max {_fmt(maxMs)}", "ms", ["TIME.bus"])
            if maxMs is not None and maxMs > 20:
                _warn(model, section, "TIME.bus", f"{name} took up to {maxMs:.1f} ms, more than 20 ms")
        section.lines.append(f"bus comm errors: {bus.get('commErrors')}")
    for sample in _samples(model, "EST.scope"):
        answer = sample.get("answer")
        section.lines.append(f"EST.scope {sample.get('label', '')}: {'yes' if answer else 'no'}")
        estop = sample.get("estop") if isinstance(sample.get("estop"), dict) else {}
        for moment in ("before", "at", "after"):
            if moment in estop:
                section.lines.append(f"  {moment}: {json.dumps(estop[moment], sort_keys=True)}")
    if not _samples(model, "EST.scope"):
        _missing(model, section, "EST.scope", "what the E-Stop stops")
    drop = _word(model, "EST.drop") or _fmt(_number(model, "EST.drop"))
    section.lines.append(f"EST.drop: {drop}")


# ---------------------------------------------------------------------------------
#                                 Build and format
# ---------------------------------------------------------------------------------

STEPS = (_health, _blocks, _reference, _head, _axisAndDial, _handFrame, _handHeights, _feeders, _clearance,
         _sites, _clearanceRoom, _structures, _reach, _timing)
SECTION_TITLES = {
    "_health": ("4.1", "Data health"), "_blocks": ("4.3", "Blocks"),
    "_reference": ("4.2", "Reference, pointer and drift"), "_head": ("4.4", "Head circle and support"),
    "_axisAndDial": ("4.5", "Clock axis and dial plane"),
    "_handFrame": ("4.6", "Hand angle frame and steps per revolution"), "_handHeights": ("4.7", "Hand heights"),
    "_feeders": ("4.10", "Feeders"), "_clearance": ("4.8", "Clearance above the hands"),
    "_sites": ("4.9", "Build sites"), "_clearanceRoom": ("4.8", "Clearance above the hands"),
    "_structures": ("4.11", "Structures and enclosure"),
    "_reach": ("4.12", "Reach summary"), "_timing": ("4.13", "Timing and E-Stop"),
}


def buildModel(data: dict) -> Model:
    """every value of section 4. Never raises: missing data gives MISSING lines"""
    model = Model(data if isinstance(data, dict) else {})
    for step in STEPS:
        try:
            step(model)
        except Exception as error:   # the report must survive any odd file
            number, title = SECTION_TITLES[step.__name__]
            section = model.sections.get(number) or _section(model, number, title)
            _warn(model, section, "report", f"{title} stopped early: {type(error).__name__}: {error}")
    return model


def formatReport(model: Model) -> str:
    data = model.data
    lines = ["ClockNBlock survey report",
             f"created {data.get('createdAt', '?')}   updated {data.get('updatedAt', '?')}   "
             f"simulated {data.get('simulated', '?')}"]
    for number in sorted(model.sections, key=lambda key: [int(part) for part in key.split(".")]):
        section = model.sections[number]
        title = f"{section.number} {section.title}"
        lines += ["", title, "-" * len(title), *section.lines, *section.warnings, *section.missing]
    lines += ["", f"{len(model.warnings)} warnings, {len(model.missing)} missing"]
    return "\n".join(lines) + "\n"


# ---------------------------------------------------------------------------------
#                            Quick check for the tool
# ---------------------------------------------------------------------------------

def expectedEdgeOn(model: Model, hand: str, afterSteps: float) -> float | None:
    """the next home switch 'on' edge past these steps (0 at the home edge), from the sweep fit"""
    sweep = model.hands[hand].sweep if hand in model.hands else None
    if sweep is None:
        return None
    firstOn = sweep.firstCenter - sweep.width / 2
    turns = math.floor((afterSteps - firstOn) / sweep.stepsPerRevolution) + 1
    return firstOn + turns * sweep.stepsPerRevolution


POINTER_FROM_CALIPERS = "pointerLength comes from HEAD.pointer (calipers), not from the machine"


def _itemWarning(model: Model, itemId: str) -> str | None:
    """the first warning of this item. On RF.ref, the item that measures pointerLength, the calipers note is no
    warning"""
    return next((text for warnId, text in model.warnings if warnId == itemId and
                 not (itemId == "RF.ref" and text == POINTER_FROM_CALIPERS)), None)


def _quickLine(model: Model, itemId: str) -> tuple[str, str | None]:
    samples = _samples(model, itemId)
    item = ITEMS_BY_ID.get(itemId)
    if itemId == "RF.repeat" or re.fullmatch(r"F\d\.pick", itemId):
        points = [a for a in (_arm(s) for s in samples if s.get("index") != 3 and s.get("label") != "pick test")
                  if a is not None]
        if len(points) >= 2:
            value = spread(points)
            return f"spread {value:.2f} mm (n={len(points)})", ("more than 0.3 mm" if itemId == "RF.repeat"
                                                               and value > 0.3 else None)
    if itemId.endswith(".drift") or itemId == "TIME.fastRepeat":
        delta = _deltaToR0(model, samples[-1]) if samples else None
        if delta is not None:
            return f"vs R0 {_deltaText(delta)} mm", ("more than 0.3 mm" if delta[3] > 0.3 else None)
    if re.fullmatch(r"S\d\.grid", itemId) and len(samples) >= 3:
        plane = model.sites[int(itemId[1])].plane
        if plane is not None:
            radial, cross = math.degrees(math.atan(plane.b)), math.degrees(math.atan(plane.c))
            text = f"radial {radial:.2f} deg cross {cross:.2f} deg max {plane.maxResidual:.2f} mm"
            bad = abs(radial) > 1 or abs(cross) > 1 or plane.maxResidual > 0.3
            return text, ("slope over 1 deg or residual over 0.3 mm" if bad else None)
    if itemId in DIAL_ITEMS:
        points = [p for dialId in DIAL_ITEMS for p in _surfacePoints(model, dialId)]
        plane = fitPlane(points)
        if plane is not None:
            return f"dial plane max {plane.maxResidual:.2f} mm rms {plane.rms:.2f} (n={plane.count})", \
                ("rms over 0.3 mm" if plane.rms > 0.3 else None)
    if itemId in ("HR.minTip", "HR.hrTip"):
        circle = fitCircle([(a[0], a[1]) for a in (_arm(s) for s in samples) if a is not None])
        if circle is not None:
            return (f"center x {circle.x:.2f} y {circle.y:.2f} se {circle.centerStdError:.3f} "
                    f"max {circle.maxResidual:.2f} mm"), ("residual over 1 mm" if circle.maxResidual > 1 else None)
    if item is not None and item.kind == "number":
        values = _rawNumbers(model, itemId)
        if len(values) >= 2:
            return f"mean {statistics.fmean(values):.3f} sd {statistics.stdev(values):.3f} max {max(values):.3f}", None
    return "", None


def quickCheck(model: Model, itemId: str) -> str:
    """the check line for the tool (section 3.10). It starts with 'CHECK: ' past a warning limit"""
    try:
        text, problem = _quickLine(model, itemId)
    except Exception as error:   # the tool must never fail on a check line
        return f"check failed: {type(error).__name__}"
    problem = problem or _itemWarning(model, itemId)
    if problem:
        return f"CHECK: {problem}" + (f" ({text})" if text else "")
    return text
