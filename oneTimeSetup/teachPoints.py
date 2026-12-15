#      ******************************************************************
#      *                                                                *
#      *     Points and measurements the survey walks the operator      *
#      *                                                                *
#      *            Arnav Wadhwa                     12/15/2026         *
#      *                                                                *
#      ******************************************************************

import math
from dataclasses import dataclass
from typing import Literal

HandName = Literal["minute", "hour"]
Kind = Literal["teachArm", "teachHand", "number", "text", "yesNo", "script"]
Contact = Literal["magnet", "block", "pointer", "pointerOver", "headEdge", "none"]
Held = Literal["nothing", "block", "pointer"]
Need = Literal[
    "armHomed",          # robot state STOPPED with a known position (every teachArm item has it implicitly)
    "freshHome",         # the arm was homed after the previous sample of this item (see G9)
    "freshCycle",        # a feeder cycle of the item's feeder ended ok after the previous sample
    "holdNothing", "holdBlock", "holdPointer",   # implied by the contact, see CONTACT_HELD
    "rotationPick", "rotationPlace",
    "handsHomed",        # both hands HOME_OK and homed in this session
    "handsStopped",
    "pistonsDown",       # no up piston on and no Exit sensor True (the item's feeder only, or all)
    "feederExit",        # the Exit sensor of the item's feeder reads True
    "scriptRan",         # the item's script ended ok after the previous sample (teach-arm items with a script)
]

CONTACT_HELD: dict[Contact, Held | None] = {
    "magnet": "nothing", "block": "block", "pointer": "pointer",
    "pointerOver": "pointer", "headEdge": None, "none": None,
}


@dataclass(frozen=True)
class Nominal:
    r: float                      # mm, polar about the robot origin
    theta: float                  # deg
    z: float | None = None        # mm, magnet-face frame, None when unknown
    hover: float = 30.0           # mm above z (plus heldDrop) where g stops
    userCoords: bool = False      # True for old constants: converted with RF.offset (section 0.8)


@dataclass(frozen=True)
class Sample:
    label: str = ""
    nominal: Nominal | None = None
    contact: Contact | None = None   # overrides the item contact (RF.ref, the F{n}.pick test)
    needs: tuple[Need, ...] = ()     # added to the item needs for this sample only
    along: float | None = None    # site grid: fraction from the inner end to the outer end
    across: int | None = None     # site grid: -1, 0, +1 times the across offset c
    handTargets: tuple[tuple[HandName, float], ...] = ()   # clock degrees for the a key
    oppositeOfSample: bool = False   # hand targets point both hands opposite the sample (needs phi0)


@dataclass(frozen=True)
class Item:
    id: str
    group: str
    title: str
    kind: Kind
    instruction: str
    why: str
    usedBy: str                   # one line: how the report uses it
    samples: tuple[Sample, ...] = (Sample(),)
    contact: Contact = "none"
    needs: tuple[Need, ...] = ()
    hand: HandName | None = None  # teachHand items, and hand scripts
    feeder: int | None = None     # feeder items
    site: int | None = None       # site items
    zone: str | None = None       # POLE zone items
    script: str | None = None     # robotOffset, handHome, handSweep, edgeCheck, feederCycle, busTiming, fastLoop
    scriptArgs: tuple[tuple[str, float], ...] = ()   # for example (("revolutions", 5),)
    unit: str = ""
    minValue: float | None = None
    maxValue: float | None = None
    words: tuple[str, ...] = ()   # extra words a number item accepts, for example ("ceiling",)
    gridFrom: str | None = None   # S{n}.grid: id of the ends item
    autoSkip: str | None = None   # rule name for samples the tool skips by itself: "keepOut", "feederGap"
    old: str = ""                 # what it replaces in the staged worksheet or points

    @property
    def repeats(self) -> int:
        return len(self.samples)


@dataclass(frozen=True)
class Group:
    id: str
    title: str
    setup: str                    # shown when the operator enters the group
    items: tuple[Item, ...]


# Nominal values from Objects/constants.py, copied, not imported (section 0.8). User coordinates, polar r, theta, z.
OLD_FEEDER_PICKS: tuple[tuple[float, float, float], ...] = (
    (343.0, 308.000, -1472.6),
    (340.8, 217.512, -1471.7),
    (338.6, 127.862, -1471.2),
    (341.2, 37.535, -1468.6),
)
OLD_SITE_LINES: tuple[tuple[tuple[float, float, float], tuple[float, float, float]], ...] = (
    ((303.6, 351.870, -1443.8), (478.3, 351.789, -1445.3)),
    ((295.8, 263.268, -1444.8), (543.6, 262.883, -1444.8)),
    ((288.8, 172.206, -1445.3), (524.9, 172.340, -1448.4)),
    ((290.1, 82.162, -1448.4), (414.2, 82.032, -1450.0)),
)
OLD_SITE_ROWS = (6, 8, 7, 6)
OLD_POLES: dict[str, tuple[float, float, float]] = {
    "P0": (398.3, 270.719, -1438.1),
    "P1": (425.9, 206.192, -1438.1),
    "P2": (429.2, 332.259, -1398.1),
}
T90_GUESS = (400.0, 90.0, -1400.0)                 # r, theta, z in robot coordinates, not an old value
OLD_HEAD_RADIUS = 80.0
TOWER_RADIUS = 487.6          # the carriage rail line, robot coordinates
TOWER_KEEP_OUT = 85.0         # the old app placed blocks at B3 r 414.2, 96 mm from the back rail line
DIAL_ANGLES = (15, 60, 105, 150, 195, 240, 285, 330)
DIAL_RADII = (150, 250, 330, 450)
GRID_ALONG = (0.05, 0.35, 0.65, 0.95)
GRID_ACROSS = (-1, 0, 1)
FRONT_TARGET = (300.0, 270.0)   # r, theta of the pointer swap spot
PAPER_GAP = "Lower until a sheet of paper under it just drags. Never press."

ZONES = ("P0", "P1", "P2", "T90")
ENC_CABLE_ANGLES = (15, 105, 195, 285)
_OPPOSITE = Sample(oppositeOfSample=True)


def _samples(*labels: str, **fields) -> tuple[Sample, ...]:
    return tuple(Sample(label, **fields) for label in labels)


def _degrees(*angles: float) -> tuple[float, ...]:
    return tuple(float(angle) for angle in angles)


# ---------------------------------------------------------------------------------
#                                 SYS, BLK, HEAD
# ---------------------------------------------------------------------------------

def _sysItems() -> tuple[Item, ...]:
    return (
        Item("SYS.pi", "SYS", "Raspberry Pi model", "text",
             "Type the Pi model. Run cat /proc/device-tree/model in another tmux window if you do not know it.",
             "the bus timing and the loop rate of the rewrite depend on the Pi.",
             "printed in the header.", old="C1 (stays)"),
        Item("SYS.net", "SYS", "Network at the museum", "text",
             "Is the Pi on WiFi only, or is wired Ethernet available? Type the answer.",
             "decides how the rewrite reports faults and gets the time (the hands tell real time).",
             "printed.", old="C2 (stays)"),
        Item("SYS.lcd", "SYS", "Robot board configuration on the LCD", "text",
             "Open the DPi_Robot LCD menu. Read the robot type, steps/mm, arm length, tower radius, effector radius, "
             "min Z, max Z, the user XYZ offsets, default acceleration, junction deviation, homing speed, max homing "
             "distance, microstepping and the reverse step direction flag. Type them in that order, separated by "
             "commas. Close the menu when you are done (the board does not answer while the menu is open).",
             "no command reads the board configuration back. The kinematic checks in the tool and the rewrite are "
             "only right if the board holds the same numbers. The motion settings decide whether the arm loses steps.",
             "compares each typed number with LinearDeltaRobotSetup. Warns on any difference over 0.01.", old="new"),
    )


def _blkItems() -> tuple[Item, ...]:
    return (
        Item("BLK.height", "BLK", "Block heights", "number",
             "Measure the height of each block with calipers, between the two faces that touch in a stack. "
             "Type one value per block.",
             "the tallest block sets the clearance of a carried block.",
             "mean, standard deviation, max. clearPitch = max.",
             samples=_samples(*(f"block {k}" for k in range(1, 21))),
             unit="mm", minValue=28, maxValue=32, old="M6 (stays, 20 samples)"),
        Item("BLK.width", "BLK", "Block widths", "number",
             "Measure 5 blocks across both horizontal directions.",
             "sets the block footprint, the spacing in a row and the corner radius of a carried block (half diagonal).",
             "max width, block corner radius = max width * sqrt(2) / 2.",
             samples=_samples(*(f"block {k} {axis}" for k in range(1, 6) for axis in ("X", "Y"))),
             unit="mm", minValue=28, maxValue=32, old="M6b (stays)"),
        Item("BLK.stack", "BLK", "Stack height of 8 blocks", "number",
             "Stack 8 random blocks on a flat surface. Measure the total height with a ruler or tall calipers. "
             "Mix the blocks and do it 3 times.",
             "printed blocks warp and have an elephant foot, so one block does not show the real pitch of a stack. "
             "The place Z of row k uses this pitch.",
             "placePitch = mean / 8.",
             samples=_samples("stack 1", "stack 2", "stack 3"),
             unit="mm", minValue=200, maxValue=260, old="new"),
    )


def _headItems() -> tuple[Item, ...]:
    return (
        Item("HEAD.corner", "HEAD", "Head corner radius", "number",
             "Measure from the magnet center to the farthest point of a corner of the head hexagon, in plan view.",
             "this is the radius of the circle that models the head (the circumscribed circle).",
             "max of the samples feeds the head circle.",
             samples=_samples("corner A", "corner B", "corner C"),
             unit="mm", minValue=30, maxValue=150, old="M1 (stays, 3 samples)"),
        Item("HEAD.flats", "HEAD", "Head flat-to-flat width", "number",
             "Measure across two opposite flats of the hexagon. Do it for all three pairs.",
             "gives the inscribed radius. With HEAD.corner it checks that the shape is a regular hexagon, and it "
             "gives the support distance of a flat for the structure faces.",
             "rFlat = mean / 2. Regular-hexagon check.",
             samples=_samples("flats A", "flats B", "flats C"),
             unit="mm", minValue=80, maxValue=200, old="M1b (stays)"),
        Item("HEAD.stickOut", "HEAD", "Magnet stick-out", "number",
             "Measure from the head underside down to the magnet face. Type a negative number if the face is recessed.",
             "links the magnet-face frame to the head underside.",
             "head underside height = magnet face + stick-out.",
             unit="mm", minValue=-20, maxValue=60, old="M2 (stays)"),
        Item("HEAD.height", "HEAD", "Head height", "number",
             "Measure from the head underside up to the highest part that moves with the head, fittings included.",
             "the head can hit the underside of the hour hand counterweight, a pole bracket or the enclosure ceiling "
             "with its top.",
             "head top = underside + height.",
             unit="mm", minValue=10, maxValue=300, old="M2b (stays)"),
        Item("HEAD.rotor", "HEAD", "Rotating part radius", "number",
             "Measure from the magnet center to the farthest point of the part that turns with the magnet.",
             "if the rotor reaches past the hexagon, the head circle must grow.",
             "one input to the head circle.",
             unit="mm", minValue=0, maxValue=150, old="new"),
        Item("HEAD.tubeDrop", "HEAD", "Lowest hanging tube or cable", "number",
             "Measure how far the lowest air tube, cable or fitting hangs below the head underside. "
             "Type 0 if nothing hangs.",
             "a hanging tube is the lowest point of the head if it hangs below the magnet face.",
             "lowest point of the bare head.",
             unit="mm", minValue=0, maxValue=300, old="M4 (changes, split)"),
        Item("HEAD.tubeSwing", "HEAD", "Tube swing radius", "number",
             "Push each hanging tube or cable gently sideways. Measure the farthest it reaches from the magnet center "
             "in plan view. Type 0 if nothing hangs.",
             "a swinging tube can catch a tower even if the hexagon clears it.",
             "one input to the head circle.",
             unit="mm", minValue=0, maxValue=400, old="M4 (changes, split)"),
        Item("HEAD.rotAngle", "HEAD", "Rotation angle", "number",
             "Switch the rotation with t and watch the magnet. Type the angle from pick to place. "
             "Counterclockwise looking down is positive.",
             "the carried block turns by this angle between pick and place. A delta keeps the yaw through a move, "
             "so the yaw at a site is the pocket yaw of the feeder plus this angle.",
             "block yaw at each site (section 4.9), pointer offset (section 4.2).",
             unit="deg", minValue=-180, maxValue=180, old="new"),
        Item("HEAD.pointer", "HEAD", "Pointer length", "number",
             "Measure the pointer with calipers, from its top face to the cone tip.",
             "the first value of pointerLength. RF.ref measures it again on the machine.",
             "compared with the pointerLength from RF.ref.",
             unit="mm", minValue=20, maxValue=120, old="new"),
        Item("HEAD.rodDia", "HEAD", "Arm rod size", "number",
             "Measure the diameter of one arm rod, and of the ball joint at each end. Type the larger.",
             "the six rods sweep the volume between the carriages and the head. The report checks them against "
             "the structures.",
             "rod clearance (section 4.11).",
             unit="mm", minValue=3, maxValue=40, old="new"),
    )


# ---------------------------------------------------------------------------------
#                                       KB
# ---------------------------------------------------------------------------------

def _kbHandItems(hand: HandName) -> tuple[Item, ...]:
    prefix = "min" if hand == "minute" else "hr"
    name = hand.capitalize()
    return (
        Item(f"KB.{prefix}Length", "KB", f"{name} hand length", "number",
             f"Measure from the hand axis to the tip of the {hand} hand.",
             "the hand sweep radius in the collision map.",
             "sweep radius. Compared with the fitted tip mark radius.",
             unit="mm", minValue=100, maxValue=600, old="hands table (changes)"),
        Item(f"KB.{prefix}Tail", "KB", f"{name} hand tail length", "number",
             f"Measure from the axis to the end of the counterweight or tail on the far side of the {hand} hand. "
             "Type 0 if there is no tail.",
             "the tail sweeps a second sector of the dial.",
             "tail radius in the hand outline.",
             unit="mm", minValue=0, maxValue=300, old="new"),
        Item(f"KB.{prefix}TailWidth", "KB", f"{name} tail width", "number",
             "Measure the widest point of the tail or counterweight.",
             "the tail footprint in the hand outline.",
             "hand outline.",
             unit="mm", minValue=3, maxValue=150, old="new"),
        Item(f"KB.{prefix}TailThick", "KB", f"{name} tail thickness", "number",
             "Measure the thickest point of the tail or counterweight with calipers.",
             "a counterweight is often thicker than the hand. Its underside can be lower than the hand underside.",
             "tail underside = tail top - thickness.",
             unit="mm", minValue=1, maxValue=80, old="new"),
        Item(f"KB.{prefix}Width", "KB", f"{name} hand width", "number",
             f"Measure the width of the {hand} hand at each spot.",
             "the hand footprint at each radius.",
             "hand outline.",
             samples=_samples("at 1/3 of the length", "at 2/3 of the length", "20 mm from the tip"),
             unit="mm", minValue=3, maxValue=100, old="hands table (changes, 3 radii)"),
        Item(f"KB.{prefix}Thick", "KB", f"{name} hand thickness", "number",
             f"Measure the thickness of the {hand} hand with calipers.",
             "underside = top - thickness. The gap above a raised feeder block depends on it.",
             f"{hand} underside.",
             samples=_samples("near the hub", "20 mm from the tip"),
             unit="mm", minValue=1, maxValue=40, old="hands table (stays)"),
    )


def _kbItems() -> tuple[Item, ...]:
    return (
        Item("KB.stack", "KB", "Stack order", "yesNo",
             "Look from the side. Is the minute hand under the hour hand?",
             "the user said so. The report checks it against the taught heights.",
             "warns if the taught tops contradict the answer.", old="new"),
        *_kbHandItems("minute"),
        *_kbHandItems("hour"),
        Item("KB.capDia", "KB", "Center cap diameter", "number",
             "Measure the diameter of the cap or nut on top of the hand axis.",
             "the cap is an obstacle at the center. It also sets the first clear spot of the hand profiles.",
             "center obstacle radius.",
             unit="mm", minValue=0, maxValue=200, old="M7 (changes)"),
        Item("KB.capHeight", "KB", "Cap height above the hour hand", "number",
             "Measure with calipers from the hour hand top next to the hub up to the cap top.",
             "a fallback for HR.cap, and a check of it.",
             "capTop = hour top + this value when HR.cap is skipped.",
             unit="mm", minValue=-20, maxValue=100, old="M7 (changes)"),
        Item("KB.hrGears", "KB", "Hour hand gears", "text",
             "Count the teeth on every gear from the hour motor to the hand. Type them in order, motor first. "
             "The code assumes 5:1, but 8290 steps/rev matches 57:11.",
             "a check of the HF.hrSweep fit. The fit decides whether the hour hand drifts.",
             "steps/rev = 1600 * product of ratios. A check of the sweep fit, and the value only when no valid "
             "sweep fit exists (section 4.6).",
             old="M8a (stays)"),
        Item("KB.minGears", "KB", "Minute hand gearbox", "text",
             "Type the label or part number of the minute gearbox, its ratio from the datasheet, and the teeth on "
             "any gears after it. Type whole tooth counts (a:b) where you know them. The report does not use a "
             "rounded ratio such as 204.4:1 as exact.",
             "a check of the HF.minSweep fit (327052 steps/rev includes a 1.002 fudge).",
             "as KB.hrGears with HF.minSweep when the text holds an exact ratio.",
             old="M8b (stays)"),
    )


# ---------------------------------------------------------------------------------
#                                       RF
# ---------------------------------------------------------------------------------

def _rfItems() -> tuple[Item, ...]:
    return (
        Item("RF.offset", "RF", "User coordinate offset", "script",
             "Press Enter. The tool reads the position in user and robot coordinates and saves the difference.",
             "the old app worked in user coordinates. The tool converts the old nominals with it (section 0.8).",
             "prints the offset. Warns if any axis is not 0.0.",
             needs=("armHomed",), script="robotOffset", old="new"),
        Item("RF.front", "RF", "Front direction check", "yesNo",
             "Press g to go to X 0, Y -200 at the travel height. Does the head move toward the front middle, "
             "between the two front towers? Answer y or n, and type where it went if n.",
             "proves that the robot frame matches the firmware tower layout.",
             "warns if n.",
             samples=(Sample(nominal=Nominal(200.0, 270.0, None, hover=0.0)),),
             old="M5 (changes, the tool drives it)"),
        Item("RF.corner", "RF", "Head corner angle", "number",
             "Look at the head from above or below. Type the robot angle of the corner nearest to +X (right arrow "
             "moves the head to +X).",
             "the real hexagon orientation. The structure faces use it (section 4.11).",
             "printed with the head model.",
             unit="deg", minValue=0, maxValue=60, old="M1c (changes, an angle not a flat-or-corner answer)"),
        Item("RF.ref", "RF", "Drift reference R0", "teachArm",
             "Pick a rigid flat spot on the frame, at least 20 mm wide, that you can find again. It must be at least "
             "150 mm from every feeder exit and site, not on the dial, and outside the minute hand's reach if you "
             "can. Punch or draw a small center mark. Sample 1: center the bare magnet over the mark and paper-drag. "
             "Then rise, G front, put the pointer on (m, p), and come back. Sample 2: pointer on the mark. Keep the "
             "pointer on the magnet for the rest of this group.",
             "every later stage checks for lost steps and slip against this point. The two samples on the same flat "
             "give the pointer length on the machine.",
             "R0 = sample 2. pointerLength = sample 2 z - sample 1 z.",
             samples=(Sample("bare magnet", contact="magnet"), Sample("pointer", contact="pointer")),
             contact="pointer", old="reference (stays)"),
        Item("RF.pointer", "RF", "Pointer offset", "teachArm",
             "Touch the R0 mark with the pointer, once in each rotation (rise 5 mm before you press t).",
             "if the pointer sits off the magnet center, its XY is off. The rotation turns the offset by "
             "HEAD.rotAngle, so two touches give its size.",
             "pointer offset = |d| / (2 sin(rotAngle / 2)).",
             samples=_samples("rotation pick", "rotation place"), contact="pointer", old="new"),
        Item("RF.repeat", "RF", "Approach repeatability", "teachArm",
             "Rise 20 mm (w). Move 20 mm in the labeled direction away from R0. Come back and touch R0 again. "
             "For 'from above', only rise and come down.",
             "the spread is the backlash and the repeatability of the arm. It sets the margins of the planner.",
             "spread in XY and Z, max distance from the mean.",
             samples=_samples("from +X", "from -X", "from +Y", "from -Y", "from above"),
             contact="pointer", old="new"),
        Item("RF.rehome", "RF", "Homing repeatability", "teachArm",
             "Press h to home the arm. Then go back to R0 (g goes above it) and touch it. Do it 3 times.",
             "the rewrite re-homes. This shows how far a home moves the frame.",
             "spread vs R0.",
             samples=_samples("after home 1", "after home 2", "after home 3"),
             contact="pointer", needs=("freshHome",), old="new"),
    )


# ---------------------------------------------------------------------------------
#                                    HF, HR
# ---------------------------------------------------------------------------------

def _hfHandHome(hand: HandName) -> Item:
    prefix = "min" if hand == "minute" else "hr"
    return Item(
        f"HF.{prefix}Home", "HF", f"Home the {hand} hand", "script",
        f"Press Enter. The {hand} hand turns forward until its home switch trips, then creeps back onto it. "
        "Space stops it.",
        "the rewrite homes the hands at startup. The firmware must support homing (command 0xc0).",
        "warns if not ok.",
        hand=hand, script="handHome", old="new")


def _hfSweep(hand: HandName, revolutions: int, speed: int, creep: int, minutes: int, old: str) -> Item:
    prefix = "min" if hand == "minute" else "hr"
    return Item(
        f"HF.{prefix}Sweep", "HF", f"{hand.capitalize()} home switch window", "script",
        f"Press Enter. The {hand} hand turns forward {revolutions} full turns. It runs at {speed} steps/s and "
        f"creeps at {creep} steps/s near each switch edge (about {minutes} minutes). The tool logs where the home "
        "switch turns on and off. Space stops it.",
        "gives the true steps per revolution (the 1.002 fudge) and the switch window. The hands must tell real "
        "time, so the fit must resolve 1 s/day.",
        "steps/rev fit with its standard error, time error per day. A valid fit is the steps/rev in use. "
        "The KB gears only check it.",
        hand=hand, script="handSweep", scriptArgs=(("revolutions", revolutions),), old=old)


def _hfTwelve(hand: HandName) -> Item:
    prefix = "min" if hand == "minute" else "hr"
    return Item(
        f"HF.{prefix}Twelve", "HF", f"{hand.capitalize()} hand at 12 o'clock", "teachHand",
        f"On the HANDS page, jog the {hand} hand until it points exactly at the 12 o'clock mark on the dial. "
        "Look straight down along the hand. For the first sample, finish with forward jogs. For the second, "
        "overshoot and finish with backward jogs. Press Enter at each.",
        "replaces the hand-trained +2025 and -81100 offsets and the unexplained 6.3 deg HOUR_HAND_OFFSET. "
        "The difference is the backlash.",
        "twelveSteps = mean, backlash = difference.",
        samples=_samples("approach forward (clockwise)", "approach backward"),
        needs=("handsHomed", "handsStopped"), hand=hand, old="M9 12 o'clock column (changes, 2 samples)")


def _hfItems() -> tuple[Item, ...]:
    return (
        _hfHandHome("minute"),
        _hfHandHome("hour"),
        _hfSweep("minute", 5, 2000, 40, 20, "M9 (changes, now automatic)"),
        _hfSweep("hour", 6, 100, 10, 13, "M9"),
        _hfTwelve("minute"),
        _hfTwelve("hour"),
        Item("HF.gap", "HF", "Gap between the hands", "number",
             "On the HANDS page, move both hands to clock 0 (g, 0) so the hour hand lies over the minute hand. "
             "Slide feeler gauges between the top of the minute hand and the underside of the hour hand at each "
             "spot. Type the thickest gauge that fits.",
             "the user asked for the stack and the gap. It cross-checks the taught heights.",
             "compared with hour underside - minute top.",
             samples=_samples("at the hub", "at the hour tip"),
             unit="mm", minValue=0, maxValue=50, old="new"),
    )


_HR_NEEDS: tuple[Need, ...] = ("handsHomed", "handsStopped")
_DRIFT_WHY = "shows whether the arm lost steps or the frame moved since R0."


def _driftItem(itemId: str, group: str, title: str, needs: tuple[Need, ...] = ("pistonsDown",),
               instruction: str = "Go back to R0 (g goes above it). Touch it.",
               old: str = "reference.check (changes, one per group)") -> Item:
    return Item(itemId, group, title, "teachArm", instruction, _DRIFT_WHY, "drift vs R0.",
                samples=(_OPPOSITE,), contact="pointer", needs=needs, old=old)


def _hrTip(hand: HandName) -> Item:
    other: HandName = "hour" if hand == "minute" else "minute"
    prefix = "min" if hand == "minute" else "hr"
    samples = tuple(
        Sample(f"{hand} at {angle}", handTargets=((hand, float(angle)), (other, float((angle + 90) % 360))))
        for angle in range(0, 360, 45)
    )
    return Item(
        f"HR.{prefix}Tip", "HR", f"{hand.capitalize()} hand top near the tip", "teachArm",
        "Raise the arm. Press a to move both hands to this sample's angles. If the tip lies over a feeder or a "
        f"site, jog the {hand} hand 20 deg further and note it. Make a pencil mark on the {hand} hand centerline "
        "20 mm in from the tip, once. Touch the mark with the pointer.",
        "a circle through the 8 marks gives the clock axis in robot XY. The step counts give the robot angle of "
        f"12 o'clock and the turn direction. The Z values give the {hand} hand top and any tilt of the axis.",
        f"axis fit, angle frame, {hand} top.",
        samples=samples, contact="pointer", needs=_HR_NEEDS, hand=hand,
        old=f"{hand}Hand.a, {hand}Hand.b (changes, 8 samples, other hand moved away)")


def _hrProfile(hand: HandName) -> Item:
    other: HandName = "hour" if hand == "minute" else "minute"
    prefix = "min" if hand == "minute" else "hr"
    targets = ((hand, 90.0), (other, 180.0))
    return Item(
        f"HR.{prefix}Profile", "HR", f"{hand.capitalize()} hand top along its length", "teachArm",
        f"Press a to move the hands. Touch the {hand} hand centerline at each spot, from the hub outward. "
        f"The first clear spot is the spot nearest the hub where the head clears the cap and the {other} hand. "
        "The tool shows its distance from the axis.",
        "the hand can droop or rise along its length. The user asked for the height above the hands.",
        "z(rho) line fit and the highest point.",
        samples=_samples("first clear spot", "at 1/2", "at 3/4", "20 mm from the tip", handTargets=targets),
        contact="pointer", needs=_HR_NEEDS, hand=hand, old="new")


def _hrTail(hand: HandName) -> Item:
    other: HandName = "hour" if hand == "minute" else "minute"
    prefix = "min" if hand == "minute" else "hr"
    return Item(
        f"HR.{prefix}Tail", "HR", f"{hand.capitalize()} tail top", "teachArm",
        "Touch the highest point of the tail or counterweight. Skip (x) if the head touches anything first.",
        "a counterweight can be taller than the hand. The clearance above the hands must include it.",
        "tail top per hand.",
        samples=(
            Sample("tail at 90", handTargets=((hand, 270.0), (other, 0.0))),
            Sample("tail at 270", handTargets=((hand, 90.0), (other, 180.0))),
        ),
        contact="pointer", needs=_HR_NEEDS, hand=hand, old="new")


def _hrItems() -> tuple[Item, ...]:
    return (
        Item("HR.cap", "HR", "Center cap top", "teachArm",
             "Put the pointer tip on the middle of the cap on the hand axis. Paper-drag.",
             "the cap is the highest point at the center. Its XY is a direct check of the fitted axis.",
             "cap top Z, cap XY vs fitted axis.",
             samples=(Sample(nominal=Nominal(0.0, 0.0, None, hover=30.0),
                             handTargets=(("minute", 0.0), ("hour", 90.0))),),
             contact="pointer", needs=_HR_NEEDS,
             old="clockAxis (changes, now a check, the axis comes from the fit)"),
        _hrTip("minute"),
        _hrProfile("minute"),
        _hrTail("minute"),
        _hrTip("hour"),
        _hrProfile("hour"),
        _hrTail("hour"),
        _driftItem("HR.drift", "HR", "Drift check after the hands", needs=(*_HR_NEEDS, "pistonsDown")),
    )


# ---------------------------------------------------------------------------------
#                                      DIAL
# ---------------------------------------------------------------------------------

def _dialRing(radius: int) -> Item:
    return Item(
        f"DIAL.r{radius}", "DIAL", f"Dial at r {radius}", "teachArm",
        "Press a, then g to go above the sample spot. Jog down. Touch the bare dial with the pointer.",
        "the dial plane is the reference for every height. A bowl shape shows a delta calibration error, not a "
        "tilted dial, and the old sites all drop outward, which matches such an error.",
        "dial plane fit, bowl term.",
        samples=tuple(
            Sample(f"{radius} at {angle}", nominal=Nominal(float(radius), float(angle), None, hover=15.0),
                   oppositeOfSample=True)
            for angle in DIAL_ANGLES
        ),
        contact="pointer", autoSkip="keepOut", old="dial.* (changes, 4 rings instead of 1)")


def _dialItems() -> tuple[Item, ...]:
    return (
        *(_dialRing(radius) for radius in DIAL_RADII),
        Item("DIAL.rim", "DIAL", "Dial edge", "number",
             "Measure with a tape from the hand axis to the dial edge, and the height of any rim.",
             "the site outer ends reach r 543, and the side slides and the go-to legs run past r 330. The floor "
             "past the rim is unknown.",
             "floor past the rim radius is \"unknown\" unless a sample covers it.",
             samples=_samples("dial outer radius", "rim or lip height above the dial (0 if none)"),
             unit="mm", minValue=0, maxValue=1000, old="new"),
        _driftItem("DIAL.drift", "DIAL", "Drift check after the dial map"),
    )


# ---------------------------------------------------------------------------------
#                                      FEED
# ---------------------------------------------------------------------------------

def _feederBlock1(n: int) -> tuple[Item, ...]:
    r, theta, z = OLD_FEEDER_PICKS[n]
    pickNominal = Nominal(r, theta, z, hover=30.0, userCoords=True)
    cycleNeeds: tuple[Need, ...] = ("feederExit", "freshCycle")
    return (
        Item(f"F{n}.load", "FEED", f"Feeder {n} cycle", "script",
             f"Press Enter. The tool runs one cycle on feeder {n}: up piston down, side piston pushes, wait for "
             "Feed_2, up piston up, wait for Exit, side piston back. Each wait times out after 5 s.",
             "proves the piston map and the sensors, and gives the cycle time per feeder.",
             "cycle time, failures.",
             feeder=n, script="feederCycle", old="M16 (changes, the tool times it)"),
        Item(f"F{n}.reach", "FEED", f"Feeder {n} intrusions", "text",
             "Run a cycle (c) and watch it. Type how far the side piston, a raised block, or a piston rod sticks "
             "out past the feeder into the dial area, or 'none'.",
             "these are moving obstacles the planner must know.",
             "printed.",
             feeder=n, old="M11 (changes, split)"),
        Item(f"F{n}.pick", "FEED", f"Feeder {n} pickup point", "teachArm",
             "Cycle samples: press g, look from two sides and center the magnet over the raised block. Jog down and "
             "paper-drag on the block top. Save. Then lift the block away: magnet on (m, b), wait 1 s, rise 30 mm, "
             "polar jog in 100 mm, jog down until the block is about 5 mm above the dial, magnet off (m, y). Rise "
             "30 mm and run a new cycle (c) before the next sample. 'Pick test': after the cycle 3 save, turn the "
             "magnet on (m, b) at that Z, wait 1 s, rise 30 mm, and press Enter. Then put the block on the dial as "
             "above.",
             "the pickup point the user named. Three cycles show the variation from one cycle to the next (piston "
             "stroke, block height, play in the exit pocket). The pick test proves that the magnet lifts a block at "
             "the taught Z.",
             "pick XYZ (mean of the 3 cycles), spread, polar about the axis, pick test.",
             samples=(
                 *_samples("cycle 1", "cycle 2", "cycle 3", nominal=pickNominal, needs=cycleNeeds,
                           oppositeOfSample=True),
                 Sample("pick test", nominal=pickNominal, contact="none", needs=("holdBlock",),
                        oppositeOfSample=True),
             ),
             contact="magnet", needs=("rotationPick",), feeder=n,
             old=f"feeder{n}.pick (changes, 3 cycles and a test)"),
    )


def _feederBlock2(n: int) -> tuple[Item, ...]:
    return (
        Item(f"F{n}.yaw", "FEED", f"Feeder {n} pocket yaw", "teachArm",
             "Run a cycle (c) so a block stands raised. Put the pointer tip over each top corner of the block face "
             "that faces the clock center, about 1 mm above it. Left and right as you look from the clock center.",
             "blocks in a row stand about 1 mm apart. A yaw error of 3 deg makes each block about 0.8 mm wider per "
             "side, which closes that gap.",
             "pocketYaw = angle of the corner-to-corner vector (section 4.10).",
             samples=_samples("left corner of the inward face", "right corner of the inward face",
                              oppositeOfSample=True),
             contact="pointerOver", needs=("feederExit", "rotationPick"), feeder=n, old="new"),
        Item(f"F{n}.surface", "FEED", f"Feeder {n} surface around the exit", "teachArm",
             "Lower the up piston (e). Touch the flat surface next to the exit hole on each side.",
             "the floor height around the feeder in the collision map. The raised height of the block follows "
             "from it.",
             "surface Z, raised block height.",
             samples=_samples("inward of the exit", "counterclockwise side", "clockwise side",
                              oppositeOfSample=True),
             contact="pointer", needs=("pistonsDown",), feeder=n,
             old=f"feeder{n}.surface (changes, 3 samples)"),
        Item(f"F{n}.tallest", "FEED", f"Feeder {n} tallest part", "teachArm",
             "Find the highest part within 120 mm of the exit (guide, lip, sensor housing). Touch its top. Skip "
             "with x if nothing sticks up.",
             "the head circle is about 80 mm plus the tubes, so the head passes over parts out to 120 mm during a "
             "pick. The old side slide passed only 5 mm over the feeder.",
             "tallest Z above the pick Z.",
             samples=(_OPPOSITE,), contact="pointer", feeder=n, old="M11 (changes, taught)"),
        Item(f"F{n}.outline", "FEED", f"Feeder {n} plan outline", "teachArm",
             "Put the pointer tip over each plan corner of the feeder parts that stand above the dial, about 2 mm "
             "above the top. Left and right as you look from the clock center.",
             "the feeder obstacle in the floor map, not only 3 surface points.",
             f"the feeder obstacle is the convex hull of the outline at the height max(F{n}.tallest, outline Z).",
             samples=_samples("inner left", "inner right", "outer left", "outer right", oppositeOfSample=True),
             contact="pointerOver", feeder=n, old="new"),
    )


def _feedItems() -> tuple[Item, ...]:
    return (
        *(item for n in range(4) for item in _feederBlock1(n)),
        *(item for n in range(4) for item in _feederBlock2(n)),
        _driftItem("FEED.drift", "FEED", "Drift check after the feeders"),
    )


# ---------------------------------------------------------------------------------
#                                      KNOCK
# ---------------------------------------------------------------------------------

def _knockItems() -> tuple[Item, ...]:
    return (
        Item("KNOCK.feederPass", "KNOCK", "Minute hand over a raised feeder block", "number",
             "On the FEED page, run a cycle (c) on feeder n so a block stands raised. On the HANDS page, jog the "
             "minute hand toward the feeder in 1 deg steps. Stop when a 2 mm feeler gauge no longer passes between "
             "the hand underside and the block top. Never let them touch. Type the gap from the feeler gauges. "
             "Lower the piston (e) after the check.",
             "the old app parked the hands before it primed the feeders. The planner must know if a raised block "
             "is in the hand path.",
             "compared with the computed gap_n (section 4.8).",
             samples=_samples("F0", "F1", "F2", "F3"),
             unit="mm", minValue=0, maxValue=100, autoSkip="feederGap", old="new"),
        Item("KNOCK.tower", "KNOCK", "Where knocked blocks land", "text",
             "Stack a 4-block test tower by hand on the inner cells of site n. Drive the minute hand at 1 deg steps "
             "through the tower, as the machine does. Photograph from above. Type the farthest radius a block "
             "reached, the angle spread, and anything a block came to rest on (hand, feeder, pole, hub). Then run "
             "KNOCK.lostSteps for this site before you remove the blocks.",
             "after a sweep the floor near a site holds debris. The validator must treat that area as unknown "
             "until it is cleared.",
             "printed.",
             samples=_samples("B0", "B1", "B2", "B3"), old="new"),
        Item("KNOCK.lostSteps", "KNOCK", "Minute steps lost in a knock", "script",
             "Press Enter after each tower knock. The tool turns the minute hand forward to the next home switch "
             "window, creeps through the 'on' edge and saves its step count.",
             "knocking towers is the job of the minute hand. A hand that skips steps loses real time.",
             "per knock lostSteps (difference to the previous sample). WARN if any is more than 2 times the edge "
             "jitter of the sweep (\"the minute hand skips when it hits a tower\").",
             samples=_samples("after B0", "after B1", "after B2", "after B3"),
             hand="minute", script="edgeCheck", old="new"),
        Item("KNOCK.minCheck", "KNOCK", "Minute hand at 12 after the knocks", "teachHand",
             "Home the minute hand (o). Jog it to the 12 o'clock mark as in HF.minTwelve, finishing forward. "
             "Press Enter.",
             "a hand that slips on its shaft in a knock keeps its step count but points somewhere else.",
             "WARN if it differs from the forward HF.minTwelve sample by more than 0.2 deg.",
             needs=("handsHomed", "handsStopped"), hand="minute", old="new"),
    )


# ---------------------------------------------------------------------------------
#                                      SITE
# ---------------------------------------------------------------------------------

def _siteBlock1(n: int) -> tuple[Item, ...]:
    return (
        Item(f"S{n}.size", "SITE", f"Site {n} surface size", "number",
             "Measure the width of the flat surface across the site, and the height of any lip or backstop above it.",
             "the width bounds the cross offsets of the grid. A lip is an obstacle to the side slide.",
             "site footprint, lip floor.",
             samples=_samples("width across", "lip or backstop height (0 if none)"),
             site=n, unit="mm", minValue=0, maxValue=300, old="M12 (changes, split)"),
        Item(f"S{n}.beside", "SITE", f"Site {n} neighbors", "text",
             "Look at the space within 150 mm on each side of the site (counterclockwise and clockwise). Type what "
             "is there: a feeder, a pole, a wall, nothing.",
             f"a note for the side slide. S{n}.slide gives the numbers.",
             "printed per site.",
             site=n, old="new"),
    )


def _siteEndNominal(point: tuple[float, float, float], alongR: float) -> Nominal:
    r, theta, z = point
    return Nominal(r + alongR, theta, z - 30.0, hover=30.0, userCoords=True)


def _gridLabel(along: float, across: int) -> str:
    return f"along {along}, across {'-0+'[across + 1]}"


def _siteBlock2(n: int) -> tuple[Item, ...]:
    inner, outer = OLD_SITE_LINES[n]
    return (
        Item(f"S{n}.ends", "SITE", f"Site {n} usable ends", "teachArm",
             "Touch the middle of the inner end of the flat build surface (the edge or the marking) with the "
             "pointer. Save. Then do the outer end.",
             "defines the site centerline, its angle and its length. All grid samples are placed from it.",
             "site line in robot and axis polar, length.",
             samples=(
                 Sample("inner end", nominal=_siteEndNominal(inner, -15.0), oppositeOfSample=True),
                 Sample("outer end", nominal=_siteEndNominal(outer, 15.0), oppositeOfSample=True),
             ),
             contact="pointer", site=n, old=f"site{n}.first, site{n}.last (changes)"),
        Item(f"S{n}.grid", "SITE", f"Site {n} surface grid", "teachArm",
             "Press g to go above the sample spot. Jog down. Touch the bare build surface.",
             "3 lines across give both the radial slope and the cross slope. The user expects a small slant, so a "
             "plane fit with its residual proves it. The pointer gives a point contact, so the across samples can "
             "sit near the edges.",
             "site plane, radial and cross slope, height above the dial, place Z of each row.",
             samples=tuple(
                 Sample(_gridLabel(along, across), along=along, across=across, oppositeOfSample=True)
                 for along in GRID_ALONG for across in GRID_ACROSS
             ),
             contact="pointer", site=n, gridFrom=f"S{n}.ends", old=f"site{n}.middle (changes, a grid)"),
    )


def _siteBlock3(n: int) -> tuple[Item, ...]:
    return (
        Item(f"S{n}.place", "SITE", f"Site {n} check place with a block", "teachArm",
             "Take the pointer off (G front, m, y). Pick a block from the nearest feeder (cycle with c, g to "
             "F{k}.pick, magnet on with m, b, rise). Set rotation to place (t). Rest the block on the inner cell, "
             "then on the outer cell. Paper-drag under the block.",
             "proves that the plane plus placePitch predicts the real place Z, and that the outer cell is reachable "
             "with a block.",
             "seat error = sample z - (plane z + placePitch).",
             samples=_samples("inner cell", "outer cell", oppositeOfSample=True),
             contact="block", needs=("rotationPlace",), site=n,
             old=f"site{n}.first, site{n}.last (changes, now a check)"),
        Item(f"S{n}.yaw", "SITE", f"Site {n} block face angle", "number",
             "With the block resting on the inner cell, measure the angle between the block face and the site edge "
             "with a small square or a protractor. Counterclockwise is positive. Note which feeder the block came "
             "from.",
             "a direct check of the yaw that section 4.9 predicts.",
             "compared with the predicted misalignment for that feeder and site.",
             site=n, unit="deg", minValue=-45, maxValue=45, old="new"),
        Item(f"S{n}.slide", "SITE", f"Site {n} side slide room", "teachArm",
             "Hold the block 5 mm above the labeled cell. Use polar jog (p) left or right at this height. Stop when "
             "the head, a tube or the block comes within 10 mm of anything, or after 150 mm of arc. Save. Skip (x) "
             "if no side approach is possible.",
             "the side-slide final approach stays. The validator needs the clear distance at slide height on each "
             "side of each cell. P0 lies about 52 mm to the side of the B1 line, less than one head radius.",
             "slide length per side and cell (section 4.9).",
             samples=_samples("inner cell, from CCW", "inner cell, from CW", "outer cell, from CCW",
                              "outer cell, from CW", oppositeOfSample=True),
             contact="none", needs=("rotationPlace", "holdBlock", "handsStopped"), site=n, old="new"),
    )


def _siteItems() -> tuple[Item, ...]:
    return (
        *(item for n in range(4) for item in _siteBlock1(n)),
        *(item for n in range(4) for item in _siteBlock2(n)),
        _driftItem("SITE.drift", "SITE", "Drift check after the site surfaces"),
        *(item for n in range(4) for item in _siteBlock3(n)),
    )


# ---------------------------------------------------------------------------------
#                                       MAG
# ---------------------------------------------------------------------------------

def _magItems() -> tuple[Item, ...]:
    down: tuple[Need, ...] = ("pistonsDown",)
    return (
        Item("MAG.rotShift", "MAG", "Rotation shift", "number",
             "Hold a block 1 mm above a sheet of paper on the dial. Trace it. Rotate with t. Trace again. Measure "
             "how far the center moved.",
             "adds to the carried-block radius and to the place error.",
             "head circle input, place error.",
             samples=_samples("pick to place", "place to pick"),
             needs=down, unit="mm", minValue=0, maxValue=20, old="M3 (stays, moved, 2 samples)"),
        Item("MAG.rotClear", "MAG", "Rotation clearance", "text",
             "Rotate with a block held. Does any part swing out past the head hexagon? Type what and how far, "
             "or 'none'.",
             "the rewrite rotates while it moves.",
             "printed.",
             needs=down, old="new"),
        Item("MAG.release", "MAG", "Clean release", "yesNo",
             "Place and release a block 10 times on open dial (m). Does it fall free every time, with no sticking?",
             "residual magnetism would leave a block on the head.",
             "warns if n.",
             needs=down, old="new"),
        Item("MAG.onTime", "MAG", "Magnet on time", "number",
             "Film the magnet. Time from the m press to a firm hold.",
             "the pick dwell.",
             "printed.",
             needs=down, unit="s", minValue=0, maxValue=5, old="M15a (stays)"),
        Item("MAG.offTime", "MAG", "Magnet off time", "number",
             "Film the magnet. Time from the m press to the block falling free.",
             "the place dwell.",
             "printed.",
             needs=down, unit="s", minValue=0, maxValue=5, old="M15b (stays)"),
        Item("MAG.rotTime", "MAG", "Rotation time", "number",
             "Film the magnet. Time from the t press until the rotation stops.",
             "the rotation dwell.",
             "printed.",
             samples=_samples("pick to place", "place to pick"),
             needs=down, unit="s", minValue=0, maxValue=5, old="M15c (stays)"),
    )


# ---------------------------------------------------------------------------------
#                                      POLE
# ---------------------------------------------------------------------------------

def _zoneStart(zone: str) -> tuple[float, float, float, bool]:
    if zone == "T90":
        r, theta, z = T90_GUESS
        return r, theta, z, False
    r, theta, z = OLD_POLES[zone]
    return r, theta, z, True


def _zoneTouchSamples(zone: str) -> tuple[Sample, ...]:
    r, theta, z, userCoords = _zoneStart(zone)
    arc = math.degrees(150.0 / r)
    starts = (
        ("outward", r - 150.0, theta),
        ("from counterclockwise", r, theta + arc),
        ("from clockwise", r, theta - arc),
    )
    return tuple(
        Sample(label, nominal=Nominal(startR, startTheta % 360.0, z, hover=40.0, userCoords=userCoords))
        for label, startR, startTheta in starts
    )


def _zoneBlock(zone: str) -> tuple[Item, ...]:
    oldName = "backTower" if zone == "T90" else zone
    return (
        Item(f"{zone}.what", "POLE", "What is there", "text",
             "Look at the zone with a light. Type what is there: tower upright, bracket, frame post, nothing.",
             "nobody knows what the old pole zones are.",
             "printed.",
             zone=zone, old="M10 (stays)"),
        Item(f"{zone}.touch", "POLE", "Zone faces", "teachArm",
             "Press g to go above the start point. Jog down to the old height in free space. Approach the structure "
             "in the labeled direction until the paper drags against the head side. Type which part touched "
             "(hexagon side, hexagon corner, tube) at the note prompt. Skip with x if nothing is there.",
             "the face of each structure in robot XY becomes a fixed obstacle.",
             "face points, nearest face radius (section 4.11).",
             samples=_zoneTouchSamples(zone),
             contact="headEdge", needs=("pistonsDown",), zone=zone,
             old=f"{oldName}.outward and the other approaches (changes, one item with 3 samples)"),
        Item(f"{zone}.top", "POLE", "Zone top height", "number",
             "Measure with a tape from the dial up to the top of the structure. Type 'ceiling' if it reaches the "
             "ceiling.",
             "a short structure can be passed over, a tall one cannot.",
             "obstacle top in robot Z.",
             zone=zone, unit="mm", minValue=0, maxValue=1000, words=("ceiling",), old="M10 (stays)"),
        Item(f"{zone}.rodGap", "POLE", "Rod clearance at the zone", "number",
             f"From the last {zone}.touch sample, rise to the travel height and back down in 20 mm stages (four "
             "jogs at step 3 below Z -1400, two at step 4 above it). At each stage, look at the nearest arm rod. "
             "Type the smallest gap between any rod and the structure.",
             "the six rods (about 1273 mm long) sweep the volume over r 80 to 480. The old pole walls ran out to "
             "r 700, which points to a rod problem, not only a head problem.",
             "compared with the rod model (section 4.11).",
             zone=zone, unit="mm", minValue=0, maxValue=300, old="new"),
    )


def _poleItems() -> tuple[Item, ...]:
    return (
        *(item for zone in ZONES for item in _zoneBlock(zone)),
        Item("ENC.walls", "POLE", "Enclosure walls", "number",
             "Measure with a tape from the hand axis to the nearest wall or frame member in each direction.",
             "outer bound of the map.",
             "nearest wall.",
             samples=_samples(*(f"toward {angle}" for angle in range(0, 360, 45))),
             unit="mm", minValue=300, maxValue=2000, old="M13 (changes, split)"),
        Item("ENC.ceiling", "POLE", "Ceiling height", "number",
             "Measure with a tape from the dial up to the lowest point of the ceiling inside the reach of the head.",
             "upper bound for the head top.",
             "compared with the head top at home (section 4.11).",
             unit="mm", minValue=100, maxValue=2000, old="M13"),
        Item("ENC.inside", "POLE", "Mounted parts", "text",
             "Type every light, camera, cable run or bracket inside the case with its rough position (angle, "
             "radius, height).",
             "more fixed obstacles.",
             "printed.",
             old="M13"),
        Item("ENC.cables", "POLE", "Arm cables", "text",
             "Press g for each of the 4 targets (sample selection with , and .). At each, jog down to DIAL z + 40 "
             "and back up. Watch every cable, hose and drag chain on the arms. Type where any comes within 30 mm "
             "of a part.",
             "cables that move with the arms can snag.",
             "printed.",
             samples=tuple(
                 Sample(f"r 300 at {angle}", nominal=Nominal(300.0, float(angle), None, hover=0.0),
                        oppositeOfSample=True)
                 for angle in ENC_CABLE_ANGLES
             ),
             old="new"),
        _driftItem("POLE.drift", "POLE", "Drift check after the structures"),
    )


# ---------------------------------------------------------------------------------
#                                    TIME, EST
# ---------------------------------------------------------------------------------

def _timeItems() -> tuple[Item, ...]:
    return (
        Item("TIME.bus", "TIME", "Bus command time", "script",
             "Press Enter. The tool times 50 calls each of getRobotStatus, getCurrentPosition_RobotCoords, "
             "getStepperStatus, getCurrentPositionInSteps and readExit. Nothing moves.",
             "sets the loop rate of the rewrite.",
             "printed. Warns if a max is over 20 ms.",
             script="busTiming", old="M14 (stays, now in the tool)"),
        Item("TIME.fastRepeat", "TIME", "Repeatability at production speed", "teachArm",
             "Press Enter. The tool asks for a confirm, then moves 10 times between R0 + 30 mm and r 300 at "
             "theta(R0) + 120 deg at the travel height, at 120 mm/s, with direction reversals. It stops above R0. "
             "Touch R0 and save.",
             "the old app lost steps at 120 mm/s with reversals (the fake placement comment in robotManager.py). "
             "The machine must never lose a step.",
             "drift vs R0 (section 4.2).",
             samples=(_OPPOSITE,), contact="pointer", needs=("pistonsDown", "scriptRan"), script="fastLoop",
             old="new"),
    )


def _estItems() -> tuple[Item, ...]:
    return (
        Item("EST.scope", "EST", "What the E-Stop stops", "yesNo",
             "Start a slow minute hand jog of 30 deg away from the head. Press the E-Stop while it runs. Answer "
             "each question. Release the E-Stop.",
             "the rewrite must know what an E-Stop does to each board.",
             "printed with the snapshots.",
             samples=_samples("head held its position", "hands stopped", "magnet still holds the block",
                              nominal=Nominal(250.0, 15.0, None), oppositeOfSample=True),
             old="new"),
        Item("EST.drop", "EST", "Head drop", "number",
             "Read the ruler: type how far the block bottom fell when the E-Stop was pressed. Type 0 if it did not "
             "move. If the head fell onto the pad, type 'pad'.",
             "bounds the safe hover height over hands and towers.",
             "added to the hover margins. \"pad\" gives a WARN (section 4.8).",
             unit="mm", minValue=0, maxValue=100, words=("pad",), old="new"),
        _driftItem("EST.drift", "EST", "Recovery and final drift check", needs=("freshHome", "pistonsDown"),
                   instruction="Home the arm (h) with the block still on the magnet. Press b twice to EST.scope, "
                   "g to go over the pad, and n twice to come back. Jog down until the block rests on the pad and "
                   "drop it (m). Home both hands (o). Put the pointer on (G front, m, p). Go back to R0 (g) and "
                   "touch it. This proves the tool carries on after an E-Stop.",
                   old="reference.check (stays as the last item)"),
    )


# ---------------------------------------------------------------------------------
#                                     Groups
# ---------------------------------------------------------------------------------

HEAD_RADIUS_PLUS_15 = "the head radius plus 15 mm (about 95 mm)"   # the tool puts the measured number here


def _buildGroups() -> tuple[Group, ...]:
    return (
        Group("SYS", "Computer and robot board", "Sit at the Pi. Nothing moves in this group.", _sysItems()),
        Group("BLK", "Blocks (bench)",
              "Take 20 blocks from the feeders. Use calipers and a ruler. Nothing moves.", _blkItems()),
        Group("HEAD", "Robot head and pointer (bench or arm at home)",
              "Home the arm (h) so the head hangs at the top, or measure on the bench. Use calipers and a ruler.",
              _headItems()),
        Group("KB", "Clock hands by hand",
              "Do not move the hands by hand with the motors on. Use the HANDS page to move them. Ruler and calipers.",
              _kbItems()),
        Group("RF", "Robot frame and reference",
              "Clear the dial. Home the arm with h. Keep your hands out of the case while the arm moves. The hands "
              "are not homed yet: do not move them in this group, and keep the arm above them.", _rfItems()),
        Group("HF", "Hand frame (arm parked at home)",
              "Home the arm (h) and leave it at home. Only the hands move in this group. The minute hand homes at "
              "up to 8000 steps/s. Stand clear.", _hfItems()),
        Group("HR", "Hands in robot coordinates",
              "Both hands must be homed in this session. Put the pointer on (G front, m, p). Raise the arm before a "
              "hand moves. The tool asks before a hand move while the arm is below the hand safe height, and refuses "
              "it while the arm moves.",
              _hrItems()),
        Group("DIAL", "Dial flatness map",
              "Pointer on. Press a for each sample: it points both hands opposite the sample. The tool skips a "
              "sample when its target lies in a keep-out zone (a pole, a tower or a feeder). Skip a sample yourself "
              f"(x) if a hand, a feeder or a site lies within {HEAD_RADIUS_PLUS_15} of the pointer tip.",
              _dialItems()),
        Group("FEED", "Feeders F0 to F3",
              "Load every feeder. Use the FEED page (Tab) to run one feeder at a time. Hand targets for this group: "
              "both hands at the clock angle opposite the feeder. Blocks you lift go onto the open dial. Collect "
              "them by hand at the end of the group, with the arm at home.", _feedItems()),
        Group("KNOCK", "Hands against blocks",
              "Raise the arm to home (h). The minute hand moves near raised and stacked blocks. Stand clear. The "
              "tool computes the gap before a hand passes a feeder.", _knockItems()),
        Group("SITE", "Build sites B0 to B3",
              "Remove every block from the sites. Hand targets for this group: both hands at the clock angle "
              "opposite the site.", _siteItems()),
        Group("MAG", "Magnet and rotation",
              "Lower the pistons (U). Work over open dial at r 250, theta 15. Hold one block.", _magItems()),
        Group("POLE", "Structures and enclosure",
              "Lower the pistons (U). Bare magnet. These items touch structures on purpose. Use step 1 (0.1 mm) "
              "for the last 5 mm. Keep paper between the head and the structure.", _poleItems()),
        Group("TIME", "Timing and speed",
              "Lower the pistons (U). Put the pointer on (G front, m, p). Clear the dial and stand clear: "
              "TIME.fastRepeat moves the arm at 120 mm/s.", _timeItems()),
        Group("EST", "E-Stop and end",
              "Last group. Lower the pistons (U). Put the soft pad on the open dial at r 250, theta 15. Hold a "
              "block. Press a: the minute hand points 180 deg away from the pad. Press g: the arm stops over the "
              "pad at the travel height, with more than 100 mm of free space under the block. Stand an upright "
              "ruler on the pad next to the block and note the height of the block bottom.", _estItems()),
    )


GROUPS: tuple[Group, ...] = _buildGroups()
ITEMS: tuple[Item, ...] = tuple(item for group in GROUPS for item in group.items)
ITEMS_BY_ID: dict[str, Item] = {item.id: item for item in ITEMS}


# ---------------------------------------------------------------------------------
#                                    Worksheet
# ---------------------------------------------------------------------------------

_KIND_NAMES: dict[Kind, str] = {
    "teachArm": "teach-arm", "teachHand": "teach-hand", "number": "number",
    "text": "text", "yesNo": "yes-no", "script": "script",
}

_CONVENTIONS = """\
## Conventions

- Frame: every taught position is in DPi_Robot robot coordinates, in mm. X, Y = 0 is the center of the tower \
triangle. Z grows upward. Home is X 0, Y 0, Z -1203.8.
- Angles: robot angle theta = atan2(y, x) in degrees, counterclockwise when you look down. The towers are at 90 \
(back), 210 (front left) and 330 (front right). 270 is the front middle.
- Heights: every height is in the magnet-face frame. The height of a surface is the robot Z at which the bare \
magnet face touches it.
- Hands: hand steps grow clockwise when you look down. Clock degrees count clockwise from 12 o'clock.
- The pointer: a 30 mm cube like a block, with a cone of about 25 mm on its bottom face and the magnet outline \
drawn on its top face. The magnet holds it like a block. Swap it at the front target (G front).
- Block probe: with --probe block, a plain block stands in for the pointer and the center of its bottom face is \
the tip, so center the block bottom on the mark by eye.
- Contact types: magnet (bare magnet face, paper drag), block (bottom of a held block, paper drag), pointer \
(pointer tip on a mark, paper drag), pointerOver (pointer tip about 1 mm over a mark, XY only), headEdge (side \
of the head against a structure, paper drag), none (nothing touches).
- Held objects: the tool asks what the magnet holds when you turn it on (b block, p pointer, n nothing). Every \
go-to stop height adds how far the held object reaches below the magnet face.
- Units: mm, mm/s, seconds, degrees, motor steps.
- Old values in Objects/constants.py are rough. The tool uses them only as go-to hints and always stops above \
them.

## Before you start

- Stop the museum app. The tool refuses to start while it runs.
- No blocks on the build sites, the feeders loaded, the dial clear.
- A printed pointer, a soft pad (folded cloth, about 20 mm), feeler gauges, calipers, a tape and a ruler.
- Run the tool inside tmux.
"""


def _cell(text: str) -> str:
    return text.replace("|", "\\|")


def _kindCell(item: Item) -> str:
    kind = _KIND_NAMES[item.kind]
    if item.kind != "number":
        return kind
    unit = f"{item.unit}, " if item.unit else ""
    return f"{kind} ({unit}{item.minValue:g} to {item.maxValue:g})"


def _samplesCell(item: Item) -> str:
    labels = [sample.label for sample in item.samples if sample.label]
    if not labels:
        return str(item.repeats)
    return f"{item.repeats}: " + " / ".join(labels)


def _itemRow(item: Item) -> str:
    value = "(tool)" if item.kind in ("teachArm", "teachHand", "script") else ""
    cells = (item.id, item.title, _kindCell(item), _samplesCell(item), item.instruction, value)
    return "| " + " | ".join(_cell(cell) for cell in cells) + " |"


def worksheetMarkdown() -> str:
    lines = [
        "# ClockNBlock measurement worksheet",
        "",
        "Generated by uv run -m oneTimeSetup.teach --worksheet from oneTimeSetup/teachPoints.py. "
        "Do not edit by hand.",
        "",
        _CONVENTIONS,
    ]
    for group in GROUPS:
        lines += [
            f"## {group.id}: {group.title}",
            "",
            group.setup,
            "",
            "| ID | What | Kind | Samples | How | Value |",
            "|---|---|---|---|---|---|",
            *(_itemRow(item) for item in group.items),
            "",
        ]
    text = "\n".join(line.rstrip() for line in "\n".join(lines).split("\n"))
    return text.rstrip("\n") + "\n"
