#      ******************************************************************
#      *                                                                *
#      *      Survey ClockNBlock from the keyboard over SSH             *
#      *                                                                *
#      *            Arnav Wadhwa                     12/15/2026         *
#      *                                                                *
#      ******************************************************************
#
# Run from the repository root, inside tmux (tmux new -s teach):
#     uv run -m oneTimeSetup.teach                     the real boards
#     uv run -m oneTimeSetup.teach --sim               the dpeaDPi simulators
#     uv run -m oneTimeSetup.teach --worksheet         write docs/measurementWorksheet.md
#     uv run -m oneTimeSetup.teach --report            print the report of the data file
#     uv run -m oneTimeSetup.teach --configure-robot   write LinearDeltaRobotSetup into the robot board
#
# TeachSession (teachSession.py) holds the state and makes every board call. TeachScreen draws it and maps
# keys to session methods. Prompts and overlays are modal states of the screen, never blocking reads.
#

import argparse
import curses
import signal
import subprocess
import sys
import textwrap
import time
import traceback
from collections.abc import Callable, Sequence
from pathlib import Path
from typing import IO, cast

from dpeaDPi import (
    ClockNBlockDriver,
    DPiCommunicationError,
    HomingState,
    RobotDriver,
    SolenoidDriver,
    StepperDriver,
)
from dpeaDPi.simulation import (
    HomeSwitchWindow,
    SimState,
    SimulatedDPiClockNBlock,
    SimulatedDPiRobot,
    SimulatedDPiSolenoid,
    SimulatedDPiStepper,
    WallClock,
)

from oneTimeSetup import LinearDeltaRobotSetup as deltaSetup
from oneTimeSetup import teachReport
from oneTimeSetup.teachPoints import (
    GROUPS,
    HEAD_RADIUS_PLUS_15,
    ITEMS,
    ITEMS_BY_ID,
    OLD_FEEDER_PICKS,
    Item,
    worksheetMarkdown,
)
from oneTimeSetup.teachSession import (
    ARM_JOG_STEPS,
    BOARDS,
    FEEDER_SOLENOIDS,
    HAND_JOG_DEGREES,
    HANDS,
    LockError,
    Limits,
    TeachFileError,
    TeachSession,
    acquireLock,
    fromPolar,
    loadTeachFile,
    releaseLock,
    toPolar,
    travelZRefusal,
)

POINTS_PATH = Path(__file__).with_name("teachPoints.json")
SIM_POINTS_PATH = Path(__file__).with_name("teachPoints.sim.json")
WORKSHEET_PATH = Path(__file__).resolve().parent.parent / "docs" / "measurementWorksheet.md"

MIN_ROWS, MIN_COLUMNS = 23, 80
LOOP_TIMEOUT_MS = 50
INTERRUPT_GAP = 2.0       # s, a second Ctrl-C within this time quits
TEXT_LIMIT = 300

KEY_ENTER = (10, 13, curses.KEY_ENTER)
KEY_BACKSPACE = (8, 127, curses.KEY_BACKSPACE)
KEY_ESCAPE = 27
KEY_CTRL_C = 3

STATE_WORDS = {
    "NOT_READY": "not ready", "MOTORS_DISABLED": "motors off", "NOT_HOMED": "not homed", "HOMING": "homing",
    "STOPPED": "stopped", "PREPARING_TO_MOVE": "starting", "MOVING": "moving", "E_STOPPED_PRESSED": "E-STOP",
}
KIND_WORDS = {"teachArm": "teach-arm", "teachHand": "teach-hand", "number": "number", "text": "text",
              "yesNo": "yes-no", "script": "script"}
ACTION_WORDS = {"hand home": "homing", "hand sweep": "sweep", "edge check": "edge check"}
BLOCK_PROBE_LINE = "Block probe: center the block bottom on the mark by eye."

PAGE_KEYS = {
    "ARM": "arrows jog  w/s Z  1-5 step  p xy/polar  h home  g go above target  G go to",
    "HANDS": "up/down hand  left/right jog  1-5 size  d deg/steps  o home  g angle  a targets",
    "FEED": "0-3 feeder  s side  e up  c cycle  l arrow  U ups down  (E A B X sensors)",
}
PAGE_ONLY_KEYS = {"a": "HANDS", "o": "HANDS", "d": "HANDS", "c": "FEED", "e": "FEED", "l": "FEED", "U": "FEED",
                  "G": "ARM", "h": "ARM", "w": "ARM", "p": "ARM"}
COMMON_KEYS = "Enter item  x skip  n/b item  Tab page  m magnet  ? keys  q quit  space STOP"
LIST_KEYS = ("up/down move  PgUp/PgDn page  Enter go to the item  Esc back", "Tab page  ? help  space STOP  q quit")

HELP_LINES = (
    "Every page (no prompt open):",
    "  Tab, Shift-Tab   next, previous page (ARM, HANDS, FEED, LIST)",
    "  n, b             next, previous item          >, <   next, previous group",
    "  , .              previous, next sample of the item",
    "  Enter            do the item: save, type a value, answer, or start the script",
    "  x, X             skip the sample, skip the whole item (asks for a reason)",
    "  u                delete the last saved sample of the item",
    "  m                magnet on (asks what it holds) or off",
    "  t                rotation pick or place",
    "  !                all feeder pistons off, then offers the magnet",
    "  space, Ctrl-C    STOP every action and both hands. Ctrl-C twice in 2 s quits",
    "  r                retry after a lost contact",
    "  ? i v            this help, the full instruction, the saved samples",
    "  q                quit",
    "  E                simulator only: press or release the E-Stop",
    "",
    "ARM page:",
    "  arrows           xy: right +X, left -X, up +Y, down -Y",
    "                   polar: up r+, down r-, left turns CCW, right turns CW",
    "  w, s             Z up, Z down",
    "  1 to 5           step 0.1, 1, 5, 10, 50 mm",
    "  p                xy or polar jog",
    "  h                home the arm",
    "  g                go above the target of the sample (asks first)",
    "  G                go to a typed target: x y z, p r theta z, ITEM.ID#k or front",
    "",
    "HANDS page:",
    "  up, down         select the hand",
    "  right, left      jog forward (clockwise), backward",
    "  1 to 5           jog size: 0.1, 1, 5, 30, 90 deg, or 1 to 10000 steps",
    "  d                jog unit degrees or steps",
    "  o                home the selected hand",
    "  g                go to a typed angle: clock degrees, or h<deg> from home",
    "  a                move both hands to the hand targets of the sample",
    "",
    "FEED page:",
    "  0 to 3           select the feeder",
    "  s, e             side piston, up piston of the feeder on or off",
    "  c                run one feeder cycle",
    "  l                arrow light on or off",
    "  U                all 4 up pistons down",
    "  Sensors: E entrance, A Feed_1, B Feed_2, X Exit. * marks a running cycle.",
    "",
    "LIST page: up and down move, Enter goes to the item, Esc goes back.",
    "Prompts: y or n answers, Esc cancels, Enter saves a typed value.",
)


# ---------------------------------------------------------------------------------
#                                 Simulated boards
# ---------------------------------------------------------------------------------

def createSimulatedBoards() -> tuple[SimState, SimulatedDPiRobot, SimulatedDPiStepper, SimulatedDPiSolenoid,
                                     list[SimulatedDPiClockNBlock]]:
    state = SimState(clock=WallClock())

    # The real board keeps this configuration in its EEPROM
    robot = SimulatedDPiRobot(state, boardNumber=0)
    deltaSetup.configureRobot(cast(RobotDriver, robot))

    # Each hand's home sensor reads across 1/40 of a turn, at 1/3 of the turn
    stepper = SimulatedDPiStepper(state, boardNumber=0)
    for hand in HANDS:
        start = hand.defaultStepsPerRevolution // 3
        stepper.controls.set_home_switch_window(hand.pin, HomeSwitchWindow(
            start=start, end=start + hand.defaultStepsPerRevolution // 40,
            period=hand.defaultStepsPerRevolution))

    solenoid = SimulatedDPiSolenoid(state, boardNumber=0)
    feeders = [SimulatedDPiClockNBlock(state, boardNumber=n) for n in range(4)]
    for feeder in feeders:
        feeder.controls.set_entrance(True)
        feeder.controls.set_feed_1(True)
    return state, robot, stepper, solenoid, feeders


def stepSimulatedFeeders(solenoid: SimulatedDPiSolenoid, feeders: Sequence[SimulatedDPiClockNBlock],
                         session: TeachSession | None = None) -> None:
    """
    the simulators do not move blocks, so this moves the sensors as a block would. Sim mode only, once per loop.
    With a session, a block held by the magnet above the old pick of a feeder leaves its pocket
    """
    states = solenoid.driver_states
    for n, feeder in enumerate(feeders):
        side, up = FEEDER_SOLENOIDS[n]
        if states[side] and feeder.feed_1 and not feeder.feed_2:
            feeder.controls.set_feed_2(True)
        if states[up] and feeder.feed_2:
            feeder.controls.set_feed_2(False)
            feeder.controls.set_exit(True)
        if feeder.exit_sensor and (not states[up] or (session is not None and liftedFrom(session, n))):
            feeder.controls.set_exit(False)


def liftedFrom(session: TeachSession, n: int) -> bool:
    position = session.position
    if position is None or not session.magnetOn or session.held != "block":
        return False
    x, y, z = session.oldToRobot(*OLD_FEEDER_PICKS[n])
    return abs(position.x - x) < 5.0 and abs(position.y - y) < 5.0 and z is not None and position.z > z + 20.0


# ---------------------------------------------------------------------------------
#                                    The screen
# ---------------------------------------------------------------------------------

class TeachScreen:
    """
    draws the session and maps keys to its methods. The loop runs getch (50 ms timeout), then session.tick,
    then draw, in every state. The modal states are a question of the session, an overlay, the LIST page and
    the too-small screen
    """

    def __init__(self, session: TeachSession, beforeTick: Callable[[], None] | None = None,
                 flushInput: Callable[[], None] | None = None, beep: Callable[[], None] | None = None):
        self.session = session
        self.beforeTick = beforeTick
        self.flushInput = flushInput
        self.beepSound = beep
        self.screen: "curses.window | None" = None

        self.overlay: str | None = None
        self.overlayTop = 0
        self.listCursor = session.itemIndex
        self.listTop = 0
        self.listReturnPage = "ARM"
        self.inputBuffer = ""
        self.flushedQuestion: object | None = None
        self.shownQuestion: object | None = None
        self.enterBlockSeen = session.enterBlockedUntil
        self.lastGroup: str | None = None
        self.signals: list[tuple[int, float]] = []
        self.lastInterrupt = -INTERRUPT_GAP
        self.forceQuit = False
        self.tooSmall = False

    # ---------------------------------------------------------------------------------
    #                                      The loop
    # ---------------------------------------------------------------------------------

    def run(self, screen: "curses.window") -> None:
        self.attach(screen)
        while not self.finished:
            self.loopOnce()

    def attach(self, screen: "curses.window") -> None:
        self.screen = screen
        for setup in (lambda: curses.curs_set(0), lambda: curses.set_escdelay(25)):
            try:
                setup()
            except curses.error:
                pass
        if self.flushInput is None:
            self.flushInput = curses.flushinp
        if self.beepSound is None:
            self.beepSound = curses.beep
        screen.keypad(True)
        screen.timeout(LOOP_TIMEOUT_MS)
        self.draw()

    @property
    def finished(self) -> bool:
        return self.forceQuit or self.session.quitRequested

    def loopOnce(self) -> None:
        key = self.screen.getch()
        self.handleSignals()
        if key != -1 and not self.finished:
            self.handleKey(key)
        self.afterChange()
        if self.beforeTick is not None:
            self.beforeTick()
        self.session.tick()
        self.afterChange()
        self.draw()

    def onSignal(self, signum: int, _frame: object) -> None:
        """the SIGINT, SIGHUP, SIGTERM and SIGQUIT handler: it only records the signal, the loop acts on it"""
        self.signals.append((signum, time.monotonic()))

    def handleSignals(self) -> None:
        while self.signals:
            signum, at = self.signals.pop(0)
            if signum == signal.SIGINT and at - self.lastInterrupt > INTERRUPT_GAP:
                self.lastInterrupt = at
                self.stop(closePrompt=True)
                continue
            self.session.stop()
            self.forceQuit = True

    def afterChange(self) -> None:
        """flush the input before a new question is drawn, and after an automatic move to the next item"""
        session = self.session
        if session.question is None:
            self.flushedQuestion = None
        elif session.question is not self.flushedQuestion:
            self.flushedQuestion = session.question
            self.inputBuffer = ""
            self.flush()
        if session.enterBlockedUntil != self.enterBlockSeen:
            self.enterBlockSeen = session.enterBlockedUntil
            self.flush()
        group = session.currentItem.group
        if group != self.lastGroup:
            self.lastGroup = group
            setup = next(g for g in GROUPS if g.id == group)
            text = setup.setup.replace(HEAD_RADIUS_PLUS_15, f"{session.headRadius() + 15:.0f} mm")
            session.addLog(f"Group {setup.id}, {setup.title}. {text}")

    def flush(self) -> None:
        if self.flushInput is not None:
            self.flushInput()

    def beep(self) -> None:
        if self.beepSound is not None:
            try:
                self.beepSound()
            except curses.error:
                pass

    # ---------------------------------------------------------------------------------
    #                                       Keys
    # ---------------------------------------------------------------------------------

    def handleKey(self, key: int) -> None:
        session = self.session
        if key == curses.KEY_RESIZE:
            return
        if key == KEY_CTRL_C:
            self.stop(closePrompt=True)
            return
        if session.question is not None:
            self.questionKey(key)
            return
        if key == ord(" "):
            self.stop(closePrompt=True)
            return
        if key == ord("E"):
            self.result(session.toggleSimEStop())
            return
        if self.tooSmall:
            if key == ord("q"):
                self.result(session.requestQuit())
            return
        if self.overlay is not None:
            self.overlayKey(key)
            return
        if session.page == "LIST" and self.listKey(key):
            return
        if self.globalKey(key):
            return
        page = PAGE_ONLY_KEYS.get(chr(key)) if 0 <= key < 256 else None
        if page is not None and page != session.page:
            session.addLog(f"{chr(key)} works on the {page} page. Press Tab.")
            self.beep()
            self.flush()
            return
        if session.page == "ARM":
            self.armKey(key)
        elif session.page == "HANDS":
            self.handKey(key)
        elif session.page == "FEED":
            self.feedKey(key)

    def result(self, result: object) -> None:
        """beep on a refusal that says why, and drop the keys typed after the refused key"""
        if getattr(result, "ok", True) is False and getattr(result, "message", ""):
            self.beep()
            self.flush()

    def stop(self, closePrompt: bool) -> None:
        """STOP in every state: in an overlay STOP then close, in a y/n confirm STOP then answer n"""
        session = self.session
        session.stop()
        self.overlay = None
        if closePrompt and session.question is not None:
            session.cancelQuestion()
            self.inputBuffer = ""

    def questionKey(self, key: int) -> None:
        session = self.session
        question = session.question
        if question is not self.shownQuestion:
            if key == ord(" "):
                self.stop(closePrompt=True)
            return
        if question.kind in ("number", "text", "note"):
            self.typedKey(key)
            return
        if key == ord(" "):
            self.stop(closePrompt=True)
        elif key == KEY_ESCAPE:
            self.result(session.cancelQuestion())
        elif key == ord("E"):
            self.result(session.toggleSimEStop())
        elif question.kind == "yesNo" and key in (ord("y"), ord("Y"), ord("n"), ord("N")):
            self.result(session.answer(key in (ord("y"), ord("Y"))))
        elif question.kind == "held" and 0 <= key < 256 and chr(key) in question.choices:
            self.result(session.answer(chr(key)))

    def typedKey(self, key: int) -> None:
        session = self.session
        if key == KEY_ESCAPE:
            session.cancelQuestion()
            self.inputBuffer = ""
        elif key in KEY_ENTER:
            text, self.inputBuffer = self.inputBuffer, ""
            self.result(session.answer(text))
        elif key in KEY_BACKSPACE:
            self.inputBuffer = self.inputBuffer[:-1]
        elif 32 <= key < 127 and len(self.inputBuffer) < TEXT_LIMIT:
            self.inputBuffer += chr(key)

    def overlayKey(self, key: int) -> None:
        if key == KEY_ESCAPE or (0 <= key < 256 and chr(key) == self.overlay):
            self.overlay = None
        elif key in (curses.KEY_DOWN, ord("j")):
            self.overlayTop += 1
        elif key in (curses.KEY_UP, ord("k")):
            self.overlayTop = max(0, self.overlayTop - 1)
        elif key == curses.KEY_NPAGE:
            self.overlayTop += 10
        elif key == curses.KEY_PPAGE:
            self.overlayTop = max(0, self.overlayTop - 10)

    def listKey(self, key: int) -> bool:
        session = self.session
        moves = {curses.KEY_UP: -1, curses.KEY_DOWN: 1, curses.KEY_PPAGE: -15, curses.KEY_NPAGE: 15,
                 curses.KEY_HOME: -len(ITEMS), curses.KEY_END: len(ITEMS)}
        if key in moves:
            self.listCursor = max(0, min(len(ITEMS) - 1, self.listCursor + moves[key]))
        elif key in KEY_ENTER:
            session.page = self.listReturnPage
            self.result(session.jumpTo(ITEMS[self.listCursor].id))
        elif key == KEY_ESCAPE:
            session.page = self.listReturnPage
        elif key in (ord("\t"), curses.KEY_BTAB, ord("q"), ord("?")):
            return False
        return True

    def globalKey(self, key: int) -> bool:
        session = self.session
        if key in (ord("\t"), curses.KEY_BTAB):
            before = session.page
            session.nextPage() if key == ord("\t") else session.previousPage()
            if session.page == "LIST":
                self.listReturnPage = before
                self.listCursor = session.itemIndex
            return True
        if key in (ord("?"), ord("i"), ord("v")):
            self.overlay, self.overlayTop = chr(key), 0
            return True
        if key in KEY_ENTER:
            self.result(session.enter())
            return True
        actions: dict[int, Callable[[], object]] = {
            ord("n"): session.nextItem, ord("b"): session.previousItem,
            ord(">"): session.nextGroup, ord("<"): session.previousGroup,
            ord("."): session.nextSample, ord(","): session.previousSample,
            ord("x"): session.skipSample, ord("X"): session.skipItem, ord("u"): session.deleteLastSample,
            ord("m"): session.magnetKey, ord("t"): session.rotationKey, ord("!"): session.allPistonsOff,
            ord("r"): session.retry, ord("q"): session.requestQuit,
        }
        if key in actions:
            self.result(actions[key]())
            return True
        return False

    def armKey(self, key: int) -> None:
        session = self.session
        jogs = {
            curses.KEY_RIGHT: (1, 0, 0), curses.KEY_LEFT: (-1, 0, 0),
            curses.KEY_UP: (0, 1, 0), curses.KEY_DOWN: (0, -1, 0),
            ord("w"): (0, 0, 1), ord("s"): (0, 0, -1),
        }
        if key in jogs:
            self.result(session.jogArm(*jogs[key]))
            self.flush()
        elif ord("1") <= key < ord("1") + len(ARM_JOG_STEPS):
            session.setArmStep(key - ord("1"))
        elif key == ord("p"):
            session.togglePolar()
        elif key == ord("h"):
            self.result(session.homeArm())
        elif key == ord("g"):
            self.result(session.goToCurrent())
        elif key == ord("G"):
            self.result(session.promptGoTo())

    def handKey(self, key: int) -> None:
        session = self.session
        if key in (curses.KEY_UP, curses.KEY_DOWN):
            session.selectHand(-1 if key == curses.KEY_UP else 1)
        elif key in (curses.KEY_RIGHT, curses.KEY_LEFT):
            self.result(session.jogHand(1 if key == curses.KEY_RIGHT else -1))
            self.flush()
        elif ord("1") <= key < ord("1") + len(HAND_JOG_DEGREES):
            session.setHandStep(key - ord("1"))
        elif key == ord("d"):
            session.toggleHandUnit()
        elif key == ord("o"):
            self.result(session.homeHand())
        elif key == ord("g"):
            self.result(session.promptHandAngle())
        elif key == ord("a"):
            self.result(session.moveHandsToTargets())

    def feedKey(self, key: int) -> None:
        session = self.session
        actions: dict[int, Callable[[], object]] = {
            ord("s"): session.toggleSide, ord("e"): session.toggleUp, ord("c"): session.runFeederCycle,
            ord("l"): session.toggleArrow, ord("U"): session.allUpPistonsDown,
        }
        if ord("0") <= key <= ord("3"):
            session.selectFeeder(key - ord("0"))
        elif key in actions:
            self.result(actions[key]())

    # ---------------------------------------------------------------------------------
    #                                       Draw
    # ---------------------------------------------------------------------------------

    def put(self, row: int, column: int, text: str, attribute: int = 0) -> None:
        height, width = self.screen.getmaxyx()
        if 0 <= row < height and column < width - 1:
            try:
                self.screen.addnstr(row, column, text, width - 1 - column, attribute)
            except curses.error:
                pass

    def draw(self) -> None:
        screen = self.screen
        session = self.session
        screen.erase()
        height, width = screen.getmaxyx()
        self.tooSmall = height < MIN_ROWS or width < MIN_COLUMNS
        if self.tooSmall:
            self.drawTooSmall()
        elif self.overlay is not None and session.question is None:
            self.drawHeader()
            self.drawOverlay(height, width)
        elif session.page == "LIST" and session.question is None:
            self.drawHeader()
            self.drawList(height, width)
        else:
            self.drawHeader()
            self.drawStatus(width)
            self.drawPanel(width)
            self.drawItem(width)
            self.drawLower(height, width)
        self.shownQuestion = session.question
        screen.refresh()

    def drawTooSmall(self) -> None:
        session = self.session
        self.put(0, 0, f"Terminal too small: need {MIN_COLUMNS} x {MIN_ROWS}", curses.A_REVERSE)
        self.put(1, 0, "space STOP  q quit")
        if session.question is not None:
            self.put(2, 0, session.question.text, curses.A_REVERSE)
        banner = self.bannerText(self.screen.getmaxyx()[1] - 1)
        if banner:
            self.put(3, 0, banner, curses.A_BOLD)

    def drawHeader(self) -> None:
        session = self.session
        pages = " ".join(f"[{page}]" if page == session.page else page for page in ("ARM", "HANDS", "FEED", "LIST"))
        sim = "SIM" if session.simulated else "   "
        probe = "  probe block" if session.probe == "block" else ""
        self.put(0, 0, f"ClockNBlock teach  {pages}   {sim}   {session.dataPath.name}{probe}", curses.A_BOLD)
        banner = self.bannerText(self.screen.getmaxyx()[1] - 1)
        if banner:
            self.put(1, 0, banner.ljust(MIN_COLUMNS - 1), curses.A_REVERSE)

    def bannerText(self, width: int) -> str:
        """the banner of the session, in a short form when it does not fit. The log holds the long form"""
        session = self.session
        banner = session.banner()
        if len(banner) <= width:
            return banner
        if session.estopActive:
            return "E-STOP pressed. Release it, then press h (arm) and o (each hand)."
        board = next((board for board in BOARDS if session.faults.get(board) == banner), None)
        if board is not None:
            return f"LOST CONTACT {board}: check the cable and power. r retry, ! pistons off, q quit"
        return self.cut(banner, width, " ...")

    def drawStatus(self, width: int) -> None:
        session = self.session
        state = STATE_WORDS.get(session.robotStateName(), session.robotStateName())
        position = session.position
        if position is None:
            self.put(2, 0, f"Arm   {state:<10} position unknown")
        else:
            r, theta = toPolar(position)
            text = (f"Arm  {state:<10} x {position.x:7.1f} y {position.y:7.1f} z {position.z:7.1f}"
                    f"  r {r:5.1f} th {theta:5.1f}")
            self.put(2, 0, text)
            age = session.positionAge()
            if age is not None and age > 1.0:
                self.put(2, len(text) + 2, f"(stale {age:.0f} s)", curses.A_REVERSE)

        step, speed = ARM_JOG_STEPS[session.armStepIndex]
        mode = "polar" if session.polarJog else "xy"
        zone = ""
        ceiling = "-"
        if position is not None:
            zone = "low zone" if position.z < session.limits.lowZoneZ else \
                "below travel" if position.z < session.effectiveTravelZ else ""
            ceilingZ = deltaSetup.ceilingZ(position.x, position.y)
            ceiling = "-" if ceilingZ is None else f"{ceilingZ:.1f}"
        heights = f"travel {session.effectiveTravelZ:.1f}  handSafe {session.handSafeZ + session.heldDrop:.1f}  " \
                  f"ceil {ceiling}"
        jog = f"Jog {step:g} mm @ {speed:g} mm/s {mode}"
        line = "  ".join(part for part in (jog, zone, heights) if part)
        if len(line) > width - 1:
            line = "  ".join(part for part in (f"Jog {step:g} mm {mode}", zone, heights) if part)
        self.put(3, 0, line)

        unknown = session.unknownOutputs
        if "magnet" in unknown:
            magnet = "Mag ?"
        else:
            magnet = f"Mag ON {session.held}" if session.magnetOn else "Mag OFF"
        magnet = magnet.ljust(15)
        rotation = "?" if "rotation" in unknown else ("place" if session.rotationPlace else "pick")
        pistons = "  ".join(
            f"F{n} {self.flag(session.side[n], f'side{n}' in unknown, 'S')}"
            f"{self.flag(session.up[n], f'up{n}' in unknown, 'U')}" for n in range(4))
        self.put(4, 0, f"{magnet}rot {rotation:<5}  pistons {pistons}   (S side, U up)")

        for row, hand in zip((5, 6), HANDS):
            self.drawHand(row, hand)

    @staticmethod
    def flag(on: bool, unknown: bool, letter: str) -> str:
        return "?" if unknown else (letter if on else "-")

    def drawHand(self, row: int, hand) -> None:
        session = self.session
        name = hand.name
        mark = ">" if session.page == "HANDS" and session.selectedHand is hand else " "
        sensor = {True: "ON", False: "off", None: "?"}[session.handAtHome[name]]
        action = session.handActions.get(name)
        moving = ACTION_WORDS.get(action.name, "moving") if action is not None else \
            ("" if session.handStopped[name] else "moving")
        homing = session.homingState[name]
        head = f"{mark}{name:<6} {session.handSteps[name]:>9} st "
        if session.homedThisSession[name]:
            fromHome = session.degreesFromHome(name)
            clock = session.clockDegrees(name)
            clockText = "-" if clock is None else f"{clock:.2f}"
            self.put(row, 0, f"{head}{fromHome:6.2f} from home  clock {clockText:>6}  {homing.name}  "
                             f"sensor {sensor:<3} {moving}")
            return
        warning = {HomingState.HOMING: "HOMING: angle unknown",
                   HomingState.HOME_ERROR: "HOME_ERROR: home it again with o"}.get(
            homing, "not homed this session: angle unknown")
        self.put(row, 0, head)
        self.put(row, len(head), warning, curses.A_REVERSE)
        self.put(row, len(head) + len(warning) + 2, f"sensor {sensor:<3} {moving}")

    def drawPanel(self, width: int) -> None:
        session = self.session
        if session.page == "ARM":
            self.put(7, 0, f"target: {self.targetText(width)}")
            action = session.armAction
            if action is None:
                self.put(8, 0, "goto: idle")
            else:
                segment = action.segments[min(action.index, len(action.segments) - 1)] if action.segments else None
                leg = f" leg {segment.leg}" if segment is not None else ""
                stopping = "  stops after this segment" if action.canceled else ""
                self.put(8, 0, f"goto: {action.label}, {action.legText}{leg}{stopping}")
        elif session.page == "HANDS":
            hand = session.selectedHand
            steps, clamped = session.handJogSteps(hand)
            revolution, source = session.stepsPerRevolution(hand.name)
            size = f"{HAND_JOG_DEGREES[session.handStepIndex]:g} deg = {steps} st" if session.handUnitDegrees \
                else f"{steps} st"
            clampText = " (quarter turn max)" if clamped else ""
            unit = "deg" if session.handUnitDegrees else "steps"
            self.put(7, 0, f"jog {size} ({hand.name}){clampText}   unit {unit}   steps/rev {revolution:.0f} ({source})")
            edges = [edge for edge in session.edgeLog if edge["hand"] == hand.name][-2:]
            edgeText = ",  ".join(f"{edge['kind']} {edge['before']} to {edge['after']}" for edge in edges)
            self.put(8, 0, f"edges: {edgeText or 'none yet'}")
        elif session.page == "FEED":
            top, bottom = "", ""
            for n in range(4):
                mark = ">" if n == session.selectedFeeder else " "
                sensors = session.feederSensors[n]
                values = "".join(f" {letter}{int(sensors[name])}" for letter, name in
                                 (("E", "entrance"), ("A", "feed1"), ("B", "feed2"), ("X", "exit")))
                cycle = " *" if n in session.feederActions else ""
                top += f"{mark}F{n}{values}{cycle}".ljust(19)
                unknown = session.unknownOutputs
                up = "?" if f"up{n}" in unknown else ("ON" if session.up[n] else "--")
                side = "?" if f"side{n}" in unknown else ("ON" if session.side[n] else "--")
                bottom += f"   up {up:<2} side {side:<2}".ljust(19)
            self.put(7, 0, top)
            self.put(8, 0, bottom)

    def targetText(self, width: int = MIN_COLUMNS) -> str:
        """the target line without the 'target: ' head. The label is cut first, then x and y"""
        session = self.session
        target = session.nominalTarget(session.currentItem, session.sampleIndex)
        if isinstance(target, str):
            return target
        label, x, y, z, hover, offset = target
        label = label.removeprefix(session.currentItem.id).strip() or "nominal"
        r, theta = toPolar((x, y))
        height = "travel height" if z is None else f"z {z:.1f} +{hover:g}"
        xy = f"x {round(x, 1) + 0.0:.1f} y {round(y, 1) + 0.0:.1f} "
        room = width - 1 - len("target: ")
        tail = f"{height}  r {r:.1f} th {theta:.1f}"
        if len(f"{label}  {xy}{tail}") > room:
            label = label[:max(0, room - len(xy) - len(tail) - 2)].rstrip()
        if len(f"{label}  {xy}{tail}") > room:
            xy = ""
        return f"{label}  {xy}{tail}"

    def drawItem(self, width: int) -> None:
        session = self.session
        item = session.currentItem
        index = session.sampleIndex
        label = session.sampleLabel(item, index)
        sample = f"sample {index + 1}/{item.repeats}" + (f" {label}" if label else "")
        status = session.itemStatus(item)
        status = f"  [{status}]" if status else ""
        head = f"Item {session.itemIndex + 1}/{len(ITEMS)} {item.id}  {item.title}  {KIND_WORDS[item.kind]}  {sample}"
        if len(head + status) > width - 1:
            head = f"Item {session.itemIndex + 1}/{len(ITEMS)} {item.id}  {KIND_WORDS[item.kind]}  {sample}"
        self.put(9, 0, head + status, curses.A_BOLD)

        lines = textwrap.wrap(self.instruction(item), width - 1)
        if len(lines) > 4:
            more = " ... (i for more)"
            lines = lines[:3] + [lines[3][:width - 1 - len(more)].rstrip() + more]
        for row, line in enumerate(lines, start=10):
            self.put(row, 0, line)
        check = self.checkText(item)
        why = textwrap.wrap(f"why: {item.why}", width - 1)
        if check or len(why) == 1:
            self.put(14, 0, self.cut(f"why: {item.why}", width - 1, " ..."), curses.A_DIM)
        else:
            self.put(14, 0, why[0], curses.A_DIM)
            self.put(15, 0, self.cut(" ".join(why[1:]), width - 1, " ..."), curses.A_DIM)
        if check:
            self.put(15, 0, check, curses.A_BOLD if check.startswith("CHECK") else 0)

    def instruction(self, item: Item) -> str:
        contacts = {item.contact, *(sample.contact for sample in item.samples)}
        probeLine = BLOCK_PROBE_LINE + " " if self.session.probe == "block" and \
            contacts & {"pointer", "pointerOver"} else ""
        return probeLine + item.instruction

    def checkText(self, item: Item) -> str:
        quick = self.session.quickLine
        if quick.startswith("CHECK"):
            return quick
        return f"check: {quick}" if quick else ""

    @staticmethod
    def cut(text: str, width: int, tail: str) -> str:
        return text if len(text) <= width else text[:width - len(tail)].rstrip() + tail

    def drawLower(self, height: int, width: int) -> None:
        """the log or the open question, then the two key lines"""
        session = self.session
        bottom = height - 2
        question = session.question
        if question is not None:
            self.drawQuestion(16, bottom, width)
            keys = self.questionKeys()
        else:
            busy = session.busy()
            self.put(16, 0, "Log" + (f"   busy: {', '.join(busy)}" if busy else ""), curses.A_BOLD)
            rows: list[str] = []
            for entry in session.log:
                rows += textwrap.wrap(entry, width - 1, subsequent_indent="         ") or [""]
            for row, line in enumerate(rows[-(bottom - 17):], start=17):
                self.put(row, 0, line)
            keys = (PAGE_KEYS[session.page], COMMON_KEYS)
        for row, line in zip((bottom, bottom + 1), keys):
            self.put(row, 0, line, curses.A_DIM)

    def drawQuestion(self, top: int, bottom: int, width: int) -> None:
        question = self.session.question
        typed = question.kind in ("number", "text", "note")
        text = question.text
        if self.session.currentItem.id == "SYS.lcd" and typed and question.text.startswith("SYS.lcd"):
            text += " Expected: " + ", ".join(lcdExpected())
        lines = textwrap.wrap(text, width - 1)
        room = bottom - top - (1 if typed else 0)
        if len(lines) > room:
            lines = lines[:room - 1] + [self.cut(" ".join(lines[room - 1:]), width - 1, " ...")]
        for row, line in enumerate(lines, start=top):
            self.put(row, 0, line.ljust(width - 1), curses.A_REVERSE)
        if typed:
            visible = (self.inputBuffer + "_")[-(width - 3):]
            self.put(top + len(lines), 0, "> " + visible, curses.A_BOLD)

    def questionKeys(self) -> tuple[str, str]:
        question = self.session.question
        if question.kind == "yesNo":
            return "y yes   n no   Esc cancels", "space or Ctrl-C: STOP and answer n"
        if question.kind == "held":
            choices = "   ".join({"b": "b block", "p": "p pointer", "n": "n nothing"}[c] for c in question.choices)
            return f"{choices}   Esc cancels", "space or Ctrl-C: STOP and close"
        return "Type the answer. Enter saves, Esc cancels, Backspace deletes.", "Ctrl-C: STOP and close"

    def drawOverlay(self, height: int, width: int) -> None:
        lines: list[str] = []
        for line in self.overlayLines():
            lines += textwrap.wrap(line, width - 1, subsequent_indent="    ") or [""]
        room = height - 4
        self.overlayTop = max(0, min(self.overlayTop, len(lines) - room))
        for row, line in enumerate(lines[self.overlayTop:self.overlayTop + room], start=2):
            self.put(row, 0, line)
        more = f"   lines {self.overlayTop + 1} to {min(len(lines), self.overlayTop + room)} of {len(lines)}" \
            if len(lines) > room else ""
        self.put(height - 2, 0, f"Esc or {self.overlay} closes   up/down scroll{more}", curses.A_DIM)
        self.put(height - 1, 0, "space or Ctrl-C: STOP and close", curses.A_DIM)

    def overlayLines(self) -> list[str]:
        session = self.session
        item = session.currentItem
        if self.overlay == "?":
            return list(HELP_LINES)
        if self.overlay == "i":
            group = next(g for g in GROUPS if g.id == item.group)
            lines = [f"{item.id}  {item.title}  ({KIND_WORDS[item.kind]})",
                     f"Group {group.id}, {group.title}: {group.setup}", "",
                     f"Instruction: {self.instruction(item)}", "", f"Why: {item.why}",
                     f"Report: {item.usedBy}", f"Old: {item.old or 'new'}", ""]
            needs = ", ".join(item.needs)
            if item.kind == "teachArm":
                lines.append(f"Contact: {item.contact}" + (f"   needs: {needs}" if needs else ""))
            elif needs:
                lines.append(f"Needs: {needs}")
            if item.unit or item.minValue is not None:
                words = f", or {' or '.join(item.words)}" if item.words else ""
                lines.append(f"Value: {item.unit} from {item.minValue:g} to {item.maxValue:g}{words}"
                             if item.minValue is not None else f"Unit: {item.unit}")
            if item.id == "SYS.lcd":
                lines.append("Expected: " + ", ".join(lcdExpected()))
            for k, sample in enumerate(item.samples if item.repeats > 1 or item.samples[0].label else ()):
                details = []
                if sample.contact:
                    details.append(f"contact {sample.contact}")
                if sample.needs:
                    details.append("needs " + ", ".join(sample.needs))
                if sample.handTargets:
                    details.append("hands " + ", ".join(f"{h} {d:g}" for h, d in sample.handTargets))
                if sample.oppositeOfSample:
                    details.append("hands opposite the sample")
                text = f"  {k + 1}. {sample.label or '(one sample)'}"
                lines.append(text + (f": {'; '.join(details)}" if details else ""))
            return lines
        samples = session.samplesOf(item.id)
        if not samples:
            return [f"{item.id} has no saved sample."]
        return [f"{item.id}: {len(samples)} saved"] + [sampleLine(sample) for sample in samples]

    def drawList(self, height: int, width: int) -> None:
        session = self.session
        rows: list[tuple[str, int, int | None]] = []
        for group in GROUPS:
            rows.append((f"{group.id}  {group.title}", curses.A_BOLD, None))
            for item in group.items:
                index = ITEMS.index(item)
                status = session.itemStatus(item)
                current = "*" if index == session.itemIndex else " "
                cursor = ">" if index == self.listCursor else " "
                text = f"{cursor}{current}{item.id:<17} {item.title}"
                text = self.cut(text, width - 13, "...").ljust(width - 13) + f"{status:>11}"
                rows.append((text, 0, index))
        cursorRow = next(k for k, row in enumerate(rows) if row[2] == self.listCursor)
        room = height - 4
        if cursorRow < self.listTop + 1:
            self.listTop = max(0, cursorRow - 1)
        elif cursorRow >= self.listTop + room:
            self.listTop = cursorRow - room + 1
        for row, (text, attribute, index) in enumerate(rows[self.listTop:self.listTop + room], start=2):
            self.put(row, 0, text, curses.A_REVERSE if index == self.listCursor else attribute)
        self.put(height - 2, 0, LIST_KEYS[0], curses.A_DIM)
        self.put(height - 1, 0, f"{LIST_KEYS[1]}   {session.doneCount()} of {len(ITEMS)} items done", curses.A_DIM)


def lcdExpected() -> list[str]:
    config = deltaSetup.robotConfig() | {"userOffsetX": 0.0, "userOffsetY": 0.0, "userOffsetZ": 0.0}
    return [str(config[name]).lower() if isinstance(config[name], bool) else f"{config[name]:.10g}"
            for name in teachReport.SYS_LCD_FIELDS]


def sampleLine(sample: dict) -> str:
    """one line per saved sample for the v overlay"""
    head = f"{sample.get('index', 0) + 1:>3}. {sample.get('label') or '-'}  (session {sample.get('session')}, " \
           f"{sample.get('savedAt', '?')})"
    if sample.get("skipped"):
        return f"{head}  SKIPPED: {sample.get('skipReason', '')}"
    parts = []
    arm = sample.get("arm")
    if isinstance(arm, dict):
        parts.append(f"x {arm.get('x'):.1f} y {arm.get('y'):.1f} z {arm.get('z'):.1f}")
        if sample.get("held"):
            parts.append(f"held {sample['held']}")
    if "steps" in sample:
        parts.append(f"{sample.get('hand')} {sample['steps']} st")
    if "value" in sample:
        parts.append(f"{sample['value']} {sample.get('unit', '')}".rstrip())
    if "text" in sample:
        parts.append(str(sample["text"]))
    if "answer" in sample:
        parts.append("yes" if sample["answer"] else "no")
    if isinstance(sample.get("result"), dict):
        result = sample["result"]
        parts.append("ok" if result.get("ok", True) else "FAILED")
    if sample.get("note"):
        parts.append(f"note: {sample['note']}")
    return f"{head}  " + ", ".join(parts)


# ---------------------------------------------------------------------------------
#                                Real boards and start-up
# ---------------------------------------------------------------------------------

def createRealBoards(network=None) -> tuple[RobotDriver, StepperDriver, SolenoidDriver, list[ClockNBlockDriver]]:
    from dpeaDPi.DPiClockNBlock import DPiClockNBlock
    from dpeaDPi.DPiRobot import DPiRobot
    from dpeaDPi.DPiSolenoid import DPiSolenoid
    from dpeaDPi.DPiStepper import DPiStepper

    return (cast(RobotDriver, DPiRobot(network)), cast(StepperDriver, DPiStepper(network)),
            cast(SolenoidDriver, DPiSolenoid(network)),
            [cast(ClockNBlockDriver, DPiClockNBlock(network)) for _ in range(4)])


def connectRealBoards(robot: RobotDriver, stepper: StepperDriver, solenoid: SolenoidDriver,
                      feeders: Sequence[ClockNBlockDriver]) -> str | None:
    """set the board numbers and ping every board. The reason a board does not answer, or None"""
    boards: list[tuple[str, RobotDriver | StepperDriver | SolenoidDriver | ClockNBlockDriver, int]] = [
        ("The robot board", robot, 0), ("The stepper board", stepper, 0), ("The solenoid board", solenoid, 0)]
    boards += [(f"Feeder board {n}", feeder, n) for n, feeder in enumerate(feeders)]
    for name, board, number in boards:
        board.setBoardNumber(number)
    for name, board, _ in boards:
        try:
            board.ping()
        except DPiCommunicationError:
            return f"{name} does not answer. Check its jumpers, its power and the RS-485 cable."
    return None


def appRunning() -> str | None:
    """the refusal text if the museum app runs, from pgrep"""
    try:
        found = subprocess.run(["pgrep", "-f", "main.py|startup.py"], capture_output=True, text=True)
    except FileNotFoundError:
        return "pgrep is missing, so the tool cannot check that the ClockNBlock app is stopped."
    if found.returncode == 0 and found.stdout.strip():
        return "The ClockNBlock app is running. Stop it first."
    return None


def runTool(session: TeachSession, lock: IO[str], beforeTick: Callable[[], None] | None = None,
            wrapper: Callable[[Callable], object] = curses.wrapper,
            flushInput: Callable[[], None] | None = None, beep: Callable[[], None] | None = None) -> int:
    """the signal handlers, the screen, and the cleanup of spec 3.11 in a finally block"""
    screen = TeachScreen(session, beforeTick, flushInput, beep)
    handlers = {}
    failure = None
    try:
        for signum in (signal.SIGINT, signal.SIGHUP, signal.SIGTERM, signal.SIGQUIT):
            handlers[signum] = signal.signal(signum, screen.onSignal)
        wrapper(screen.run)
    except Exception:
        failure = traceback.format_exc()
    finally:
        for signum, handler in handlers.items():
            signal.signal(signum, handler)
        try:
            lines = session.cleanup()
        except Exception:
            lines = ["The cleanup failed: " + traceback.format_exc()]
        try:
            releaseLock(lock, session.dataPath)
        except OSError as error:
            lines.append(f"The lock was not released: {error}")
        for line in lines:
            print(line)
        if failure:
            print(failure, file=sys.stderr)
    return 1 if failure else 0


def configureRobotBoard(dataPath: Path) -> int:
    """--configure-robot: compare with SYS.lcd, write LinearDeltaRobotSetup into the board, record a session"""
    try:
        data = loadTeachFile(dataPath, False)
    except TeachFileError as error:
        print(error)
        return 2
    samples = [s for s in data["items"].get("SYS.lcd", {}).get("samples", [])
               if isinstance(s, dict) and not s.get("skipped") and isinstance(s.get("text"), str)]
    if not samples:
        print("Save SYS.lcd first, so the tool can compare.")
        return 2
    typed = [part.strip() for part in samples[-1]["text"].split(",")]
    names = teachReport.SYS_LCD_FIELDS
    config = deltaSetup.robotConfig() | {"userOffsetX": 0.0, "userOffsetY": 0.0, "userOffsetZ": 0.0}
    differs = len(typed) != len(names)
    print(f"{'value':<22}{'LinearDeltaRobotSetup':>24}{'SYS.lcd':>14}")
    for k, name in enumerate(names):
        board = typed[k] if k < len(typed) else "?"
        value = lcdNumber(board)
        different = value is None or abs(value - float(config[name])) > 0.01
        differs = differs or different
        print(f"{name:<22}{lcdExpected()[k]:>24}{board:>14}{'   DIFFERENT' if different else ''}")
    for name in config:
        if name not in names:
            print(f"{name:<22}{config[name]:>24g}  not on the LCD")
    word = "overwrite" if differs else "yes"
    prompt = ("The board differs from LinearDeltaRobotSetup. " if differs else "") + \
        f"Type {word} to write LinearDeltaRobotSetup into the robot board: "
    try:
        if input(prompt).strip() != word:
            print("Nothing was written.")
            return 0
    except (EOFError, KeyboardInterrupt):
        print("\nNothing was written.")
        return 0
    try:
        lock = acquireLock(dataPath)
    except LockError as error:
        print(error)
        return 2
    try:
        refusal = appRunning()
        if refusal:
            print(refusal)
            return 2
        robot, stepper, solenoid, feeders = createRealBoards()
        try:
            robot.setBoardNumber(0)
            robot.ping()
            robot.initialize()
            deltaSetup.configureRobot(robot)
        except DPiCommunicationError:
            print("The robot board does not answer. Check its jumpers, its power and the RS-485 cable.")
            return 2
        session = TeachSession(robot, stepper, solenoid, feeders, dataPath, time.monotonic, False, Limits())
        session.data["sessions"].append(session.sessionRecord(configChangedAfter=True))
        if not session.writeData():
            print(f"NOT SAVED: {session.writeError}")
            return 2
        print("The robot board holds the new configuration. Home the arm (h) before you teach again.")
        return 0
    finally:
        releaseLock(lock, dataPath)


def lcdNumber(text: str) -> float | None:
    words = {"true": 1.0, "yes": 1.0, "on": 1.0, "false": 0.0, "no": 0.0, "off": 0.0}
    if text.lower() in words:
        return words[text.lower()]
    try:
        return float(text)
    except ValueError:
        return None


def parseArguments(argv: Sequence[str] | None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(prog="uv run -m oneTimeSetup.teach",
                                     description="Survey ClockNBlock with the keyboard. Run it inside tmux.")
    parser.add_argument("--sim", action="store_true", help="run against the dpeaDPi simulators")
    parser.add_argument("--file", type=Path, help="the data file (default oneTimeSetup/teachPoints.json)")
    parser.add_argument("--item", help="start at this item id")
    parser.add_argument("--travel-z", type=float, default=Limits.travelZ, help="lowest go-to travel height")
    parser.add_argument("--low-zone-z", type=float, default=Limits.lowZoneZ, help="the jog limits apply below it")
    parser.add_argument("--hand-safe-z", type=float, default=Limits.handSafeZ, help="hand safe height")
    parser.add_argument("--probe", choices=("pointer", "block"), default="pointer",
                        help="block lets a plain block stand in for the pointer")
    parser.add_argument("--worksheet", nargs="?", type=Path, const=WORKSHEET_PATH, metavar="PATH",
                        help="write the worksheet and exit")
    parser.add_argument("--report", action="store_true", help="print the report of the data file and exit")
    parser.add_argument("--configure-robot", action="store_true",
                        help="write LinearDeltaRobotSetup into the robot board (real boards only)")
    return parser.parse_args(argv)


def main(argv: Sequence[str] | None = None) -> int:
    arguments = parseArguments(argv)
    dataPath = arguments.file or (SIM_POINTS_PATH if arguments.sim else POINTS_PATH)

    if arguments.worksheet is not None:
        arguments.worksheet.write_text(worksheetMarkdown(), encoding="utf-8")
        print(f"Wrote {arguments.worksheet}")
        return 0
    if arguments.report:
        try:
            data = teachReport.loadData(dataPath)
        except (OSError, ValueError) as error:
            print(f"Cannot read {dataPath}: {error}")
            return 2
        print(teachReport.formatReport(teachReport.buildModel(data)), end="")
        return 0
    if arguments.configure_robot:
        if arguments.sim:
            print("--configure-robot needs the real boards. Run it without --sim.")
            return 2
        return configureRobotBoard(dataPath)

    if arguments.item is not None and arguments.item not in ITEMS_BY_ID:
        print(f"Unknown item {arguments.item}. The ids are in docs/measurementWorksheet.md.")
        return 2
    refusal = travelZRefusal(arguments.travel_z)
    if refusal:
        print(f"--travel-z: {refusal}")
        return 2
    limits = Limits(arguments.travel_z, arguments.low_zone_z, arguments.hand_safe_z)

    # The composition root: real or simulated boards are chosen here, once
    if arguments.sim:
        state, simRobot, simStepper, simSolenoid, simFeeders = createSimulatedBoards()
        robot, stepper = cast(RobotDriver, simRobot), cast(StepperDriver, simStepper)
        solenoid, feeders = cast(SolenoidDriver, simSolenoid), cast(list[ClockNBlockDriver], simFeeders)
        now = state.clock.now
    else:
        robot, stepper, solenoid, feeders = createRealBoards()
        now = time.monotonic

    try:
        session = TeachSession(robot, stepper, solenoid, feeders, dataPath, now, arguments.sim, limits,
                               probe=arguments.probe)
    except TeachFileError as error:
        print(error)
        return 2
    try:
        lock = acquireLock(dataPath)
    except LockError as error:
        print(error)
        return 2

    started = False
    try:
        if not arguments.sim:
            refusal = appRunning()
            if refusal:
                print(refusal)
                return 2
        print("The tool switches the magnet and all pistons off at start. Remove any block or the pointer from the "
              "magnet, then press Enter (Ctrl-C to cancel).")
        try:
            input()
        except (EOFError, KeyboardInterrupt):
            print("\nCanceled. Nothing was changed.")
            return 0
        if not arguments.sim:
            refusal = connectRealBoards(robot, stepper, solenoid, feeders)
            if refusal:
                print(refusal)
                return 2
        try:
            session.start()
        except DPiCommunicationError as error:
            print(f"A board did not start: {error}. Check the power and the RS-485 cable.")
            return 2
        if arguments.item is not None:
            session.jumpTo(arguments.item)
        started = True
    finally:
        if not started:
            releaseLock(lock, dataPath)

    beforeTick = (lambda: stepSimulatedFeeders(simSolenoid, simFeeders, session)) if arguments.sim else None
    return runTool(session, lock, beforeTick)


if __name__ == "__main__":
    sys.exit(main())
