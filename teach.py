"""
Teach tool for ClockNBlock. Move the robot or a clock hand with the joystick, type
commands, and copy the printed positions into saved_points/.

    uv run teach.py          on the Pi, with the boards and the joystick
    uv run teach.py --sim    with the dpeaDPi simulators. The joystick is optional.

At startup the tool sends config/robot.py to the robot board (the motor driver settings
only while the motors are off). Then it homes the robot and both hands, and makes the
robot's home position the user origin.

One loop does all the work, 50 times a second. Each loop reads the typed commands
without a wait and steps the tasks that wait on the machine (a feeder up, a hand home
move). Then it reads the joystick and moves what the joystick controls.
"""

import argparse
import codecs
import contextlib
import fcntl
import glob
import io
import math
import os
import re
import select
import signal
import struct
import sys
import termios
import time
import tty
from collections.abc import Generator
from typing import NamedTuple

import numpy as np
from dpeaDPi import (
    ClockNBlockDriver,
    DPiCommunicationError,
    HomingState,
    RobotDriver,
    SolenoidDriver,
    StepperDriver,
)
from dpeaDPi.DPiClockNBlock import DPiClockNBlock
from dpeaDPi.DPiRobot import DPiRobot
from dpeaDPi.DPiSolenoid import DPiSolenoid
from dpeaDPi.DPiStepper import DPiStepper

import config.clock as clock_config
import config.robot as robot_config
import config.solenoid as solenoid_config

HELP = """Commands:
    control robot | minute | hour     what the joystick moves
    jog <speed>                       full stick speed of what the joystick moves:
                                      mm/s for the robot, deg/s for a hand
    home robot | minute | hour
    magnet on | off
    feeder <0-3> up | down            down also stops a feeder that waits for a block
    where                             print the positions to copy into saved_points/
    clear                             clear the screen
    help
    quit

The stick moves the robot in X and Y. Hold the trigger, and forward and back move
the robot up and down. If you press or release the trigger during a push, center the
stick before you push again. Left and right move a hand."""

LOOP_PERIOD_IN_SEC = 0.02

# Robot jog. The board gives its next 9 waypoints fixed speed profiles. It plans the
# stop only inside the waypoints after those 9. So the jog keeps 9 waypoints, 2 spare
# waypoints and the stop distance queued ahead of the robot. When you release the stick,
# the board's stop command drops them. The travel after a release in the notes below is
# without that command, as on a board with older firmware.
BOARD_FIXED_WAYPOINTS = 9
# dpeaDPi sends each point in 0.1 mm units, and the board drops moves under one step. So
# the jog never sends a move shorter than this.
MIN_SEGMENT_IN_MM = 0.2
# Below this speed the jog keeps only 2 waypoints and the stop distance ahead, and the
# robot stops within 1 mm of the point where you release the stick. The board then
# plans a stop at the end of the queue, but at these speeds it reaches the next
# waypoint before it slows much. In the dpeaDPi simulator the robot runs as smoothly as
# with the full lead. At 5 mm/s it travels 0.1 s after you release the stick, not 0.46
# s. The simulator does not show the delays of the Pi. If the robot stutters at slow
# speeds, lower this value.
SLOW_JOG_SPEED_IN_MM_PER_SEC = 10.0
# The board runs each queued waypoint at the speed it got, and a waypoint is at least
# MIN_SEGMENT_IN_MM long. At 0.1 mm/s one waypoint takes 2 s, and faster waypoints wait
# behind it. Then the robot moves for seconds after you release the stick. So the robot
# jog never goes slower than this.
MIN_ROBOT_JOG_SPEED_IN_MM_PER_SEC = 1.0
# While the robot moves, the jog follows the stick only within this angle of the
# direction where the move started. A bigger turn waits until the robot stops. The jog
# measures its lead as the straight distance to the last waypoint. Within this angle,
# the queued path is at most 1.16 times that distance.
MAX_TURN_IN_DEGREES = 30.0
# The board accelerates the carriages, not the head. Inside a radius of 600 mm, a
# carriage moves up to 1.7 times as far as the head. So the head can need up to 1.7
# times the carriage stop distance. Near the corners of the travel box the ratio is up
# to 2.1, so the jog can slow there.
STOP_DISTANCE_MARGIN = 1.7
CARRIAGE_ACCELERATION_IN_MM_PER_SEC_SQUARED = (
    robot_config.ROBOT_DEFAULT_ACCELERATION_IN_STEPS_PER_SEC_SQUARED
    / robot_config.ROBOT_STEPS_PER_MM
)
MAX_ROBOT_JOG_SPEED_IN_MM_PER_SEC = 50.0
# Each jog waypoint is this much travel time long. The robot travels 11 waypoints after
# you release the stick, so short waypoints stop it sooner. In the dpeaDPi simulator,
# 0.01 s instead of one loop (0.02 s) cuts the travel at 20 mm/s from 5.6 to 3.5 mm. A
# shorter time does not help: the queue must also hold the stop distance, and the board
# holds only 49 waypoints. At 50 mm/s the lead is 27 waypoints of 0.5 mm. Each waypoint
# also takes about 4 ms to send.
SEGMENT_TIME_IN_SEC = 0.01

# A hand jog keeps the hand's target this much travel time ahead of it, plus its stop
# distance
HAND_LEAD_TIME_IN_SEC = 0.1
DEFAULT_JOG_SPEEDS = {"robot": 20.0, "minute": 2.0, "hour": 5.0}

# Linux input event codes, from include/uapi/linux/input-event-codes.h
EV_SYN, EV_KEY, EV_ABS = 0x00, 0x01, 0x03
SYN_REPORT, SYN_DROPPED = 0, 3
ABS_X, ABS_Y = 0x00, 0x01
BTN_TRIGGER = 0x120
KEY_CNT = 0x300

# udev links the event device of each USB joystick here, by vendor and model. So the
# path does not depend on the USB port. A Bluetooth joystick gets no link.
JOYSTICK_PATTERN = "/dev/input/by-id/*-event-joystick"
JOYSTICK_X_AXIS = ABS_X
JOYSTICK_Y_AXIS = ABS_Y
# DPEA's pidev library names the Logitech Attack 3, and the old trainer reads its third
# axis as an absolute height. So that axis is very likely a throttle lever that stays
# where you leave it. Z uses the Y axis while you hold the trigger.
JOYSTICK_Z_BUTTON = BTN_TRIGGER
# Stick travel around the center that counts as centered
JOYSTICK_DEADBAND = 0.08

# While its menu is open, the robot board answers only status reads
MENU_OPEN_MESSAGE = "The robot board shows its menu. Close it on the board."

# The lift must be down before the side piston can push a new block onto it. No sensor
# shows that the lift is down, so the feeder waits this long.
FEEDER_LOWER_TIME_IN_SEC = 1.5
# Each feeder has its own DPiClockNBlock board, which reads the block sensors of that
# feeder. Its board number is the feeder number.
FEEDER_COUNT = len(solenoid_config.FEEDER_UP_SOLENOIDS)

# A task does one step each loop. It yields when it must wait for the machine.
Task = Generator[None]


class Hand(NamedTuple):
    stepper_number: int
    steps_per_revolution: int
    max_speed: float
    acceleration: float


HANDS = {
    "minute": Hand(
        clock_config.MINUTE_HAND_STEPPER,
        clock_config.MINUTE_HAND_NOMINAL_STEPS_PER_REVOLUTION,
        clock_config.MINUTE_HAND_MAX_SPEED_IN_STEPS_PER_SEC,
        clock_config.MINUTE_HAND_ACCELERATION_IN_STEPS_PER_SEC_SQUARED,
    ),
    "hour": Hand(
        clock_config.HOUR_HAND_STEPPER,
        clock_config.HOUR_HAND_NOMINAL_STEPS_PER_REVOLUTION,
        clock_config.HOUR_HAND_MAX_SPEED_IN_STEPS_PER_SEC,
        clock_config.HOUR_HAND_ACCELERATION_IN_STEPS_PER_SEC_SQUARED,
    ),
}

# The kinematics treat the head as a point. So each tower moves in by the end effector
# radius. The towers are at 90, 210 and 330 degrees.
VIRTUAL_TOWER_RADIUS_IN_MM = (
    robot_config.ROBOT_TOWER_RADIUS_IN_MM - robot_config.ROBOT_END_EFFECTOR_RADIUS_IN_MM
)
TOWERS = [
    (
        VIRTUAL_TOWER_RADIUS_IN_MM * math.cos(math.radians(angle)),
        VIRTUAL_TOWER_RADIUS_IN_MM * math.sin(math.radians(angle)),
    )
    for angle in (90, 210, 330)
]


def setup_robot(robot: RobotDriver) -> None:
    """
    Send config/robot.py to the robot board, except the motor driver settings.
    home_robot sends those.
    """
    robot.setBoardNumber(robot_config.ROBOT_BOARD_NUMBER)
    robot.initialize()
    robot.setRobotType(robot_config.ROBOT_TYPE)
    robot.setRobotMinMaxX(
        robot_config.ROBOT_MIN_X_IN_MM, robot_config.ROBOT_MAX_X_IN_MM
    )
    robot.setRobotMinMaxY(
        robot_config.ROBOT_MIN_Y_IN_MM, robot_config.ROBOT_MAX_Y_IN_MM
    )
    robot.setRobotMinMaxZ(
        robot_config.ROBOT_MIN_Z_IN_MM, robot_config.ROBOT_MAX_Z_IN_MM
    )
    robot.setRobotDefaultAcceleration(
        robot_config.ROBOT_DEFAULT_ACCELERATION_IN_STEPS_PER_SEC_SQUARED
    )
    robot.setRobotDefaultJunctionDeviation(
        robot_config.ROBOT_DEFAULT_JUNCTION_DEVIATION
    )
    robot.setHomingMethod(robot_config.ROBOT_HOMING_METHOD)
    robot.setHomingSpeed(robot_config.ROBOT_HOMING_SPEED_IN_MM_PER_SEC)
    robot.setMaxHomingDistanceDegOrMM(robot_config.ROBOT_MAX_HOMING_DISTANCE_IN_MM)
    robot.linDelta_SetStepsPerMM(robot_config.ROBOT_STEPS_PER_MM)
    robot.linDelta_SetArmLength(robot_config.ROBOT_ARM_LENGTH_IN_MM)
    robot.linDelta_SetTowerAndEndEffectorRadius(
        robot_config.ROBOT_TOWER_RADIUS_IN_MM,
        robot_config.ROBOT_END_EFFECTOR_RADIUS_IN_MM,
    )
    robot.linDelta_SetMaxJointPos(robot_config.ROBOT_MAX_JOINT_POSITION_IN_MM)


def wait(seconds: float) -> Task:
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        yield


def ioctl_read_code(number: int, size: int) -> int:
    """_IOR('E', number, size) from include/uapi/asm-generic/ioctl.h"""
    return (2 << 30) | (size << 16) | (ord("E") << 8) | number


class Joystick:
    """
    Reads the joystick's evdev device without a wait. evdev sends only changes, in
    frames that end with SYN_REPORT. So the tool reads the full state with two ioctls
    when it opens the device, and again after SYN_DROPPED, which marks lost events.
    The interface and the event codes are in the kernel docs:
    https://www.kernel.org/doc/html/latest/input/input.html
    https://www.kernel.org/doc/html/latest/input/event-codes.html

    An axis counts only after you center it once. So an axis that rests off center
    cannot move anything.
    """

    # struct input_event: the time as two C longs, then type, code and value. This is
    # 24 bytes on a 64-bit Pi OS and 16 bytes on a 32-bit one.
    EVENT = struct.Struct("llHHi")
    # struct input_absinfo: value, minimum, maximum, fuzz, flat, resolution
    ABSINFO = struct.Struct("6i")
    EVIOCGKEY = ioctl_read_code(0x18, KEY_CNT // 8)
    RETRY_TIME_IN_SEC = 1.0

    def __init__(self, pattern: str) -> None:
        self.pattern = pattern
        self.fd: int | None = None
        # The minimum, maximum and flat of each axis, from the device
        self.ranges: dict[int, tuple[int, int, int]] = {}
        self.axes: dict[int, float] = {}
        self.centered: set[int] = set()
        self.buttons: dict[int, bool] = {}
        self.dropped = False
        self.next_open_time = 0.0
        self.reported_missing = False

    def read(self) -> None:
        """Read every event that came since the last call. Open the device if needed."""
        fd = self.fd if self.fd is not None else self.open()
        if fd is None:
            return
        while True:
            try:
                data = os.read(fd, 64 * self.EVENT.size)
            except BlockingIOError:
                return
            except OSError as error:
                self.close(f"The tool lost the joystick ({error})")
                return
            for _, _, kind, code, value in self.EVENT.iter_unpack(data):
                if self.dropped:
                    # Skip the rest of the broken frame, then read the full state
                    if kind == EV_SYN and code == SYN_REPORT:
                        self.dropped = False
                        try:
                            self.read_state()
                        except OSError as error:
                            self.close(f"The tool lost the joystick ({error})")
                            return
                        # The rest of data is older than that state. EVIOCGKEY also
                        # took the newer key events out of the kernel queue.
                        break
                elif kind == EV_SYN and code == SYN_DROPPED:
                    self.dropped = True
                elif kind == EV_KEY:
                    self.update_button(code, value != 0)
                elif kind == EV_ABS and code in self.ranges:
                    self.update_axis(code, value, initial=False)

    def read_state(self) -> None:
        """Read the position of each axis and the trigger state from the device."""
        assert self.fd is not None
        for axis in (JOYSTICK_X_AXIS, JOYSTICK_Y_AXIS):
            code = ioctl_read_code(0x40 + axis, self.ABSINFO.size)  # EVIOCGABS(axis)
            info = fcntl.ioctl(self.fd, code, bytes(self.ABSINFO.size))
            value, low, high, _fuzz, flat, _resolution = self.ABSINFO.unpack(info)
            if (high - low) // 2 - 2 * flat > 0:
                self.ranges[axis] = (low, high, flat)
                self.update_axis(axis, value, initial=True)
        keys = fcntl.ioctl(self.fd, self.EVIOCGKEY, bytes(KEY_CNT // 8))
        trigger = keys[BTN_TRIGGER // 8] >> (BTN_TRIGGER % 8) & 1
        self.update_button(JOYSTICK_Z_BUTTON, trigger == 1)

    def update_button(self, number: int, pressed: bool) -> None:
        if (
            number == JOYSTICK_Z_BUTTON
            and pressed != self.pressed(number)
            and self.deflection(JOYSTICK_Y_AXIS) != 0
        ):
            # The trigger switches the stick's Y axis between robot Y and robot Z. So
            # after a change during a push, the stick must return to the center before
            # it moves the robot again.
            self.centered.discard(JOYSTICK_Y_AXIS)
            self.axes.pop(JOYSTICK_Y_AXIS, None)
            print(
                "The trigger changed during a push. Center the stick, then push again."
            )
        self.buttons[number] = pressed

    def update_axis(self, number: int, raw: int, initial: bool) -> None:
        # evdev reports the raw count, so scale it to -1 to 1 here. The flat around the
        # center reads 0, and the value reaches 1 one flat before each end. The formula
        # is joydev_correct from drivers/input/joydev.c.
        low, high, flat = self.ranges[number]
        center = (low + high) // 2
        span = (high - low) // 2 - 2 * flat
        offset = raw - center
        value = math.copysign(min(max(abs(offset) - flat, 0) / span, 1.0), offset)
        if abs(value) < JOYSTICK_DEADBAND:
            self.centered.add(number)
        if number in self.centered:
            self.axes[number] = value
        elif initial:
            print(f"Joystick axis {number} is not centered. Center it to use it.")

    def open(self) -> int | None:
        now = time.monotonic()
        if now < self.next_open_time:
            return None
        self.next_open_time = now + self.RETRY_TIME_IN_SEC
        paths = sorted(glob.glob(self.pattern))
        if len(paths) > 1:
            if not self.reported_missing:
                print(
                    f"The tool found {len(paths)} joysticks: {', '.join(paths)}. Unplug"
                    " all but one."
                )
                self.reported_missing = True
            return None
        try:
            if not paths:
                raise FileNotFoundError(f"nothing matches {self.pattern}")
            self.fd = os.open(paths[0], os.O_RDONLY | os.O_NONBLOCK)
            self.read_state()
        except PermissionError as error:
            if not self.reported_missing:
                print(
                    f"The tool cannot open {error.filename}. Add your user to the input"
                    " group with sudo usermod -aG input $USER, then log in again."
                )
                self.reported_missing = True
            return None
        except OSError as error:
            if self.fd is not None:
                os.close(self.fd)
                self.fd = None
            if not self.reported_missing:
                print(
                    f"The tool found no joystick ({error}). Typed commands still work."
                )
                self.reported_missing = True
            return None
        print(f"The joystick {paths[0]} is connected.")
        self.reported_missing = False
        return self.fd

    def close(self, message: str) -> None:
        if self.fd is not None:
            os.close(self.fd)
        self.fd = None
        self.ranges.clear()
        self.axes.clear()
        self.centered.clear()
        self.buttons.clear()
        self.dropped = False
        self.next_open_time = time.monotonic() + self.RETRY_TIME_IN_SEC
        self.reported_missing = True
        print(f"{message}. Typed commands still work.")

    def deflection(self, axis: int) -> float:
        """
        How far you push an axis, from -1 to 1. The deadband reads as 0. The value is
        the square of the push, so a small push gives fine control.
        """
        value = self.axes.get(axis, 0.0)
        magnitude = (abs(value) - JOYSTICK_DEADBAND) / (1 - JOYSTICK_DEADBAND)
        if magnitude <= 0:
            return 0.0
        return math.copysign(min(magnitude, 1.0) ** 2, value)

    def pressed(self, button: int) -> bool:
        return self.buttons.get(button, False)


class CommandReader:
    """
    Reads typed lines from stdin without a wait. The end of the input reads as quit.

    In a terminal, the tool edits the line itself, because input() and readline wait for
    Enter. The terminal goes to cbreak mode, so each key arrives at once. Left and right
    move in the line, up and down go through the history, and Backspace and Delete
    erase. Ctrl-D on an empty line quits. Messages print above the line, so they do not
    break up a half typed command.
    """

    PROMPT = "> "
    # A key such as an arrow arrives as an escape sequence: ESC [ or ESC O, then the key
    ESCAPE = re.compile(r"\x1b(?:\[([0-9;]*[@-~])|O(.))")
    # The start of an escape sequence whose rest has not arrived yet
    PARTIAL_ESCAPE = re.compile(r"\x1b(?:\[[0-9;]*|O)?")

    def __init__(self) -> None:
        self.fd = sys.stdin.fileno()
        self.interactive = os.isatty(self.fd) and sys.stdout.isatty()
        self.decoder = codecs.getincrementaldecoder("utf-8")(errors="replace")
        self.pending = ""
        self.line = ""
        self.cursor = 0
        self.history: list[str] = []
        # The history entry on the screen. len(history) is the new line, kept in draft.
        self.history_index = 0
        self.draft = ""
        self.shown = False
        self.changed = False
        self.stdout = sys.stdout
        self.saved_mode: list | None = None

    def __enter__(self) -> "CommandReader":
        if self.interactive:
            self.saved_mode = termios.tcgetattr(self.fd)
            tty.setcbreak(self.fd)
            sys.stdout = PromptedOutput(self.stdout, self)
        return self

    def __exit__(self, *_exc: object) -> None:
        if self.saved_mode is not None:
            self.hide()
            sys.stdout = self.stdout
            termios.tcsetattr(self.fd, termios.TCSADRAIN, self.saved_mode)

    def lines(self) -> list[str]:
        data = b""
        ended = False
        while not ended and select.select([self.fd], [], [], 0)[0]:
            chunk = os.read(self.fd, 4096)
            ended = not chunk
            data += chunk
        self.pending += self.decoder.decode(data, final=ended)
        if self.interactive:
            lines = self.edit()
            self.draw()
        else:
            *lines, self.pending = self.pending.split("\n")
            if ended:
                lines.append(self.pending)
        if ended:
            lines.append("quit")
        return lines

    def edit(self) -> list[str]:
        """Apply the typed keys to the line. Return the lines that Enter finished."""
        lines = []
        text = self.pending
        index = 0
        while index < len(text):
            char = text[index]
            index += 1
            if char == "\x1b":
                if match := self.ESCAPE.match(text, index - 1):
                    self.special_key(match.group(1) or match.group(2))
                    index = match.end()
                elif self.PARTIAL_ESCAPE.fullmatch(text, index - 1):
                    # Wait for the rest of the sequence
                    index -= 1
                    break
            elif char in "\r\n":
                lines.append(self.submit())
            elif char in "\x7f\x08":
                self.erase(self.cursor - 1)
            elif char == "\x04":
                if not self.line:
                    self.submit()
                    lines.append("quit")
                    break
                self.erase(self.cursor)
            elif char.isprintable():
                self.set_line(
                    self.line[: self.cursor] + char + self.line[self.cursor :],
                    self.cursor + 1,
                )
        self.pending = text[index:]
        return lines

    def special_key(self, key: str) -> None:
        if key == "A" and self.history_index > 0:
            if self.history_index == len(self.history):
                self.draft = self.line
            self.history_index -= 1
            self.set_line(self.history[self.history_index])
        elif key == "B" and self.history_index < len(self.history):
            self.history_index += 1
            if self.history_index == len(self.history):
                self.set_line(self.draft)
            else:
                self.set_line(self.history[self.history_index])
        elif key == "C":
            self.set_line(self.line, self.cursor + 1)
        elif key == "D":
            self.set_line(self.line, self.cursor - 1)
        elif key in ("H", "1~", "7~"):
            self.set_line(self.line, 0)
        elif key in ("F", "4~", "8~"):
            self.set_line(self.line)
        elif key == "3~":
            self.erase(self.cursor)

    def set_line(self, line: str, cursor: int | None = None) -> None:
        """Change the line. The cursor goes to the end if cursor is None."""
        self.line = line
        self.cursor = len(line) if cursor is None else min(max(cursor, 0), len(line))
        self.changed = True

    def erase(self, position: int) -> None:
        if 0 <= position < len(self.line):
            self.set_line(self.line[:position] + self.line[position + 1 :], position)

    def submit(self) -> str:
        """Leave the finished line on the screen and start a new one."""
        line = self.line
        self.set_line(line)
        self.draw()
        self.stdout.write("\n")
        self.shown = False
        if line.strip() and (not self.history or self.history[-1] != line):
            self.history.append(line)
        self.history_index = len(self.history)
        self.draft = ""
        self.set_line("")
        return line

    def draw(self) -> None:
        if self.shown and not self.changed:
            return
        back = len(self.line) - self.cursor
        self.stdout.write(
            f"\r\033[K{self.PROMPT}{self.line}" + (f"\033[{back}D" if back else "")
        )
        self.stdout.flush()
        self.shown = True
        self.changed = False

    def hide(self) -> None:
        """Erase the line from the screen. The next lines() call draws it again."""
        if self.shown:
            self.stdout.write("\r\033[K")
            self.shown = False


class PromptedOutput:
    """
    Stdout while CommandReader edits a line. Each write first erases the typed line, so
    the message takes its place. Then the next loop draws the line below the message.
    """

    def __init__(self, stream: io.TextIOBase, reader: CommandReader) -> None:
        self.stream = stream
        self.reader = reader

    def write(self, text: str) -> int:
        if text:
            self.reader.hide()
        return self.stream.write(text)

    def __getattr__(self, name: str) -> object:
        return getattr(self.stream, name)


class Teacher:
    def __init__(
        self,
        robot: RobotDriver,
        stepper: StepperDriver,
        solenoid: SolenoidDriver,
        feeders: list[ClockNBlockDriver],
    ) -> None:
        self.robot = robot
        self.stepper = stepper
        self.solenoid = solenoid
        self.feeders = feeders
        self.control = "robot"
        self.jog_speeds = dict(DEFAULT_JOG_SPEEDS)
        self.hand_states = dict.fromkeys(HANDS, HomingState.UNHOMED)
        self.hand_moving = dict.fromkeys(HANDS, False)
        self.tasks: dict[str, Task] = {}
        # Robot jog state, in user coordinates. goal is the point the next waypoint
        # starts from. It is None while the stick rests at the center or while the jog
        # waits. move_direction is the stick direction at the start of the move.
        self.goal: np.ndarray | None = None
        self.last_sent: np.ndarray | None = None
        self.last_segment = 0.0
        self.move_direction: np.ndarray | None = None
        self.last_stick_speed = 0.0
        # True if the last jog read showed a stopped robot and no waypoint went out
        # after it
        self.stopped_at_last_read = False
        # False after the board did not answer the stop command, which older firmware
        # does not have. Then the robot travels to the end of its queue.
        self.can_stop_robot = True
        self.origin = np.zeros(3)
        self.low = np.zeros(3)
        self.high = np.zeros(3)
        # The last jog warning, so that each one prints only once
        self.warning: str | None = None

    def start(self) -> None:
        try:
            setup_robot(self.robot)
        except DPiCommunicationError as error:
            error.add_note("If the robot board shows its menu, close it on the board.")
            raise
        self.stepper.setBoardNumber(clock_config.CLOCK_STEPPER_BOARD_NUMBER)
        self.stepper.initialize()
        self.stepper.setMicrostepping(clock_config.CLOCK_MICROSTEPPING)
        self.solenoid.setBoardNumber(solenoid_config.SOLENOID_BOARD_NUMBER)
        self.solenoid.initialize()
        for number, feeder in enumerate(self.feeders):
            feeder.setBoardNumber(number)
            feeder.initialize()
        try:
            self.update_limits()
        except DPiCommunicationError as error:
            error.add_note(
                "The robot board needs DPi_Robot firmware from main at 920dd91 or"
                " later. See docs/setup.md."
            )
            raise
        # The home move takes the robot to the top first. Until the hands are home, the
        # robot jog can only move up. So the hands cannot hit the robot while they home.
        if self.home_robot():
            self.start_task("clock", self.home_hands("hour", "minute"), "")
        else:
            print(
                "The hands did not home. Type home robot, then home hour. After the"
                " hour hand is home, type home minute."
            )

    def stop(self) -> None:
        """Stop the hands. Switch off the magnet and the feeder pistons."""
        for hand in HANDS.values():
            with contextlib.suppress(DPiCommunicationError):
                self.stepper.decelerateToAStop(hand.stepper_number)
        for solenoid_number in (
            solenoid_config.MAGNET_SOLENOID,
            *solenoid_config.FEEDER_SIDE_SOLENOIDS,
            *solenoid_config.FEEDER_UP_SOLENOIDS,
        ):
            with contextlib.suppress(DPiCommunicationError):
                self.solenoid.switchDriverOnOrOff(solenoid_number, False)

    def update_limits(self) -> None:
        """Convert the board's travel limits to user coordinates for the jog."""
        c = robot_config
        self.origin = np.array(self.robot.getUserCoordsOffsets())
        self.low = np.array(
            [c.ROBOT_MIN_X_IN_MM, c.ROBOT_MIN_Y_IN_MM, c.ROBOT_MIN_Z_IN_MM]
        )
        self.low -= self.origin
        self.high = np.array(
            [c.ROBOT_MAX_X_IN_MM, c.ROBOT_MAX_Y_IN_MM, c.ROBOT_MAX_Z_IN_MM]
        )
        self.high -= self.origin

    def run(self, joystick: Joystick, commands: CommandReader) -> None:
        while True:
            start = time.monotonic()
            for line in commands.lines():
                if not self.run_command(line):
                    return
            for key, task in list(self.tasks.items()):
                self.step_task(key, task)
            # Read the joystick after the commands. A command such as home robot blocks
            # for seconds, and the stick can move in that time.
            joystick.read()
            self.jog(joystick)
            time.sleep(max(0.0, LOOP_PERIOD_IN_SEC - (time.monotonic() - start)))

    def start_task(self, key: str, task: Task, busy_message: str) -> None:
        if key in self.tasks:
            task.close()
            print(busy_message)
            return
        self.tasks[key] = task
        self.step_task(key, task)

    def step_task(self, key: str, task: Task) -> None:
        try:
            next(task)
        except StopIteration:
            del self.tasks[key]

    def warn(self, message: str) -> None:
        if message != self.warning:
            print(message)
            self.warning = message

    # ---------------------------------------------------------------------------------
    #                                   Commands
    # ---------------------------------------------------------------------------------

    def run_command(self, line: str) -> bool:
        """Run one typed command. Return False to quit."""
        try:
            match line.lower().split():
                case []:
                    pass
                case ["control", ("robot" | "minute" | "hour") as target]:
                    self.set_control(target)
                case ["jog", speed]:
                    self.set_jog_speed(float(speed))
                case ["home", "robot"]:
                    self.home_robot()
                case ["home", ("minute" | "hour") as name]:
                    self.start_task(
                        "clock",
                        self.home_hands(name),
                        "Wait until the hand home moves finish.",
                    )
                case ["magnet", ("on" | "off") as state]:
                    self.solenoid.switchDriverOnOrOff(
                        solenoid_config.MAGNET_SOLENOID, state == "on"
                    )
                    print(f"The magnet is {state}.")
                case ["feeder", number, ("up" | "down") as action]:
                    if not (number.isdigit() and int(number) < FEEDER_COUNT):
                        print(
                            f"There is no feeder {number}. Use 0 to {FEEDER_COUNT - 1}."
                        )
                    elif action == "up":
                        self.start_task(
                            f"feeder {int(number)}",
                            self.feeder_up(int(number)),
                            f"Feeder {int(number)} still runs. "
                            f"Type feeder {int(number)} down to stop it.",
                        )
                    else:
                        self.feeder_down(int(number))
                case ["where"]:
                    self.where()
                case ["clear"]:
                    print("\033[2J\033[H", end="", flush=True)
                case ["help"]:
                    print(HELP)
                case ["quit" | "exit"]:
                    return False
                case _:
                    print(f"Unknown command: {line.strip()}. Type help.")
        except ValueError as error:
            print(f"{line.strip()} failed: {error}")
        return True

    def set_control(self, target: str) -> None:
        self.stop_robot_jog()
        for name in HANDS:
            self.stop_hand(name)
        self.control = target
        print(f"The joystick moves the {self.control_name()}.")

    def control_name(self) -> str:
        return "robot" if self.control == "robot" else f"{self.control} hand"

    def set_jog_speed(self, speed: float) -> None:
        if self.control == "robot":
            low = MIN_ROBOT_JOG_SPEED_IN_MM_PER_SEC
            high, unit = MAX_ROBOT_JOG_SPEED_IN_MM_PER_SEC, "mm/s"
        else:
            hand = HANDS[self.control]
            low = 0.1
            high, unit = hand.max_speed * 360 / hand.steps_per_revolution, "deg/s"
        if not low <= speed <= high:
            # Round down, so the printed limit passes the check
            print(
                f"The jog speed for the {self.control_name()} must be from {low:g} to"
                f" {math.floor(high * 10) / 10:g} {unit}."
            )
            return
        self.jog_speeds[self.control] = speed
        print(f"The jog speed for the {self.control_name()} is {speed:g} {unit}.")

    def home_robot(self) -> bool:
        """Home the robot and make its home position the user origin. This blocks."""
        if self.robot.getRobotStatus() == self.robot.STATE_NOT_READY:
            print(MENU_OPEN_MESSAGE)
            return False
        print("The robot goes to its home switches.")
        self.goal = None
        self.last_sent = None
        self.last_segment = 0.0
        self.move_direction = None
        # If jog waypoints wait in the board's queue, a home move gives a wrong home
        self.robot.waitWhileRobotIsMoving()
        # Each motor driver setting makes the board disable and enable the motors before
        # the next move, and the head can drop. The board keeps these settings through a
        # power cycle. So send them only while the motors are off, as after a power
        # cycle.
        if self.robot.getRobotStatus() == self.robot.STATE_MOTORS_DISABLED:
            self.robot.motorDriver_SetDriverType(robot_config.ROBOT_MOTOR_DRIVER_TYPE)
            self.robot.motorDriver_SetDriverMicrostepping(
                robot_config.ROBOT_MICROSTEPPING
            )
            self.robot.motorDriver_SetReverseStepDirectionFlag(
                robot_config.ROBOT_REVERSE_STEP_DIRECTION
            )
        if not self.robot.homeRobot(True):
            if self.robot.getRobotStatus() == self.robot.STATE_E_STOPPED_PRESSED:
                print("The robot did not home. Release the E-stop.")
            else:
                print("The robot did not home.")
            return False
        home = self.robot.getCurrentPosition_RobotCoords()
        if home is None:
            print(
                "The robot did not report its position. The user origin did not change."
            )
            return False
        if self.robot.getUserCoordsOffsets() != home:
            self.robot.setUserCoordsOffsets(home.x, home.y, home.z)
        self.update_limits()
        origin = self.robot.getUserCoordsOffsets()
        print(f"The robot is home. The user origin is {origin} in robot coordinates.")
        return True

    def home_hands(self, *names: str) -> Task:
        """Home the hands one after the other."""
        for name in names:
            self.stop_hand(name)
            self.hand_states[name] = HomingState.HOMING
        for name in names:
            hand = HANDS[name]
            print(f"The {name} hand goes to its home switch.")
            while not self.stepper.getStepperStatus(hand.stepper_number).stopped:
                yield
            self.stepper.moveToHomeInStepsNonBlocking(
                hand.stepper_number,
                clock_config.HAND_HOMING_DIRECTION,
                hand.max_speed,
                int(1.25 * hand.steps_per_revolution),
            )
            while (
                state := self.stepper.getStepperHomingState(hand.stepper_number)
            ) == HomingState.HOMING:
                yield
            # The home move sets the acceleration to the speed of the home move. Restore
            # it.
            self.stepper.setAccelerationInStepsPerSecondPerSecond(
                hand.stepper_number, hand.acceleration
            )
            self.hand_states[name] = state
            if state == HomingState.HOME_OK:
                print(f"The {name} hand is home.")
            else:
                print(f"The {name} hand did not find its home switch.")

    def feeder_up(self, number: int) -> Task:
        """Lower the lift, push a block onto it and raise it. Wait for each sensor."""
        feeder = self.feeders[number]
        side = solenoid_config.FEEDER_SIDE_SOLENOIDS[number]
        up = solenoid_config.FEEDER_UP_SOLENOIDS[number]
        if feeder.readExit():
            print(f"Feeder {number} already has a block at the top.")
            return
        print(f"Feeder {number} lowers its lift.")
        self.solenoid.switchDriverOnOrOff(up, False)
        self.solenoid.switchDriverOnOrOff(side, False)
        yield from wait(FEEDER_LOWER_TIME_IN_SEC)
        if not feeder.readFeed_2():
            if not feeder.readFeed_1():
                print(f"Feeder {number} has no block.")
                return
            self.solenoid.switchDriverOnOrOff(side, True)
            while not feeder.readFeed_2():
                yield
        self.solenoid.switchDriverOnOrOff(up, True)
        while not feeder.readExit():
            yield
        self.solenoid.switchDriverOnOrOff(side, False)
        print(f"Feeder {number} is up.")

    def feeder_down(self, number: int) -> None:
        task = self.tasks.pop(f"feeder {number}", None)
        if task is not None:
            task.close()
        self.solenoid.switchDriverOnOrOff(
            solenoid_config.FEEDER_UP_SOLENOIDS[number], False
        )
        self.solenoid.switchDriverOnOrOff(
            solenoid_config.FEEDER_SIDE_SOLENOIDS[number], False
        )
        print(f"Feeder {number} is down.")

    def where(self) -> None:
        if self.robot.getRobotStatus() == self.robot.STATE_NOT_READY:
            print(MENU_OPEN_MESSAGE)
        elif (position := self.robot.getCurrentPosition()) is None:
            print("robot   position unknown. Type home robot.")
        else:
            radius = math.hypot(position.x, position.y)
            x, y, z = position
            print(
                f"robot   Position(x={x:.1f}, y={y:.1f}, z={z:.1f})   r={radius:.1f} mm"
            )
        for name, hand in HANDS.items():
            if self.hand_states[name] == HomingState.HOME_OK:
                steps = self.stepper.getCurrentPositionInSteps(hand.stepper_number)
                print(f"{name:7} {steps} steps")
            elif self.hand_states[name] == HomingState.HOMING:
                print(f"{name:7} waits for its home move to finish")
            else:
                print(f"{name:7} needs a home move. Type home {name}.")

    # ---------------------------------------------------------------------------------
    #                                     Jog
    # ---------------------------------------------------------------------------------

    def jog(self, joystick: Joystick) -> None:
        x = joystick.deflection(JOYSTICK_X_AXIS)
        if self.control == "robot":
            # The stick reads negative when you push it forward, so flip it. Forward
            # moves the robot away from you, or up while you hold the trigger.
            forward = -joystick.deflection(JOYSTICK_Y_AXIS)
            if joystick.pressed(JOYSTICK_Z_BUTTON):
                stick = np.array([x, 0.0, forward])
            else:
                stick = np.array([x, forward, 0.0])
            # Scale a diagonal push to length 1, so the head never moves faster than the
            # jog speed
            stick /= max(1.0, float(np.linalg.norm(stick)))
            self.jog_robot(stick * self.jog_speeds["robot"])
        else:
            self.jog_hand(self.control, x)

    def jog_robot(self, velocity: np.ndarray) -> None:
        """
        Queue short waypoints ahead of the robot. The board slows only when the last
        waypoint is closer than its stop distance. So the motion stays smooth while new
        waypoints arrive.
        """
        stick_speed = float(np.linalg.norm(velocity))
        rising = stick_speed > self.last_stick_speed
        self.last_stick_speed = stick_speed
        if stick_speed == 0:
            self.stop_robot_jog()
            self.warning = None
            return
        if "clock" in self.tasks:
            if velocity[2] <= 0:
                self.stop_robot_jog()
                self.warn(
                    "Wait until the hand home moves finish. Until then the robot can"
                    " only move up."
                )
                return
            velocity = velocity * [0, 0, 1]
        robot = self.robot
        state, buffer_full = robot.getRobotStatusWithWaypointBufferFullFlg()
        if state not in (
            robot.STATE_STOPPED,
            robot.STATE_PREPARING_TO_MOVE,
            robot.STATE_MOVING,
        ):
            self.goal = None
            if state == robot.STATE_E_STOPPED_PRESSED:
                self.warn("The E-stop is down. Release it, then type home robot.")
            elif state == robot.STATE_NOT_READY:
                self.warn(MENU_OPEN_MESSAGE)
            else:
                self.warn("The robot needs a home move. Type home robot.")
            return
        reported = robot.getCurrentPosition()
        if reported is None:
            return
        position = np.array(reported)
        stick_direction = velocity / float(np.linalg.norm(velocity))
        moving = state != robot.STATE_STOPPED
        # The board can read as stopped for a moment while new waypoints wait in its
        # queue. So only two stopped reads with no waypoint between them show that a
        # robot away from its last waypoint rests.
        settled = not moving and self.stopped_at_last_read
        self.stopped_at_last_read = not moving
        gap = None if self.last_sent is None else math.dist(position, self.last_sent)

        if moving:
            # The board plans a smooth path only inside its queue. A sharp turn queues
            # a second lead, so the robot coasts longer. So stop the robot, and wait
            # until it is at rest.
            sharp_turn = self.move_direction is None or float(
                np.dot(stick_direction, self.move_direction)
            ) < math.cos(math.radians(MAX_TURN_IN_DEGREES))
            if sharp_turn:
                self.stop_robot_jog()
                return
            # A new push with few waypoints left gives a stop at each new waypoint. So
            # wait until the robot stops. The robot can be on its way to a travel limit
            # here, so do not stop it early.
            short_queue = (
                gap is None or gap < (BOARD_FIXED_WAYPOINTS + 1) * self.last_segment
            )
            if self.goal is None and short_queue:
                return
            if self.goal is None:
                # Go on from the last waypoint, so the robot never reverses
                self.goal = position if self.last_sent is None else self.last_sent
        elif gap is not None and gap >= MIN_SEGMENT_IN_MM and not settled:
            # The robot stopped away from its last waypoint. The board menu moved it,
            # the board dropped a waypoint, or new waypoints still wait in the board's
            # queue. Read the robot again in the next loop.
            return
        elif rising:
            # A push rises over a few loops. Wait until it stops its rise, or the whole
            # lead goes at the first slow speed.
            return
        else:
            # The robot rests. Queue the whole lead before it starts, so the board plans
            # one smooth start.
            self.goal = position
            self.move_direction = stick_direction

        part = self.free_velocity(self.goal, velocity)
        if part is None:
            self.goal = None
            self.warn(
                "The robot cannot move that way. It is at a travel limit or the edge of"
                " its reach. Near home it must move down before it can move sideways."
            )
            return
        self.warning = None
        if buffer_full:
            return
        direction = part / float(np.linalg.norm(part))
        speed = max(float(np.linalg.norm(part)), MIN_ROBOT_JOG_SPEED_IN_MM_PER_SEC)
        segment = max(MIN_SEGMENT_IN_MM, speed * SEGMENT_TIME_IN_SEC)
        stop_distance = (
            STOP_DISTANCE_MARGIN
            * speed
            * speed
            / (2 * CARRIAGE_ACCELERATION_IN_MM_PER_SEC_SQUARED)
        )
        if speed < SLOW_JOG_SPEED_IN_MM_PER_SEC:
            lead = 2 * segment + stop_distance
        else:
            lead = (BOARD_FIXED_WAYPOINTS + 2) * segment + stop_distance

        # Queue waypoints until the last one is the lead away from the robot. If the
        # robot lags, the jog waits for it.
        if not moving:
            robot.bufferWaypointsBeforeStartingToMove(True)
        try:
            for _ in range(math.ceil(lead / segment) + 1):
                if math.dist(self.goal, position) >= lead:
                    break
                target = self.goal + direction * segment
                point = np.clip(target, self.low, self.high)
                if not self.reachable(point) or not self.send_waypoint(point, speed):
                    break
                self.goal = point
                if not np.array_equal(point, target):
                    # A travel limit shortened the move. The next loop drops that part
                    # of the velocity.
                    break
        finally:
            if not moving:
                robot.bufferWaypointsBeforeStartingToMove(False)

    def stop_robot_jog(self) -> None:
        """
        Slow the robot to a stop and drop the waypoints it has left. This does not wait
        until the robot is at rest. It sends nothing if the jog sent no waypoint since
        the last stop.
        """
        self.goal = None
        if self.last_sent is None or not self.can_stop_robot:
            return
        try:
            self.robot.stop()
        except DPiCommunicationError:
            self.can_stop_robot = False
            print(
                "The robot board did not answer the stop command, so the robot travels"
                " further after you release the stick. The board needs newer DPi_Robot"
                " firmware. See docs/setup.md."
            )
            return
        # The robot stops before its last waypoint, so the next push starts from the
        # robot's position
        self.last_sent = None

    def free_velocity(
        self, start: np.ndarray, velocity: np.ndarray
    ) -> np.ndarray | None:
        """
        The part of the velocity that can move the robot from start. Drop each axis that
        pushes into a travel limit, or is within MIN_SEGMENT_IN_MM of it. The board
        drops a waypoint it cannot reach. So if the whole move is out of reach, try each
        axis alone: Z first, then X, then Y. Then the robot slides along the edge of its
        reach. Return None if no part can move.
        """
        # Allow 1e-6 mm for float error, so a point exactly MIN_SEGMENT_IN_MM from a
        # limit counts as at the limit
        margin = MIN_SEGMENT_IN_MM + 1e-6
        into_limit = ((start <= self.low + margin) & (velocity < 0)) | (
            (start >= self.high - margin) & (velocity > 0)
        )
        velocity = np.where(into_limit, 0.0, velocity)
        for part in (
            velocity,
            velocity * [0, 0, 1],
            velocity * [1, 0, 0],
            velocity * [0, 1, 0],
        ):
            speed = float(np.linalg.norm(part))
            if speed == 0:
                continue
            step = max(MIN_SEGMENT_IN_MM, speed * SEGMENT_TIME_IN_SEC)
            point = np.clip(start + part / speed * step, self.low, self.high)
            if self.reachable(point):
                return part
        return None

    def reachable(self, point: np.ndarray) -> bool:
        """
        The board's inverse kinematics check. Each carriage must stay between the top of
        its tower (0) and ROBOT_MAX_JOINT_POSITION_IN_MM below it. dpeaDPi sends the
        point in 0.1 mm units, so this rounds it the same way.
        """
        x, y, z = np.round(point, 1) + self.origin
        for tower_x, tower_y in TOWERS:
            height_squared = (
                robot_config.ROBOT_ARM_LENGTH_IN_MM**2
                - (tower_x - x) ** 2
                - (tower_y - y) ** 2
            )
            if height_squared < 0:
                return False
            carriage = math.sqrt(height_squared) + z
            if not -robot_config.ROBOT_MAX_JOINT_POSITION_IN_MM <= carriage <= 0:
                return False
        return True

    def send_waypoint(self, point: np.ndarray, speed: float) -> bool:
        """
        Send a waypoint. Skip a point closer than MIN_SEGMENT_IN_MM to the last waypoint
        sent. Return False only if the driver refused the waypoint.
        """
        # Allow 1e-6 mm for float error. A step of exactly MIN_SEGMENT_IN_MM can measure
        # as 0.19999 mm.
        if (
            self.last_sent is not None
            and math.dist(point, self.last_sent) < MIN_SEGMENT_IN_MM - 1e-6
        ):
            return True
        x, y, z = (float(value) for value in point)
        try:
            self.robot.addWaypoint(x, y, z, speed)
        except ValueError as error:
            print(f"The robot did not take the waypoint: {error}")
            self.goal = None
            return False
        if self.last_sent is not None:
            self.last_segment = math.dist(point, self.last_sent)
        self.last_sent = point
        self.stopped_at_last_read = False
        return True

    def jog_hand(self, name: str, deflection: float) -> None:
        """
        Keep the hand's target a little ahead of it. If the tool stops, the hand stops
        within that lead.
        """
        hand = HANDS[name]
        if deflection == 0:
            self.stop_hand(name)
            self.warning = None
            return
        if self.hand_states[name] == HomingState.HOMING:
            self.warn(f"Wait until the {name} hand home move finishes.")
            return
        if self.hand_states[name] != HomingState.HOME_OK:
            self.warn(f"The {name} hand needs a home move. Type home {name}.")
            return
        rate = abs(deflection) * self.jog_speeds[name] * hand.steps_per_revolution / 360
        rate = min(max(rate, 1.0), hand.max_speed)
        current = max(
            rate,
            abs(self.stepper.getCurrentVelocityInStepsPerSecond(hand.stepper_number)),
        )
        lead = (
            math.ceil(
                rate * HAND_LEAD_TIME_IN_SEC
                + current * current / (2 * hand.acceleration)
            )
            + 1
        )
        position = self.stepper.getCurrentPositionInSteps(hand.stepper_number)
        self.stepper.setSpeedInStepsPerSecond(hand.stepper_number, rate)
        self.stepper.moveToAbsolutePositionInSteps(
            hand.stepper_number, position + int(math.copysign(lead, deflection)), False
        )
        self.hand_moving[name] = True

    def stop_hand(self, name: str) -> None:
        if self.hand_moving[name]:
            self.stepper.decelerateToAStop(HANDS[name].stepper_number)
            self.hand_moving[name] = False


def make_boards() -> tuple[
    RobotDriver, StepperDriver, SolenoidDriver, list[ClockNBlockDriver]
]:
    feeders: list[ClockNBlockDriver] = [DPiClockNBlock() for _ in range(FEEDER_COUNT)]
    return DPiRobot(), DPiStepper(), DPiSolenoid(), feeders


def make_simulated_boards() -> tuple[
    RobotDriver, StepperDriver, SolenoidDriver, list[ClockNBlockDriver]
]:
    from dpeaDPi.simulation import (
        HomeSwitchWindow,
        SimState,
        SimulatedDPiClockNBlock,
        SimulatedDPiRobot,
        SimulatedDPiSolenoid,
        SimulatedDPiStepper,
        WallClock,
    )

    state = SimState(WallClock())
    stepper = SimulatedDPiStepper(state, clock_config.CLOCK_STEPPER_BOARD_NUMBER)
    # Put each home switch a third of a turn from the start position of its hand, so
    # each hand travels before it finds its switch
    for hand in HANDS.values():
        start = hand.steps_per_revolution // 3
        window = HomeSwitchWindow(
            start=start, end=start + 50, period=hand.steps_per_revolution
        )
        stepper.controls.set_home_switch_window(hand.stepper_number, window)
    feeders: list[ClockNBlockDriver] = [
        SimulatedDPiClockNBlock(state, number) for number in range(FEEDER_COUNT)
    ]
    robot = SimulatedDPiRobot(state, robot_config.ROBOT_BOARD_NUMBER)
    solenoid = SimulatedDPiSolenoid(state, solenoid_config.SOLENOID_BOARD_NUMBER)
    return robot, stepper, solenoid, feeders


def ignore_exit_signals() -> None:
    """Ignore Ctrl-C, a hangup and a kill, so that stop() runs to the end."""
    for signal_number in (signal.SIGINT, signal.SIGHUP, signal.SIGTERM):
        signal.signal(signal_number, signal.SIG_IGN)


def exit_on_signal(signal_number: int, _frame: object) -> None:
    # Ignore the signals first. A second signal must not stop the exit before stop().
    ignore_exit_signals()
    sys.exit(128 + signal_number)


def main() -> None:
    parser = argparse.ArgumentParser(description="Teach ClockNBlock its saved points.")
    parser.add_argument(
        "--sim",
        action="store_true",
        help="use the dpeaDPi simulators instead of the boards",
    )
    args = parser.parse_args()
    # Show each message at once, also when the output goes to a pipe such as tee
    if isinstance(sys.stdout, io.TextIOWrapper):
        sys.stdout.reconfigure(line_buffering=True)
    # A closed terminal or a kill exits through finally, so stop() runs
    for signal_number in (signal.SIGHUP, signal.SIGTERM):
        signal.signal(signal_number, exit_on_signal)

    teacher = Teacher(*(make_simulated_boards() if args.sim else make_boards()))
    try:
        # The terminal goes to cbreak mode before the home moves, so keys typed while
        # the robot homes go to the line editor
        with CommandReader() as commands:
            teacher.start()
            print(HELP)
            teacher.run(Joystick(JOYSTICK_PATTERN), commands)
    except KeyboardInterrupt:
        pass
    except DPiCommunicationError as error:
        # The notes can name the fix, such as the firmware to flash
        print(
            f"A board did not answer: {error}",
            *getattr(error, "__notes__", []),
            sep="\n",
        )
        sys.exit(1)
    finally:
        # A signal can arrive while the handlers change. stop() must still run.
        try:
            ignore_exit_signals()
        finally:
            teacher.stop()


if __name__ == "__main__":
    main()
