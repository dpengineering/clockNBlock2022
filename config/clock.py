"""
DPiStepper board settings for the clock hands. These come from the motors, the gears and
the wiring.
"""

from dpeaDPi import BoardNumber
from dpeaDPi.specs.stepper import HomingDirection, StepperMicrostepping, StepperNumber

CLOCK_STEPPER_BOARD_NUMBER: BoardNumber = 0
CLOCK_MICROSTEPPING: StepperMicrostepping = 8

# Stepper driver numbers on the board
HOUR_HAND_STEPPER: StepperNumber = 0
MINUTE_HAND_STEPPER: StepperNumber = 1

# Nominal steps for one turn: 200 full steps x microstepping x gear ratio. The real
# values are a little different. These are only close enough for jog speeds and the
# homing distance.
HOUR_HAND_NOMINAL_STEPS_PER_REVOLUTION: int = 200 * CLOCK_MICROSTEPPING * 5
MINUTE_HAND_NOMINAL_STEPS_PER_REVOLUTION: int = 200 * CLOCK_MICROSTEPPING * 204

# Speed and acceleration limits.
HOUR_HAND_MAX_SPEED_IN_STEPS_PER_SEC: float = 4145
HOUR_HAND_ACCELERATION_IN_STEPS_PER_SEC_SQUARED: float = 1036
MINUTE_HAND_MAX_SPEED_IN_STEPS_PER_SEC: float = 20000
MINUTE_HAND_ACCELERATION_IN_STEPS_PER_SEC_SQUARED: float = 5000

# Both hands home in the positive (clockwise) direction
HAND_HOMING_DIRECTION: HomingDirection = 1
