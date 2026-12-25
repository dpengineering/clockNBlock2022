"""
DPiRobot board settings for the linear delta robot. These come from CAD, the belts and
the motor drivers. They are not taught. The initialization state sends them to the board
on every startup. Then it homes the robot and sets the user origin to the home position
with setUserCoordsOffsets().

Each group names the DPiRobot setter that takes its values.
"""

from dpeaDPi import BoardNumber
from dpeaDPi.DPiRobot import DPiRobot
from dpeaDPi.specs.robot import (
    MotorDriverType,
    RobotHomingMethod,
    RobotMicrostepping,
    RobotType,
)

# setBoardNumber, setRobotType
ROBOT_BOARD_NUMBER: BoardNumber = 0
ROBOT_TYPE: RobotType = DPiRobot.ROBOT_TYPE_LINEAR_DELTA

# Travel limits: setRobotMinMaxX, setRobotMinMaxY, setRobotMinMaxZ
# These are in the Robot Coordinate System, not the User Coordinate System. The board
# checks them after it adds the user offsets. Home is at Z -1203.8 here, so a user Z is
# the robot Z + 1203.8. The board silently drops any waypoint outside these limits.
ROBOT_MIN_X_IN_MM: float = -610
ROBOT_MAX_X_IN_MM: float = 610
ROBOT_MIN_Y_IN_MM: float = -610
ROBOT_MAX_Y_IN_MM: float = 610
ROBOT_MIN_Z_IN_MM: float = -1480.8
ROBOT_MAX_Z_IN_MM: float = -1203.8

# setRobotDefaultAcceleration, setRobotDefaultJunctionDeviation
ROBOT_DEFAULT_ACCELERATION_IN_STEPS_PER_SEC_SQUARED: float = 12800
ROBOT_DEFAULT_JUNCTION_DEVIATION: float = 32

# setHomingMethod, setHomingSpeed, setMaxHomingDistanceDegOrMM
ROBOT_HOMING_METHOD: RobotHomingMethod = DPiRobot.HOMING_METHOD_LIMIT_SWITCHES
ROBOT_HOMING_SPEED_IN_MM_PER_SEC: float = 50
ROBOT_MAX_HOMING_DISTANCE_IN_MM: float = 610

# Linear delta geometry: linDelta_SetStepsPerMM, linDelta_SetArmLength,
# linDelta_SetTowerAndEndEffectorRadius, linDelta_SetMaxJointPos
ROBOT_STEPS_PER_MM: float = 47.407
ROBOT_ARM_LENGTH_IN_MM: float = 1273.125
ROBOT_TOWER_RADIUS_IN_MM: float = 487.6
# Distance from the center of the head to the arm joints on the head. The kinematics use
# it. This is not the outline of the head.
ROBOT_END_EFFECTOR_RADIUS_IN_MM: float = 73.33
ROBOT_MAX_JOINT_POSITION_IN_MM: float = 610

# Motor drivers: motorDriver_SetDriverType, motorDriver_SetDriverMicrostepping,
# motorDriver_SetReverseStepDirectionFlag. teach.py sends these only while the motors
# are off. After you change one, power cycle the robot board.
ROBOT_MOTOR_DRIVER_TYPE: MotorDriverType = DPiRobot.MOTOR_DRIVER_TYPE_DM542T
ROBOT_MICROSTEPPING: RobotMicrostepping = 32
ROBOT_REVERSE_STEP_DIRECTION: bool = True
