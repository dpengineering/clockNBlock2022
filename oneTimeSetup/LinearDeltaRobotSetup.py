#      ******************************************************************
#      *                                                                *
#      *  One time setup of constants for ClockNBlock Linear Delta Arm  *
#      *                                                                *
#      *    Stan Reifel, Arnav Wadhwa, Brian Vesper     11/4/2022       *
#      *                                                                *
#      ******************************************************************

import math

from dpeaDPi import RobotDriver
from dpeaDPi.errors import DPiCommunicationError

# Constants:
robotType = 2  # DPiRobot.ROBOT_TYPE_LINEAR_DELTA
maxX = 610
minX = -610
maxY = 610
minY = -610
maxZ = -1203.8
minZ = -1480.8  # Changed from -1423
defaultAccel = 6400
defaultJunctDeviation = 32
homingSpeed = 50
maxHomingDistance = 610
stepsPerMM = 47.407
armLength = 1273.125
towerRadius = 487.6
endEffectorRadius = 73.33
maxArmPos = 610
microStepping = 32
reverseStepDirectionFlag = True

# Tower placement is fixed by the DPi_Robot firmware (Robot_LinDelta.cpp)
towerAnglesDegrees = (90, 210, 330)

# The firmware places the towers with these exact numbers, not with cos and sin of the angles
_SIN60 = 0.8660254037844386
_COS60 = 0.5


def configureRobot(dpiRobot: RobotDriver) -> None:
    dpiRobot.setRobotType(dpiRobot.ROBOT_TYPE_LINEAR_DELTA)

    dpiRobot.setRobotMinMaxX(minX, maxX)
    dpiRobot.setRobotMinMaxY(minY, maxY)
    dpiRobot.setRobotMinMaxZ(minZ, maxZ)

    dpiRobot.setRobotDefaultAcceleration(defaultAccel)
    dpiRobot.setRobotDefaultJunctionDeviation(defaultJunctDeviation)

    dpiRobot.setHomingMethod(dpiRobot.HOMING_METHOD_LIMIT_SWITCHES)
    dpiRobot.setHomingSpeed(homingSpeed)
    dpiRobot.setMaxHomingDistanceDegOrMM(maxHomingDistance)

    dpiRobot.linDelta_SetStepsPerMM(stepsPerMM)
    dpiRobot.linDelta_SetArmLength(armLength)

    dpiRobot.linDelta_SetTowerAndEndEffectorRadius(towerRadius, endEffectorRadius)
    dpiRobot.linDelta_SetMaxJointPos(maxArmPos)

    dpiRobot.motorDriver_SetDriverType(dpiRobot.MOTOR_DRIVER_TYPE_DM542T)
    dpiRobot.motorDriver_SetDriverMicrostepping(microStepping)
    dpiRobot.motorDriver_SetReverseStepDirectionFlag(reverseStepDirectionFlag)


def robotConfig() -> dict[str, float | bool]:
    """every constant of this file by its JSON name, for the session record and SYS.lcd"""
    return {
        "robotType": robotType,
        "minX": minX, "maxX": maxX, "minY": minY, "maxY": maxY, "minZ": minZ, "maxZ": maxZ,
        "stepsPerMM": stepsPerMM, "armLength": armLength, "towerRadius": towerRadius,
        "endEffectorRadius": endEffectorRadius, "maxArmPos": maxArmPos,
        "defaultAccel": defaultAccel, "junctionDeviation": defaultJunctDeviation, "homingSpeed": homingSpeed,
        "maxHomingDistance": maxHomingDistance, "microStepping": microStepping,
        "reverseStepDirection": reverseStepDirectionFlag,
    }


def _toWire(value: float) -> float:
    # The driver sends every coordinate rounded to 0.1 mm
    return round(value * 10.0) / 10.0


def _towers() -> tuple[tuple[float, float], ...]:
    virtualRadius = towerRadius - endEffectorRadius
    return (
        (0.0, virtualRadius),
        (-_SIN60 * virtualRadius, -_COS60 * virtualRadius),
        (_SIN60 * virtualRadius, -_COS60 * virtualRadius),
    )


def _armHeights(x: float, y: float) -> tuple[float, ...] | None:
    heights = []
    for towerX, towerY in _towers():
        alongX = towerX - x
        alongY = towerY - y
        armHeightSquared = armLength * armLength - alongX * alongX - alongY * alongY
        if armHeightSquared < 0:
            return None
        heights.append(math.sqrt(armHeightSquared))
    return tuple(heights)


def jointPositions(x: float, y: float, z: float) -> tuple[float, float, float] | None:
    """carriage positions in mm (0 at home, negative below), or None if a tower has no arm solution"""
    heights = _armHeights(x, y)
    if heights is None:
        return None
    return (heights[0] + z, heights[1] + z, heights[2] + z)


def ceilingZ(x: float, y: float) -> float | None:
    """highest Z the board accepts at this XY: min over towers of -sqrt(L^2 - d^2), capped at maxZ"""
    heights = _armHeights(x, y)
    if heights is None:
        return None
    return min(maxZ, min(-height for height in heights))


def floorZ(x: float, y: float) -> float | None:
    """lowest Z the board accepts at this XY: max over towers of -maxArmPos - sqrt(L^2 - d^2), capped at minZ"""
    heights = _armHeights(x, y)
    if heights is None:
        return None
    return max(minZ, max(-maxArmPos - height for height in heights))


def _motorSteps(point: tuple[float, float, float]) -> tuple[int, ...] | None:
    joints = jointPositions(*(_toWire(value) for value in point))
    if joints is None:
        return None
    # The firmware casts to int32_t, which truncates toward zero
    return tuple(int(stepsPerMM * joint) for joint in joints)


def movesAtLeastOneStep(start: tuple[float, float, float], end: tuple[float, float, float]) -> bool:
    """True if at least one carriage changes by a whole motor step (the truncated step count differs)"""
    startSteps = _motorSteps(start)
    endSteps = _motorSteps(end)
    if startSteps is None or endSteps is None:
        return True
    return startSteps != endSteps


def reachRefusal(x: float, y: float, z: float) -> str | None:
    """the plain reason the board would drop this point, or None if it is reachable"""
    x, y, z = _toWire(x), _toWire(y), _toWire(z)
    if not (minX <= x <= maxX and minY <= y <= maxY):
        return "outside the X/Y/Z limits"
    joints = jointPositions(x, y, z)
    if joints is None:
        return "no arm solution (too far out)"
    if not minZ <= z <= maxZ:
        return "outside the X/Y/Z limits"
    if any(joint > 0 for joint in joints):
        return f"above the reachable ceiling here (ceiling {ceilingZ(x, y):.1f}). Press s to jog down first."
    if any(joint < -maxArmPos for joint in joints):
        return f"below the reachable floor here (floor {floorZ(x, y):.1f})"
    return None


#
# The same checks the board makes before it silently drops a waypoint:
# X, Y, Z limits, an inverse kinematics solution, and every carriage between home and maxArmPos
#
def isReachable(x: float, y: float, z: float) -> bool:
    return reachRefusal(x, y, z) is None


def main():
    from dpeaDPi.DPiRobot import DPiRobot

    #
    # Up to 4 DPiRobot boards can be connected to a DPiNetwork.  Each board is addressed
    # (0 - 3) by configuring its jumpers.  If no jumpers are installed, the board number
    # is 0.  Note: After changing the jumpers, the board must be power-cycled.
    #

    #
    # In this example, we will be using board number 0
    #
    dpiRobot = DPiRobot()
    dpiRobot.setBoardNumber(0)

    # Initalize the robot to the default values, then the Delta Arm
    try:
        dpiRobot.initialize()
        configureRobot(dpiRobot)
    except DPiCommunicationError:
        print("Communication with the DPiRobot board failed.")
        return


# Run script
if __name__ == "__main__":
    main()
