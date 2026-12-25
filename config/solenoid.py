"""
DPiSolenoid board wiring. The magnet on the robot head and the feeder pistons all run on
this board.
"""

from dpeaDPi import BoardNumber
from dpeaDPi.specs.solenoid import SolenoidDriverNumber

SOLENOID_BOARD_NUMBER: BoardNumber = 0

# Robot head. True turns the magnet on.
MAGNET_SOLENOID: SolenoidDriverNumber = 11
ROTATION_SOLENOID: SolenoidDriverNumber = 10

# Feeder pistons, in feeder order 0 to 3. The side piston pushes a block over onto the
# lift. The up piston raises the lift.
FEEDER_SIDE_SOLENOIDS: tuple[SolenoidDriverNumber, ...] = (6, 4, 9, 0)
FEEDER_UP_SOLENOIDS: tuple[SolenoidDriverNumber, ...] = (7, 3, 8, 1)
