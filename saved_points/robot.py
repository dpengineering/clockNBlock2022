"""
Robot constants. These should be all the positions and measurements the robot needs.
They are in the User Coordinate System where the (0, 0, 0) is set to the home position of the robot.
That means all the Z values should be negative. The initialization state sets this origin on the board with
setUserCoordsOffsets(). See config/robot.py.

All points are measured from the tip of the magnet, with the magnet piece all the way down (extended) and no
block on it. The tip touches the top of the thing we measure: the build surface, the top of a block or the top
of a hand. The motion planning adds the block side length when it carries a block. It also handles offsets
like the size of the head.
"""
from dpeaDPi.specs.robot import Position


# Build sites will have an inner position and an outer position.
# This is because the build site might not be totally flat and level, while we could sample a lot more
# points, two is probably enough. This also gives us the working area for each build site. We can possibly
# also build on feeders so those are here too. The measurements are taken with the hands totally out of the way.
# INNER is the end of the usable strip closest to the center of the clock. OUTER is the far end.
ROBOT_TWELVE_O_CLOCK_BUILD_SITE_INNER_POSITION: Position =
ROBOT_TWELVE_O_CLOCK_BUILD_SITE_OUTER_POSITION: Position =

ROBOT_THREE_O_CLOCK_BUILD_SITE_INNER_POSITION: Position =
ROBOT_THREE_O_CLOCK_BUILD_SITE_OUTER_POSITION: Position =

ROBOT_SIX_O_CLOCK_BUILD_SITE_INNER_POSITION: Position =
ROBOT_SIX_O_CLOCK_BUILD_SITE_OUTER_POSITION: Position =

ROBOT_NINE_O_CLOCK_BUILD_SITE_INNER_POSITION: Position =
ROBOT_NINE_O_CLOCK_BUILD_SITE_OUTER_POSITION: Position =


# Feeder Positions. INNER and OUTER mean the same as for the build sites.
ROBOT_FEEDER_ZERO_INNER_POSITION: Position =
ROBOT_FEEDER_ZERO_OUTER_POSITION: Position =

ROBOT_FEEDER_ONE_INNER_POSITION: Position =
ROBOT_FEEDER_ONE_OUTER_POSITION: Position =

ROBOT_FEEDER_TWO_INNER_POSITION: Position =
ROBOT_FEEDER_TWO_OUTER_POSITION: Position =

ROBOT_FEEDER_THREE_INNER_POSITION: Position =
ROBOT_FEEDER_THREE_OUTER_POSITION: Position =

# Where the robot goes to pickup its next block
ROBOT_FEEDER_ZERO_PICKUP_POSITION: Position =
ROBOT_FEEDER_ONE_PICKUP_POSITION: Position =
ROBOT_FEEDER_TWO_PICKUP_POSITION: Position =
ROBOT_FEEDER_THREE_PICKUP_POSITION: Position =


# Robot Z where the magnet tip touches the top of each hand
MINUTE_HAND_Z_HEIGHT_IN_MM: float =
HOUR_HAND_Z_HEIGHT_IN_MM: float =


# Robot mechanical shape
# The head is a non-regular hexagon. This is the distance from the center of the magnet to the farthest
# corner of the head. The planner treats the head as a circle with this radius.
ROBOT_HEAD_RADIUS_IN_MM: float =
# How far the bottom of the head sits above the tip of the magnet, with the magnet piece all the way down.
# The planner needs it because the head passes over a neighbor block when the robot places a block beside it.
ROBOT_HEAD_BOTTOM_ABOVE_MAGNET_TIP_IN_MM: float =


# Travel limit. The board's travel limits reach past the enclosure walls. The enclosure is a regular hexagon, so
# the planner keeps the magnet tip inside the circle that touches the middle of all six walls.
# The head stops the robot before the tip reaches the wall, so this distance already
# leaves room for the head. Do not subtract the head radius.
# If the robot is not centered in the enclosure, measure two opposite walls and keep the smaller distance.
ROBOT_MAX_TRAVEL_RADIUS_IN_MM: float =