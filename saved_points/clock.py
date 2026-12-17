"""
This file stores all the saved points that the clock needs to know about. The clock has two hands and
the points for each hand (minute or hour) will be denoted as MINUTE_HAND_* or HOUR_HAND_*

Some of the points will seem redundant, but they are added because of possible manufacturing defects in the
machine.

For instance, the 12, 3, 6, 9 markings should be at 0, 90, 180, 270 degrees respectively, but they might
not be.

All step counts are raw steps from the hand's home switch. Home the hand first, then read the count.
Positive steps turn the hand clockwise (seen from above).
"""

# Minute hand constants
MINUTE_HAND_TWELVE_POSITION_IN_STEPS: int =
MINUTE_HAND_THREE_POSITION_IN_STEPS: int =
MINUTE_HAND_SIX_POSITION_IN_STEPS: int =
MINUTE_HAND_NINE_POSITION_IN_STEPS: int =

# Steps for one full turn of the hand.
MINUTE_HAND_STEPS_PER_REVOLUTION: float =


# This is the length from the center pivot of the minute hand to the tip of the minute hand
# This should honestly be measured from the 0,0 (X,Y) position of the robot instead of the actual
# Center of rotation of the minute hand because we only really care about avoiding the robot hitting
# the hands.
MINUTE_HAND_LENGTH_FROM_CENTER_IN_MM: float =
MINUTE_HAND_WIDTH_IN_MM: float =

# Hour hand constants
HOUR_HAND_TWELVE_POSITION_IN_STEPS: int =
HOUR_HAND_THREE_POSITION_IN_STEPS: int =
HOUR_HAND_SIX_POSITION_IN_STEPS: int =
HOUR_HAND_NINE_POSITION_IN_STEPS: int =

# Same as the minute hand
HOUR_HAND_STEPS_PER_REVOLUTION: float =

# Same as previous constant. Use the robot to measure the length of the hand
HOUR_HAND_LENGTH_FROM_CENTER_IN_MM: float =
HOUR_HAND_WIDTH_IN_MM: float =
