#      ******************************************************************
#      *                                                                *
#      *                 Trains robot using joystick                    *
#      *                                                                *
#      *            Arnav Wadhwa                     1/30/2023          *
#      *                                                                *
#      ******************************************************************
import math
from time import localtime

import numpy as np
import pygame
import os
from dpeaDPi.DPiRobot import DPiRobot
from dpeaDPi.DPiSolenoid import DPiSolenoid
from dpeaDPi.errors import DPiCommunicationError
from pydantic import ValidationError


class Training:

    # YOU CAN CRASH THE ROBOT WITH THIS, PLEASE DON'T DRIVE IT RECKLESSLY

    # Constants:
    maxZ = -1200
    minZ = -1500
    #
    # This program is intended to be used to "train" points that the robot can repeatedly go to
    # In order to save our points, we will write them to a text file so the user does not have to
    # manually write these locations down. Here we are creating a text file
    # and writing the time we are saving the locations.
    #
    locationsFile = open("locations", "a")
    t = localtime()
    locationsFile.write(f'Locations saved at {t.tm_hour}:{t.tm_min} \n')
    locationsFile.close()

    #
    # This program could be written using functional programming, however I have opted to use
    # Object-Oriented Programming as it is what I am used to.
    #
    # This is both the constructor and initialization method for our Training class
    # We first make pygame run in a headless configuration and then start our pygame project
    # Pygame is used to process the joystick inputs.
    # Then, we create, initialize, and home our DPiRobot.
    #
    def __init__(self):

        # allow ssh deploy with pygame (no screen)
        os.environ['SDL_VIDEODRIVER'] = "dummy"

        print("init pygame")
        pygame.init()
        pygame.joystick.init()
        self.joystick = pygame.joystick.Joystick(0)
        self.joystick.init()

        print("init solenoid board")
        self.dpiSolenoid = DPiSolenoid()
        self.dpiSolenoid.setBoardNumber(0)
        try:
            self.dpiSolenoid.initialize()
        except DPiCommunicationError:
            print("DPiSolenoid failed to initialize")
            exit(0)

        self.magnetVal = False
        self.rotateVal = False

        print("init robot")
        self.dpiRobot = DPiRobot()
        self.dpiRobot.setBoardNumber(0)
        try:
            self.dpiRobot.initialize()
        except DPiCommunicationError:
            print("DPiRobot failed to initialize")
            exit(0)
        print("homing robot")
        homingStatus = self.dpiRobot.homeRobot(True)
        print(f"robot homing status {homingStatus}")

        self.movementFlag = True
        self.pushVal = False

        self.stepSize = 5

    #
    # Get the axis (x, y, or z) of the joystick.
    # Returns a float from -1 to 1 of each joystick position
    # Raises ValueError if the given axis is not 'x', 'y', 'z', or 'all'
    #
    def get_axis(self, axis):

        # Ensures our axis is lowercase
        axis.lower()

        # Refreshes the joystick's current value
        self.refresh()

        if axis == "x":
            return self.joystick.get_axis(0)
        elif axis == "y":
            return self.joystick.get_axis(1)
        elif axis == "z":
            return self.joystick.get_axis(2)
        elif axis == "all":
            return self.joystick.get_axis(0), self.joystick.get_axis(1), self.joystick.get_axis(2)
        else:
            raise ValueError("Axis must be of type str and either 'x', 'y', or 'z'")

    #
    # Refreshes the current joystick value
    # Allows pygame to internally process events that we have given it
    # Doesn't need to be used if other event handlers are being used
    #
    @staticmethod
    def refresh():
        pygame.event.pump()

    #
    # Scales a value within a given range to its relative position in another range
    #
    @staticmethod
    def num_to_range(num, inMin, inMax, outMin, outMax):

        return outMin + (float(num - inMin) / float(inMax - inMin) * (outMax - outMin))

    #
    # Generates target waypoint and speed based on joystick output
    # The joystick returns a value between -1 and 1 based on the location0 it is in
    # That value is scaled to a range between 0 and 5 which corresponds to the distance the robot will move
    # Then, we represent our joystick values as a vector and calculate the magnitude
    #  of that vector. Then we take the magnitude and scale it from 0 to 100 to get our speed
    # Then, we return the waypoint and speed
    # Raises an exception if the getCurrentPosition() of the DPiRobot fails
    #
    def generate_waypoint(self):

        # Currently, stepSize is an arbitrary number, change it as you wish
        translateX = self.num_to_range(self.get_axis('x'), -1, 1, -self.stepSize, self.stepSize)
        translateY = self.num_to_range(self.get_axis('y'), 1, -1, -self.stepSize, self.stepSize)
        joystickZ = self.num_to_range(self.get_axis('z'), 1, -1, self.minZ, self.maxZ)

        if self.get_axis('x') == 0:
            translateX = 0
        if self.get_axis('y') == 0:
            translateY = 0

        # print(f'Translate X, Y: {translateX, translateY}')

        magnitude = math.sqrt(sum(pow(element, 2) for element in self.get_axis('all')))

        if magnitude == 0:
            magnitude = 1

        speed = self.num_to_range(magnitude, 0, math.sqrt(5), 0, 100)
        # The board refuses a speed under 0.1 mm/sec.
        speed = max(speed, 0.1)

        position = self.dpiRobot.getCurrentPosition()
        status = position is not None
        currentX, currentY, currentZ = position or (0, 0, 0)


        translateZ = joystickZ - currentZ

        if self.get_axis('z') == 0:
            translateZ = 0

        # Splits out Z steps into small amounts
        # print(f'translateZ: {translateZ}')
        if translateZ > 5:
            # One line way to get the sign of translateZ but honestly this is slow and
            # Not worth it at all
            # 3 * (translateZ/abs(translateZ))
            translateZ = 5
        elif translateZ < -5:
            translateZ = -5
        elif abs(translateZ) < 0.3:
            translateZ = 0

        if status:
            return translateX + currentX, translateY + currentY, currentZ + translateZ, speed
        else:
            raise Exception("Could not get current position from DPiRobot")

    #
    # Checks if the robot is at least 1 millimeter away from our target position
    # This ensures we don't overflow the waypoint queue
    #
    def ready_for_next_point(self, target: tuple) -> bool:
        # print(self.dpiRobot.getRobotStatus())
        position = self.dpiRobot.getCurrentPosition()
        status = position is not None
        currentX, currentY, currentZ = position or (0, 0, 0)
        if status:
            currentPos = currentX, currentY, currentZ
        else:
            raise Exception("Could not get current position from DPiRobot")

        return math.dist(currentPos, target) <= 1

    #
    # Adds the generated waypoint after the robot is close enough to the previous waypoint
    # Again, ensures that we don't overflow the queue with waypoints and "think" too far into the future
    # Returns the waypoint in order to be able to set it as a previous waypoint
    #
    def add_waypoint(self):
        if self.movementFlag:
            X, Y, Z, speed = self.generate_waypoint()
            self.dpiRobot.addWaypoint(X, Y, Z, speed)
            print(f"Moving to {X, Y, Z}")
        else:
            X, Y, Z, speed = 0, 0, 0, 0

        return (X, Y, Z), speed

    @staticmethod
    def cartesianToPolar(position: tuple):
        """Helper function to change cartesian coordinates to polar
        Args:
            position (tuple): Current robot position in cartesian plane
        Returns:
            r, theta, z (tuple (float)): Returns the polar coordinates that correspond to the cartesian coordinates
        """
        x, y, z = position
        # Convert to Polar Coords
        r = np.sqrt(x ** 2 + y ** 2)
        theta = np.arctan2(y, x)
        print(theta)
        theta = np.rad2deg(theta)
        print(theta)

        # Adjust for negative values
        if x < 0 < y:
            theta += 180
        elif x < 0 and y < 0:
            theta += 360
        elif y < 0 < x:
            theta += 360

        return r, theta, z

    #
    # Checks if we have pressed other buttons.
    # The trigger saves the location0 the robot is currently at
    # The middle button on the top of the joystick rehomes the robot
    #
    # Trigger: Saves the current position of the robot to a file
    # Button 2: Homes the robot
    # Button 3: Switches the magnet on or off
    # Button 4: Rotates the block
    # Button 5: Toggles whether the robot can move or not
    # Button 6: Extends all the pistons that push blocks up
    #    Useful for when you are training the pick-up locations.
    # Button 10: Reduces step size
    # Button 11: Increases step size
    def check_other_buttons(self):
        for event in pygame.event.get():
            if event.type == pygame.JOYBUTTONDOWN:
                if self.joystick.get_button(0):
                    position = self.dpiRobot.getCurrentPosition()
                    status = position is not None
                    x, y, z = position or (0, 0, 0)
                    r, theta, z = self.cartesianToPolar((x, y, z))
                    if status:
                        print("Write to file")
                        locationsFile = open("locations", "a")
                        name = input("What point is this? ")
                        locationsFile.write(f'{name}: ({r}, {theta}, {z} \n')
                        locationsFile.close()
                    else:
                        raise Exception("Could not get current position from DPiRobot")

                elif self.joystick.get_button(1):
                    print("Homing")
                    self.dpiRobot.homeRobot(True)

                elif self.joystick.get_button(2):
                    print("magnet")
                    self.dpiSolenoid.switchDriverOnOrOff(11, self.magnetVal)
                    self.magnetVal = not self.magnetVal

                elif self.joystick.get_button(3):
                    print("rotating")
                    self.dpiSolenoid.switchDriverOnOrOff(10, self.rotateVal)
                    self.rotateVal = not self.rotateVal

                elif self.joystick.get_button(4):
                    print("toggling movement")
                    self.movementFlag = not self.movementFlag

                elif self.joystick.get_button(5):
                    print('pushing pistons')
                    self.dpiSolenoid.switchDriverOnOrOff(7, self.pushVal)
                    self.dpiSolenoid.switchDriverOnOrOff(3, self.pushVal)
                    self.dpiSolenoid.switchDriverOnOrOff(8, self.pushVal)
                    self.dpiSolenoid.switchDriverOnOrOff(1, self.pushVal)
                    self.pushVal = not self.pushVal
                elif self.joystick.get_button(9):
                    print('reducing step size by 1')
                    self.stepSize = self.stepSize - 1
                    if self.stepSize < 1:
                        self.stepSize = 1
                elif self.joystick.get_button(10):
                    print('increasing step size by 1')
                    self.stepSize = self.stepSize + 1
                    if self.stepSize > 20:
                        self.stepSize = 20


# Runs our Objects loop
def main():

    # Creating out joystick object
    print("starting")
    joystick = Training()

    # Gets current location0 and saves it as our previous target.
    # This is for checking if we should add more waypoints to the buffer
    print("getting current position and setting previous target")
    position = joystick.dpiRobot.getCurrentPosition()
    status = position is not None
    currentX, currentY, currentZ = position or (0, 0, 0)
    print(f"Status: {status}: Location{currentX, currentY, currentZ}")
    previousTarget = currentX, currentY, currentZ
    print(f'Status: {status}, CurrentPos: {currentX}, {currentY}, {currentZ}')
    try:
        joystick.dpiRobot.addWaypoint(previousTarget[0], previousTarget[1], previousTarget[2], 100)
    except ValidationError:
        raise
    except ValueError:
        # The robot is not ready for waypoints, for example if homing failed. The loop below waits for it.
        pass
    # Loop through our Objects function
    while True:

        # First checks if we have inputted any more moves
        joystick.check_other_buttons()

        # If we are close enough to make our next move, do so now
        # print(f'Status: {joystick.dpiRobot.getRobotStatus()}')
        if joystick.dpiRobot.getRobotStatus() == 6:
            # Sets target to the point we are going to
            joystick.add_waypoint()
        # print(joystick.get_axis('all'))


if __name__ == "__main__":
    main()
