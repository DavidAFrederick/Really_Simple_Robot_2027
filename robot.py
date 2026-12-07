#!/usr/bin/env python3

import wpilib

from commands2 import Command, CommandScheduler, TimedCommandRobot
from commands2.button import JoystickButton

from led_subsystem import LEDSubsystem
from led_command import LEDCommand
from drivetrain_subsystem import DriveTrain
from teleop_drive_command import TeleopDrive
from one_button_drive_command import DriveShortDistance

### Adding to display field on simulation
import telemetry
import wpilib
from wpimath import Pose2d, Rotation2d

# - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -

class myrobot(TimedCommandRobot):
    """Main robot class"""

    def __init__(self):          # This is the new "robotInit"
        super().__init__()       # Need to call parent

        """Robot-wide initialization code should go here"""

        # Create a joystick object
        self.leftstick = wpilib.Joystick(0)

        # Create a drivetrain object
        self.drivetrainSubSys: DriveTrain = DriveTrain()
        self.drivetrainSubSys.set_default_command(TeleopDrive(self.drivetrainSubSys, self.leftstick))

        self.led = LEDSubsystem()
        self.led.set_default_command(LEDCommand(self.led))

        # Create a button object
        self.button_1 = JoystickButton(self.leftstick, 1)
        self.button_1.on_true(DriveShortDistance(self.drivetrainSubSys))

        ### Adding to display field on simulation

        # 1. Create the Field2d object
        self.field = wpilib.Field2d()
        
        # Optional: grab a dedicated telemetry table
        self.telemetry_table = telemetry.get_table("/Telemetry")

        ## DF: Added to display the field in the simulation - Not working yet
    def robot_periodic(self) -> None:
        # 2. Update the robot's pose (replace with your drivetrain odometry pose)
        current_pose = Pose2d(2.0, 3.0, Rotation2d.from_degrees(45))
        self.field.set_robot_pose(current_pose)

        # 3. Log the Field2d object via the 2027 telemetry API
        self.telemetry_table.log("/Telemetry/Field", self.field)

# - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -
    def getAutonomousCommand(self) -> Command:
        return DriveShortDistance(self.drivetrainSubSys)

    def autonomous_init(self):
        """Called when autonomous mode is enabled"""

        self._auto_command = self.getAutonomousCommand()
        if self._auto_command is not None:
           self._auto_command.schedule()
        
        CommandScheduler.getInstance().removeDefaultCommand(self.drivetrainSubSys)

    def autonomous_periodic(self):
        pass

# - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -
    def teleop_init(self):
        pass

    def teleop_periodic(self):
       """Called when operation control mode is enabled"""
       pass

# - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -


