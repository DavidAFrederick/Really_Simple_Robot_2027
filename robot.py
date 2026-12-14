#!/usr/bin/env python3

import wpilib
from wpilib import DriverStationDisplay   
from wpimath.units import inches_to_meters

from commands2 import Command, CommandScheduler, TimedCommandRobot
from commands2.button import JoystickButton

from led_subsystem import LEDSubsystem
from led_command import LEDCommand
from drivetrain_subsystem import DriveTrain
from teleop_drive_command import TeleopDrive
from one_button_drive_command import DriveShortDistance
from arm_subsystem import Arm
from arm_command import ArmCommand

# - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -

class myrobot(TimedCommandRobot):
    """Main robot class"""

    def __init__(self):          # This is the new "robotInit"
        """Robot-wide initialization code should go here"""

        ### Suppress watchdog warning in simulation
        period = 0.1 if wpilib.RobotBase.is_simulation() else 0.02
        super().__init__(period)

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

        # Ensure the display is in default Line mode
        DriverStationDisplay.set_mode(DriverStationDisplay.Mode.LINE)

        self.arm = Arm()
        self.arm.set_default_command(ArmCommand(self.arm, self.leftstick))

    def robot_periodic(self) -> None:


        ## >>> How to use the Display feature of the 2027 Drivers Station  (and similation)
        # 1. Add key/caption-based lines (replaces previous line with the same caption before update_lines() is called)
        DriverStationDisplay.add_data("Battery", f"Voltage: {wpilib.RobotController.get_battery_voltage():.2f}V")
        DriverStationDisplay.add_data("Status", "Robot Running")
        # 3. Flush all queued lines to the Driver Station Display window
        DriverStationDisplay.update_lines()

# - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -
    def getAutonomousCommand(self) -> Command:
        return DriveShortDistance(self.drivetrainSubSys)

    def autonomous_init(self):
        """Called when autonomous mode is enabled"""

        self._auto_command = self.getAutonomousCommand()
        if self._auto_command is not None:
           self._auto_command.schedule()
        
        CommandScheduler.get_instance().remove_default_command(self.drivetrainSubSys)

    def autonomous_periodic(self):
        pass

# - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -
    def teleop_init(self):
        pass

    def teleop_periodic(self):
       """Called when operation control mode is enabled"""
       pass

# - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -

