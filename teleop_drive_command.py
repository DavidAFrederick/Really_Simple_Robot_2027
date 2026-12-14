import wpilib
from commands2 import Command
from drivetrain_subsystem import DriveTrain

# - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -

class TeleopDrive(Command):
    def __init__(self, drivetrain: DriveTrain, controller: wpilib.Joystick):
        self.drivetrain = drivetrain
        self.controller = controller
        self.add_requirements(self.drivetrain)
        print ("TeleOpDrive Command Instantiated  (Runs one time at command creation) +++++++++++++++++")

  # - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -

    def initialize(self):
        print ("TeleOpDrive Command Initialized  (Runs one time when command called) ==================")

    def execute(self):
        speed_reduction = 1.0
        # self.drivetrain.drive_teleop( (-self.controller.get_raw_axis(0) * speed_reduction), (-self.controller.get_raw_axis(1) * speed_reduction))
        self.drivetrain.drive_teleop( (self.controller.get_raw_axis(0) * speed_reduction), (-self.controller.get_raw_axis(1) * speed_reduction))
        # print (f"Forward:{-self.controller.get_raw_axis(0)}  Turn:{-self.controller.get_raw_axis(1)}")


    def isFinished(self) -> bool:
        return False
    
    def end(self, interrupted: bool):
        self.drivetrain.drive_teleop(0,0)

  # - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -
