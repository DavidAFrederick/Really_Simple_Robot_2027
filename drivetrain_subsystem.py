import wpilib
from commands2 import Subsystem, Command
import phoenix6
from phoenix6.controls import DutyCycleOut

# - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -
class DriveTrain(Subsystem):

    def __init__(self) -> None:
        super().__init__()         # Call the parent's (Super) initialization function
        

        canbus = phoenix6.CANBus("rio")  ### 2027 Change
        self.left_leader_motor = phoenix6.hardware.TalonFX(1, canbus).set_throttle
        self.right_leader_motor = phoenix6.hardware.TalonFX(2, canbus).set_throttle

        # Create control requests used by Phoenix Motors (Falcon 500)
        self.left_output = DutyCycleOut(0)
        self.right_output = DutyCycleOut(0)

        self.drive = wpilib.DifferentialDrive(self.left_leader_motor, self.right_leader_motor)


        self.drive.set_safety_enabled(False)

# - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -

    def drive_teleop(self, forward: float, turn: float):
       self.drive.arcade_drive(-forward, -turn)

# - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -
