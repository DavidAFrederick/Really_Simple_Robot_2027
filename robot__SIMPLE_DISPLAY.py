import wpilib
import telemetry
from wpimath import Pose2d

class Robot(wpilib.TimedRobot):
    # def robotInit(self) -> None:
    def __init__(self) -> None:
        super().__init__()       # Need to call parent

        # 1. Create the Field2d object
        self.field = wpilib.Field2d()

    # def robotPeriodic(self) -> None:
    def robot_periodic(self) -> None:
        # 2. Update the robot's pose on the field (replace with your odometry/pose estimator)
        current_pose = Pose2d(2.0, 3.0, 0.0) 
        # print (current_pose)
        self.field.set_robot_pose(current_pose)

        # 3. Log the Field2d object to Telemetry
        telemetry.log("Field", self.field)
