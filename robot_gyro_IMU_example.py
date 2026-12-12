## FILENAME:  robot_gyro_IMU_example.py

import math
import wpilib
import wpilib.simulation
from wpimath import Rotation2d
import telemetry  # Replaces SmartDashboard in WPILib 2027


class MyRobot(wpilib.TimedRobot):
    def __init__(self) -> None:
        super().__init__()         # Call the parent's (Super) initialization function

        # 1. Initialize the Systemcore onboard IMU with its physical mount orientation
        self.imu = wpilib.OnboardIMU(wpilib.OnboardIMU.MountOrientation.FLAT)

        # 2. Initialize the simulation wrapper (no constructor arguments needed)
        self.imu_sim = wpilib.simulation.OnboardIMUSim()

        # Optional: Field2d widget to visualize heading in the Simulation GUI / Glass
        self.field = wpilib.Field2d()
        # Publish Field2d to the 2027 Telemetry system
        telemetry.log("Field", self.field)

        # Track simulated state
        self.sim_yaw_rad = 0.0

    def robot_periodic(self) -> None:
        # Read values from the IMU (returns radians and meters/sec^2 in 2027)
        yaw_rad = self.imu.get_angle_z()
        accel_x = self.imu.get_accel_x()

        print(f"yaw_rad:{yaw_rad:7.3f}    accel_x:{accel_x:7.3f}")

        # Publish to SmartDashboard / NetworkTables

        telemetry.log("/IMU/Yaw (deg)", math.degrees(yaw_rad))
        telemetry.log("IMU Accel X (m/s^2)", accel_x)

        # Update robot heading on the Field2d widget
        self.field.set_robot_pose(2.0, 2.0, Rotation2d(yaw_rad))
        telemetry.log("Field", self.field)

    def simulation_periodic(self) -> None:
        # Simulate rotating at 0.5 radians per second (~28.6 deg/s)
        # angular_velocity = 0.5  # rad/s
        angular_velocity = 1.5  # rad/s
        dt = 0.02  # 20ms default loop period

        self.sim_yaw_rad += angular_velocity * dt

        # Feed simulated values into OnboardIMUSim (expects radians, rad/s, and m/s^2)
        self.imu_sim.set_yaw(self.sim_yaw_rad)
        self.imu_sim.set_angle_z(self.sim_yaw_rad)
        self.imu_sim.set_gyro_rate_z(angular_velocity)
        self.imu_sim.set_accel_x(0.0)
        self.imu_sim.set_accel_y(0.0)
        self.imu_sim.set_accel_z(9.81)
