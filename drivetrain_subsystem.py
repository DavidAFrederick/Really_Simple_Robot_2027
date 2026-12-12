#######
##  Problem to solve:  Simulated robot heading not changing 
#
#################



import wpilib
from commands2 import Subsystem, Command
import phoenix6
from phoenix6.controls import DutyCycleOut

from wpimath import Pose2d, Rotation2d
from wpimath import DifferentialDriveOdometry
from wpimath import DCMotor

from wpimath.units import inches_to_meters, lbs_to_kilograms

import wpilib.simulation

import telemetry  # Replaces SmartDashboard in WPILib 2027

from wpilib.simulation import OnboardIMUSim

# - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -
class DriveTrain(Subsystem):

    def __init__(self) -> None:
        super().__init__()         # Call the parent's (Super) initialization function

        # - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -  
        ### Initialize Falcon 500 or Kraken motors
        canbus = phoenix6.CANBus("can_s0")  ## CAN Buses enumerated as:  0-4
        self.left_motor = phoenix6.hardware.TalonFX(1, canbus)
        self.right_motor = phoenix6.hardware.TalonFX(2, canbus)

        # Create control requests used by Phoenix Motors (Falcon 500)
        self.left_output = DutyCycleOut(0)
        self.right_output = DutyCycleOut(0)

        self.drive = wpilib.DifferentialDrive(self.left_motor.set_throttle, self.right_motor.set_throttle)

        # - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - 
        # #### TEMPORARY to quiet down errors in simulation 
        self.drive.set_safety_enabled(False)   #### TEMPORARY to quiet down errors in simulation

        # - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -  
        ### Creating the drive motor shaft encoders 
        ### Likely different for Falcon 500 and Kraken.  This is code is for an old style quad encoder

        # 2. Sensors (Encoders & Gyro)
        self.left_encoder = wpilib.Encoder(0, 1)
        self.right_encoder = wpilib.Encoder(2, 3)

        # Set distance per pulse (e.g., 6-inch wheels, 360 CPR)   2 x pi x radius (in meters)
        wheel_circumference = 2 * 3.14159 * inches_to_meters(3.0)   
        
        self.left_encoder.set_distance_per_pulse(wheel_circumference / 360.0)
        self.right_encoder.set_distance_per_pulse(wheel_circumference / 360.0)

        # - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -  
        ### Gyro
        # 1. Initialize the 2027 SystemCore OnboardIMU
        self.gyro = wpilib.OnboardIMU(wpilib.OnboardIMU.MountOrientation.FLAT)

        # 2. Initialize the simulation wrapper (if running in sim)
        # if wpilib.RobotBase.is_simulation():
        #     self.gyro_sim = OnboardIMUSim()
        #     self.sim_yaw_radians = 0.0

        # if wpilib.RobotBase.is_simulation():
        #     self.imu_sim = wpilib.simulation.OnboardIMUSim()

        # - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -  
        #### Creating the position and rotation on the field
        # 3. Odometry & Field2d Visualization

        self.odometry = DifferentialDriveOdometry(
            # self.gyro.get_rotation_2d(),
            self.gyro.get_rotation2d(),
            self.left_encoder.get_distance(),   ## Setting up the initial position, likely zero
            self.right_encoder.get_distance(),  ## Reading the raw encoder value
            Pose2d(2.0, 2.0, Rotation2d()),     # Starting position on field (meters)
        )

        self.field = wpilib.Field2d()

        telemetry.log("Field", self.field)


        #####

        # # Wrap hardware sensors in simulation objects
        # self.left_encoder_sim = wpilib.simulation.EncoderSim(self.left_encoder)
        # self.right_encoder_sim = wpilib.simulation.EncoderSim(self.right_encoder)
        # # self.gyro_sim = wpilib.simulation.AnalogGyroSim(self.gyro)   #Gyro not supported

        # # Create the physics model for a standard KitBot / differential drive
        # self.drivetrain_sim = wpilib.simulation.DifferentialDrivetrainSim(
        #     DCMotor.neo(2),       # 2 NEO motors per side
        #     7.29,                 # Gear ratio (7.29:1)
        #     7.5,                  # Moment of inertia (kg m^2)
        #     60.0,                 # Robot mass (kg)
        #     inches_to_meters(3.0),  # Wheel radius (meters)
        #     inches_to_meters(27.0), # Track width (meters)   
        # )

        if wpilib.RobotBase.is_simulation():   ###  WPI Library does not support pure "simulation_init()"  This is a work around
            self.simulation_init()

        #####

# - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -

    def drive_teleop(self, forward: float, turn: float):
       self.drive.arcade_drive(-forward, -turn)

# - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -

    def simulation_init(self) -> None:     #  Not called by scheduler automatically
        print("Simulation Init ===================")

# - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -
        ## Create the simulated gyro
        self.imu_sim = wpilib.simulation.OnboardIMUSim()

# - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -
        # Create simulated encoder
        # Wrap hardware sensors in simulation objects
        self.left_encoder_sim = wpilib.simulation.EncoderSim(self.left_encoder)
        self.right_encoder_sim = wpilib.simulation.EncoderSim(self.right_encoder)
        # self.gyro_sim = wpilib.simulation.AnalogGyroSim(self.gyro)   #Gyro not supported

# - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -
        # Create the physics model for a standard KitBot / differential drive
        self.drivetrain_sim = wpilib.simulation.DifferentialDrivetrainSim(
            DCMotor.neo(2),       # 2 NEO motors per side
            7.29,                 # Gear ratio (7.29:1)
            7.5,                  # Moment of inertia (kg m^2)
            60.0,                 # Robot mass (kg)
            inches_to_meters(3.0),  # Wheel radius (meters)
            inches_to_meters(27.0), # Track width (meters)   
        )

# - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -
    def simulation_periodic(self) -> None:       #  Called by scheduler automatically

        # Feed motor voltages (-12V to +12V) into the physics simulator
        battery_voltage = wpilib.RobotController.get_battery_voltage()
        self.drivetrain_sim.set_inputs(        ### drivetrain
            self.left_motor.sim_state.motor_voltage * battery_voltage,
            self.right_motor.sim_state.motor_voltage * battery_voltage,
        )

        # Advance simulation by 20ms (0.02s)
        self.drivetrain_sim.update(0.02)

        # Update simulated sensors with physics results
        self.left_encoder_sim.set_distance(self.drivetrain_sim.get_left_position())
        self.left_encoder_sim.set_rate(self.drivetrain_sim.get_left_velocity())
        self.right_encoder_sim.set_distance(self.drivetrain_sim.get_right_position())
        self.right_encoder_sim.set_rate(self.drivetrain_sim.get_right_velocity())
        # self.gyro_sim.set_angle(-self.drivetrain_sim.get_heading().degrees())

        # - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -
        # Update the simulated Gyro

        # TEMPORARY
        # angular_velocity = 1.5  # rad/s
        # dt = 0.02  # 20ms default loop period

        # self.sim_yaw_rad += angular_velocity * dt


        # # Feed simulated values into OnboardIMUSim (expects radians, rad/s, and m/s^2)
        # self.imu_sim.set_yaw(self.sim_yaw_rad)
        # self.imu_sim.set_angle_z(self.sim_yaw_rad)
        # self.imu_sim.set_gyro_rate_z(angular_velocity)
        # self.imu_sim.set_accel_x(0.0)
        # self.imu_sim.set_accel_y(0.0)
        # self.imu_sim.set_accel_z(9.81)


        # - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -
        #### Update odometry from sensor readings
        pose = self.odometry.update(
            # Rotation2d(1.000000),
            self.gyro.get_rotation2d(),
            self.left_encoder.get_distance(),
            -self.right_encoder.get_distance(),     # Needed to negate to make the robot move forward
        )
        # Send the updated pose to the Field2d widget
        self.field.set_robot_pose(pose)
        telemetry.log("Field", self.field)   #### Display the robot on the field
        print (f"Pose:{pose}   Left Encoder:{self.left_encoder.get_distance()}  Right Encoder:{-self.right_encoder.get_distance()}")


# - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -

    # def simulation_init(self):    ####   DF:  this self represents the whole robot
        # # Wrap hardware sensors in simulation objects
        # self.left_encoder_sim = wpilib.simulation.EncoderSim(self.left_encoder)
        # self.right_encoder_sim = wpilib.simulation.EncoderSim(self.right_encoder)
        # # self.gyro_sim = wpilib.simulation.AnalogGyroSim(self.gyro)   #Gyro not supported

        # # Create the physics model for a standard KitBot / differential drive
        # self.drivetrain_sim = wpilib.simulation.DifferentialDrivetrainSim(
        #     DCMotor.neo(2),       # 2 NEO motors per side
        #     7.29,                 # Gear ratio (7.29:1)
        #     7.5,                  # Moment of inertia (kg m^2)
        #     60.0,                 # Robot mass (kg)
        #     inches_to_meters(3.0),  # Wheel radius (meters)
        #     inches_to_meters(27.0), # Track width (meters)   
        # )
        # print (f"simulation_init in subsystem")

# # - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -

#     def simulation_periodic(self):
#         # Feed motor voltages (-12V to +12V) into the physics simulator
#         battery_voltage = wpilib.RobotController.get_battery_voltage()
#         self.drivetrain_sim.set_inputs(        ### drivetrain
#             self.left_motor.sim_state.motor_voltage * battery_voltage,
#             self.right_motor.sim_state.motor_voltage * battery_voltage,
#         )

#         # Advance simulation by 20ms (0.02s)
#         self.drivetrain_sim.update(0.02)

#         # Update simulated sensors with physics results
#         self.left_encoder_sim.set_distance(self.drivetrain_sim.get_left_position())
#         self.left_encoder_sim.set_rate(self.drivetrain_sim.get_left_velocity())
#         self.right_encoder_sim.set_distance(self.drivetrain_sim.get_right_position())
#         self.right_encoder_sim.set_rate(self.drivetrain_sim.get_right_velocity())
#         # self.gyro_sim.set_angle(-self.drivetrain_sim.get_heading().degrees())

#         print (f"simulation_periodic in subsystem")

# # - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -


# # - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -

#         if wpilib.RobotBase.is_simulation():
#             # Update your drivetrain physics model (e.g., DifferentialDrivetrainSim or Swerve modules)
#             # Suppose your kinematics/physics calculates angular velocity `omega_rad_per_sec` over dt = 0.02s:
#             dt = 0.02
#             omega_rad_per_sec = self.get_simulated_angular_velocity() 
            
#             self.sim_yaw_radians += omega_rad_per_sec * dt
            
#             # Push the updated angle (in radians) to the simulated IMU
#             self.gyro_sim.set_yaw_radians(self.sim_yaw_radians)
#             # Depending on your mount orientation, you can also set the specific axis:
#             # self.gyro_sim.set_angle_z(self.sim_yaw_radians)

