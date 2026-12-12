import wpilib
# import wpilib.drive
import wpilib
import wpilib.simulation
# from wpimath.geometry import Pose2d, Rotation2d
# from wpimath.kinematics import DifferentialDriveOdometry
# from wpimath.system.plant import DCMotor

from wpimath import Pose2d, Rotation2d
from wpimath import DifferentialDriveOdometry
from wpimath import DCMotor

# from wpimath.units import inchesToMeters  
from wpimath.units import inches_to_meters, lbs_to_kilograms

import telemetry  # Replaces SmartDashboard in WPILib 2027

import phoenix6
from phoenix6.controls import DutyCycleOut


class MyRobot(wpilib.TimedRobot):
    # def robotInit(self):
    def __init__(self):
        super().__init__()       # Need to call parent

        # 1. Motors & Drivetrain
        # self.left_motor = wpilib.PWMSparkMax(0)
        # self.right_motor = wpilib.PWMSparkMax(1)
        # self.right_motor.set_inverted(True)  # Note: snake_case in 2027
        # self.drive = wpilib.drive.DifferentialDrive(self.left_motor, self.right_motor)


        canbus = phoenix6.CANBus("rio")  ### 2027 Change
        # self.left_motor = phoenix6.hardware.TalonFX(1, canbus).set_throttle
        # self.right_motor = phoenix6.hardware.TalonFX(2, canbus).set_throttle
        self.left_motor = phoenix6.hardware.TalonFX(1, canbus)
        self.right_motor = phoenix6.hardware.TalonFX(2, canbus)

        # Create control requests used by Phoenix Motors (Falcon 500)
        self.left_output = DutyCycleOut(0)
        self.right_output = DutyCycleOut(0)

        self.drive = wpilib.DifferentialDrive(self.left_motor.set_throttle, self.right_motor.set_throttle)

        # 2. Sensors (Encoders & Gyro)
        self.left_encoder = wpilib.Encoder(0, 1)
        self.right_encoder = wpilib.Encoder(2, 3)
        # self.gyro = wpilib.AnalogGyro(0)

        # Set distance per pulse (e.g., 6-inch wheels, 360 CPR)
        # wheel_circumference = 2 * 3.14159 * inchesToMeters(3.0)   #  inches_to_meters
        wheel_circumference = 2 * 3.14159 * inches_to_meters(3.0)   #  inches_to_meters
        
        self.left_encoder.set_distance_per_pulse(wheel_circumference / 360.0)
        self.right_encoder.set_distance_per_pulse(wheel_circumference / 360.0)

        # 3. Odometry & Field2d Visualization
        self.odometry = DifferentialDriveOdometry(
            # self.gyro.get_rotation_2d(),
            Rotation2d(0.000000),
            self.left_encoder.get_distance(),
            self.right_encoder.get_distance(),
            Pose2d(2.0, 2.0, Rotation2d()),  # Starting position on field (meters)
        )
        self.field = wpilib.Field2d()

        # Publish Field2d to the 2027 Telemetry system
        # telemetry.put_loggable("Field", self.field)
        telemetry.log("Field", self.field)
    

        self.controller = wpilib.XboxController(0)

    # def robotPeriodic(self):
    def robot_periodic(self):
        # Update odometry from sensor readings
        pose = self.odometry.update(
            # self.gyro.get_rotation_2d(),
            Rotation2d(0.000000),
            self.left_encoder.get_distance(),
            self.right_encoder.get_distance(),
        )
        # Send the updated pose to the Field2d widget
        self.field.set_robot_pose(pose)
        print(pose)

    # def teleopPeriodic(self):
    def teleop_periodic(self):
        # Arcade drive with joystick inputs
        self.drive.arcade_drive(-self.controller.get_left_y(), -self.controller.get_right_x())


#### =========

    # def simulationInit(self):
    def simulation_init(self):
        # Wrap hardware sensors in simulation objects
        self.left_encoder_sim = wpilib.simulation.EncoderSim(self.left_encoder)
        self.right_encoder_sim = wpilib.simulation.EncoderSim(self.right_encoder)
        # self.gyro_sim = wpilib.simulation.AnalogGyroSim(self.gyro)

        # Create the physics model for a standard KitBot / differential drive
        self.drivetrain_sim = wpilib.simulation.DifferentialDrivetrainSim(
            DCMotor.neo(2),       # 2 NEO motors per side
            7.29,                 # Gear ratio (7.29:1)
            7.5,                  # Moment of inertia (kg m^2)
            60.0,                 # Robot mass (kg)
            # inchesToMeters(3.0),  # Wheel radius (meters)
            # inchesToMeters(27.0), # Track width (meters)
            inches_to_meters(3.0),  # Wheel radius (meters)
            inches_to_meters(27.0), # Track width (meters)
            
        )

    # def simulationPeriodic(self):
    def simulation_periodic(self):
        # Feed motor voltages (-12V to +12V) into the physics simulator
        battery_voltage = wpilib.RobotController.get_battery_voltage()
        self.drivetrain_sim.set_inputs(
            # self.left_motor.get() * battery_voltage,
            # self.right_motor.get() * battery_voltage,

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
