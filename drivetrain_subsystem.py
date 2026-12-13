#######
##  Problem to solve:  Simulated robot heading not changing 
#   Add Brushless motors

#################

import wpilib
from commands2 import Subsystem, Command
import phoenix6
from phoenix6.controls import DutyCycleOut
from phoenix6 import configs, signals
from phoenix6 import hardware, sim as phoenix_sim

import wpilib.simulation as sim
import math



from wpimath import Pose2d, Rotation2d
from wpimath import DifferentialDriveOdometry
from wpimath import DCMotor

from wpimath.units import inches_to_meters, lbs_to_kilograms

import telemetry  # Replaces SmartDashboard in WPILib 2027

import wpilib.simulation
from wpilib.simulation import OnboardIMUSim


# - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -
class DriveTrain(Subsystem):

    def __init__(self) -> None:
        super().__init__()         # Call the parent's (Super) initialization function

        self.counter = 0    # Only used to slow printout of data

        # - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -  
        ### Initialize the real Falcon 500 or Kraken motors
        canbus = phoenix6.CANBus("can_s0")  ## CAN Buses enumerated as:  0-4
        self.left_motor = phoenix6.hardware.TalonFX(1, canbus)
        self.right_motor = phoenix6.hardware.TalonFX(2, canbus)

        # 2. Create the configuration object
        # 3. Set inversion (Default is COUNTER_CLOCKWISE_POSITIVE; CLOCKWISE_POSITIVE inverts it)
        # 4. Apply the configuration to the motor
        right_config = configs.TalonFXConfiguration()
        left_config  = configs.TalonFXConfiguration()

        right_config.motor_output.inverted = signals.InvertedValue.COUNTER_CLOCKWISE_POSITIVE
        left_config.motor_output.inverted  = signals.InvertedValue.CLOCKWISE_POSITIVE

        right_config.feedback.feedback_sensor_source = signals.FeedbackSensorSourceValue.ROTOR_SENSOR
        left_config.feedback.feedback_sensor_source  = signals.FeedbackSensorSourceValue.ROTOR_SENSOR
        right_config.feedback.sensor_to_mechanism_ratio = 10.0
        left_config.feedback.sensor_to_mechanism_ratio  = 10.0

        self.right_motor.configurator.apply(right_config)
        self.left_motor.configurator.apply(left_config)

        #     Methods available for the real motors
        # self.right_left_motor.get_position().value         to read position
        # self.right_left_motor.get_velocity().value         to read velocity
        # self.right_left_motor.get_rotor_position().value   to get rotations
        # self.right_left_motor.set_position(0.0)            to reset values


        # Create control requests used by Phoenix Motors (Falcon 500) - Use Duty Cycle (+/- 1)
        self.left_output = DutyCycleOut(0)
        self.right_output = DutyCycleOut(0)

        # Instantiate the real drivetrain (Digital clone)
        self.drive = wpilib.DifferentialDrive(self.left_motor.set_throttle, self.right_motor.set_throttle)

        # - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - 

        # # - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -  
        # ### Creating the drive motor shaft encoders 
        # ### Likely different for Falcon 500 and Kraken.  This is code is for an old style quad encoder

        # # 2. Sensors (Encoders & Gyro)
        # self.left_encoder = wpilib.Encoder(0, 1)
        # self.right_encoder = wpilib.Encoder(2, 3)

        # # Set distance per pulse (e.g., 6-inch wheels, 360 CPR)   2 x pi x radius (in meters)
        # wheel_circumference = 2 * 3.14159 * inches_to_meters(3.0)   
        
        # self.left_encoder.set_distance_per_pulse(wheel_circumference / 360.0)
        # self.right_encoder.set_distance_per_pulse(wheel_circumference / 360.0)

        # - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -  
        ### Real Gyro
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
            self.left_motor.get_position().value,
            self.right_motor.get_position().value,
            # self.left_encoder.get_distance(),   ## Setting up the initial position, likely zero
            # self.right_encoder.get_distance(),  ## Reading the raw encoder value
            Pose2d(2.0, 2.0, Rotation2d()),     # Starting position on field (meters)
        )

        # Display the robot on the simulator (one time, initial setup)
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

# = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = 

    def drive_teleop(self, forward: float, turn: float):
       self.drive.arcade_drive(-forward, -turn)

# = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = 
    """ 

    Summary of Main Steps For Robot Simulator:

    Simulation Initialization
    1 - Initialize the real talon motors
    2 - Instantiate the simulator for the talon motors
    3 - Instantiate the simulated drivetrain

    Simulation Periodic Updates:
    1 - Get the current battery voltage
    2 - Feed the battery voltage to the simulated motors
    4 - Calculate the current voltage output from the “TalonFX motor controller” (Built-in the motors) 
    5 - Feed the output voltage (from the simulated controllers) to the simulated drivetrain
    6 - Step the simulation forward in time by 20 msec
    7 - Calculate the simulated motor rotation position and velocity
    8 - Update the simulator motor rotation position based on the update
    9 - Calculate the robot pose based on the motor position


    """


    def simulation_init(self) -> None:     #  Not called by scheduler automatically
        """
        Simulation Initialization
        - Instantiate the simulator for the talon motors
        - Instantiate the simulated drivetrain

        """
        print("Simulation Init Method called <<<<-----------------")

        self.drive.set_safety_enabled(False)   #### TEMPORARY to quiet down errors in simulation

# - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -
        ## Create the simulated gyro
        self.imu_sim = wpilib.simulation.OnboardIMUSim()

# - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -

        # 2. Access the Phoenix 6 simulation states
        # Change orientation to CLOCKWISE_POSITIVE if that side is inverted in your robot code
        self.left_sim = self.left_motor.sim_state
        self.left_sim.orientation = phoenix_sim.ChassisReference.COUNTER_CLOCKWISE_POSITIVE

        self.right_sim = self.right_motor.sim_state
        self.right_sim.orientation = phoenix_sim.ChassisReference.CLOCKWISE_POSITIVE

        # 3. Configure physical drivetrain constants (example: 2x Falcon 500 per side, 10.71:1 gearing)
        # self.track_width = 0.6      # meters
        # self.wheel_radius = 0.0762  # meters (3-inch radius / 6-inch diameter)
        # self.gearing = 10.71

        # 4. Initialize WPILib DifferentialDrivetrainSim with Falcon 500 motor constants
        # Use DCMotor.falcon500_foc(2) if your team uses Phoenix Pro FOC
        self.drivetrain_sim = sim.DifferentialDrivetrainSim(
            DCMotor.falcon500(2),   # 2 Falcon 500 motors per side
            10,                      # Gear reduction
            7.5,                    # Moment of inertia (kg * m^2)
            60.0,                   # Robot mass (kg)
            # self.wheel_radius,      # Wheel radius (m)
            # self.track_width,       # Track width (m)

            inches_to_meters(3.0),  # Wheel radius (inches converted to meters)
            inches_to_meters(27.0), # Track width (inches converted to meters)   
        )

# - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -



# - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -
        # # Create simulated encoder
        # # Wrap hardware sensors in simulation objects
        # self.left_encoder_sim = wpilib.simulation.EncoderSim(self.left_encoder)
        # self.right_encoder_sim = wpilib.simulation.EncoderSim(self.right_encoder)
        # # self.gyro_sim = wpilib.simulation.AnalogGyroSim(self.gyro)   #Gyro not supported

# - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -
        # Create the physics model for a standard KitBot / differential drive
        # self.drivetrain_sim = wpilib.simulation.DifferentialDrivetrainSim(
        #     # DCMotor.neo(2),       # 2 NEO motors per side
        #     DCMotor.falcon500(1),       # 1 Falcon 500 motors per side
        #     10,                 # Gear ratio (7.29:1)
        #     7.5,                  # Moment of inertia (kg m^2)
        #     60.0,                 # Robot mass (kg)
        #     inches_to_meters(3.0),  # Wheel radius (meters)
        #     inches_to_meters(27.0), # Track width (meters)   
        # )

# - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -
    def simulation_periodic(self) -> None:       #  Called by scheduler automatically

        """
        Called automatically by pyfrc every simulation step.
        """
        # 1. Supply current battery voltage to the simulated TalonFX controllers
        battery_voltage = wpilib.RobotController.get_battery_voltage()
        self.left_sim.set_supply_voltage(battery_voltage)
        self.right_sim.set_supply_voltage(battery_voltage)

        # 2. Read the simulated voltage output generated by the TalonFX controllers
        left_volts = self.left_sim.motor_voltage
        right_volts = self.right_sim.motor_voltage

        # 3. Step the WPILib physics simulation forward
        self.drivetrain_sim.set_inputs(left_volts, right_volts)
        self.drivetrain_sim.update(tm_diff)

        # 4. Convert linear wheel distance (meters) and speed (m/s) into motor rotor rotations
        # Phoenix 6 uses rotations and rotations per second (RPS) for TalonFXSimState
        wheel_circumference = 2.0 * math.pi * self.wheel_radius

        left_rotor_rotations = (self.drivetrain_sim.get_left_position() / wheel_circumference) * self.gearing
        left_rotor_rps = (self.drivetrain_sim.get_left_velocity() / wheel_circumference) * self.gearing

        right_rotor_rotations = (self.drivetrain_sim.get_right_position() / wheel_circumference) * self.gearing
        right_rotor_rps = (self.drivetrain_sim.get_right_velocity() / wheel_circumference) * self.gearing

        # 5. Feed rotor position and velocity back into the TalonFX integrated encoders
        self.left_sim.set_raw_rotor_position(left_rotor_rotations)
        self.left_sim.set_rotor_velocity(left_rotor_rps)

        self.right_sim.set_raw_rotor_position(right_rotor_rotations)
        self.right_sim.set_rotor_velocity(right_rotor_rps)

        # 6. Update the robot's pose on the simulation field
        pose: Pose2d = self.drivetrain_sim.get_pose()
        self.physics_controller.field.set_robot_pose(pose)

        self.counter = self.counter + 1
        if (self.counter == 4):
            self.counter = 0
            print (f"X: {pose.x:5.2f}  Y: {pose.y:5.2f}  Z: {pose.rotation().degrees():.2f}        Left Encoder: {self.left_encoder.get_distance():6.3f}  Right Encoder: {-self.right_encoder.get_distance():6.3f}")



        # # Feed motor voltages (-12V to +12V) into the physics simulator
        # battery_voltage = wpilib.RobotController.get_battery_voltage()
        # self.drivetrain_sim.set_inputs(       
        #     self.left_motor.sim_state.motor_voltage * battery_voltage,
        #     self.right_motor.sim_state.motor_voltage * battery_voltage,
        # )

        # # Advance simulation by 20ms (0.02s)
        # self.drivetrain_sim.update(0.02)

        # # Update simulated sensors with physics results
        # self.left_encoder_sim.set_distance(self.drivetrain_sim.get_left_position())
        # self.left_encoder_sim.set_rate(self.drivetrain_sim.get_left_velocity())
        # self.right_encoder_sim.set_distance(self.drivetrain_sim.get_right_position())
        # self.right_encoder_sim.set_rate(self.drivetrain_sim.get_right_velocity())
        # self.imu_sim.set_yaw(-self.drivetrain_sim.get_heading().radians()) 

        # # - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -
        # # Update the simulated Gyro

        # # TEMPORARY
        # # angular_velocity = 1.5  # rad/s
        # # dt = 0.02  # 20ms default loop period

        # # self.sim_yaw_rad += angular_velocity * dt


        # # # Feed simulated values into OnboardIMUSim (expects radians, rad/s, and m/s^2)
        # # self.imu_sim.set_yaw(self.sim_yaw_rad)
        # # self.imu_sim.set_angle_z(self.sim_yaw_rad)
        # # self.imu_sim.set_gyro_rate_z(angular_velocity)
        # # self.imu_sim.set_accel_x(0.0)
        # # self.imu_sim.set_accel_y(0.0)
        # # self.imu_sim.set_accel_z(9.81)


        # # - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -
        # #### Update odometry from sensor readings
        # pose = self.odometry.update(
        #     # Rotation2d(1.000000),
        #     self.gyro.get_rotation2d(),
        #     self.left_encoder.get_distance(),
        #     -self.right_encoder.get_distance(),     # Needed to negate to make the robot move forward
        # )
        # # - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -


        # # Send the updated pose to the Field2d widget
        # self.field.set_robot_pose(pose)
        # telemetry.log("Field", self.field)   #### Display the robot on the field


        # self.counter = self.counter + 1
        # if (self.counter == 4):
        #     self.counter = 0
        #     print (f"X: {pose.x:5.2f}  Y: {pose.y:5.2f}  Z: {pose.rotation().degrees():.2f}        Left Encoder: {self.left_encoder.get_distance():6.3f}  Right Encoder: {-self.right_encoder.get_distance():6.3f}")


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

