#######
#   Add Phoenix 5 motor
#################

import math
import wpilib
import wpilib.simulation
import wpilib.simulation as sim
from wpimath import Pose2d, Rotation2d, DifferentialDriveOdometry, DCMotor
from wpimath.units import inches_to_meters
import telemetry  
from commands2 import Subsystem
import phoenix6
from phoenix6.controls import DutyCycleOut
from phoenix6 import configs, signals
from phoenix6 import sim as phoenix_sim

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

        # right_config.motor_output.inverted = signals.InvertedValue.COUNTER_CLOCKWISE_POSITIVE
        right_config.motor_output.inverted = signals.InvertedValue.CLOCKWISE_POSITIVE
        # left_config.motor_output.inverted  = signals.InvertedValue.CLOCKWISE_POSITIVE
        left_config.motor_output.inverted  = signals.InvertedValue.COUNTER_CLOCKWISE_POSITIVE

        right_config.feedback.feedback_sensor_source = signals.FeedbackSensorSourceValue.ROTOR_SENSOR
        left_config.feedback.feedback_sensor_source  = signals.FeedbackSensorSourceValue.ROTOR_SENSOR
        # right_config.feedback.sensor_to_mechanism_ratio = 10.0
        # left_config.feedback.sensor_to_mechanism_ratio  = 10.0
        right_config.feedback.sensor_to_mechanism_ratio = 100.0
        left_config.feedback.sensor_to_mechanism_ratio  = 100.0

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
        ### Real Gyro
        # 1. Initialize the 2027 SystemCore OnboardIMU
        self.gyro = wpilib.OnboardIMU(wpilib.OnboardIMU.MountOrientation.FLAT)

        # - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -  
        #### Creating the position and rotation on the field
        # 3. Odometry & Field2d Visualization

        self.odometry = DifferentialDriveOdometry(
            self.gyro.get_rotation2d(),
            self.left_motor.get_position().value,
            self.right_motor.get_position().value,
            Pose2d(2.0, 2.0, Rotation2d()),     # Starting position on field (meters)
        )

        # Display the robot on the simulator (one time, initial setup)
        self.field = wpilib.Field2d()
        telemetry.log("Field", self.field)

        if wpilib.RobotBase.is_simulation():   ###  WPI Library does not support pure "simulation_init()"  This is a work around
            self.simulation_init()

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
        # self.right_sim.orientation = phoenix_sim.ChassisReference.CLOCKWISE_POSITIVE  # (CLOCKWISE_POSITIVE = Default)
        self.right_sim.orientation = phoenix_sim.ChassisReference.COUNTER_CLOCKWISE_POSITIVE

        # 4. Initialize WPILib DifferentialDrivetrainSim with Falcon 500 motor constants
        self.drivetrain_sim = sim.DifferentialDrivetrainSim(
            DCMotor.falcon500(1),   # 1 Falcon 500 motors per side
            10,                      # Gear reduction
            7.5,                    # Moment of inertia (kg * m^2)
            60.0,                   # Robot mass (kg)
            inches_to_meters(3.0),  # Wheel radius (inches converted to meters)
            inches_to_meters(27.0), # Track width (inches converted to meters)   
        )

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
        # self.drivetrain_sim.update(tm_diff)
        self.drivetrain_sim.update(0.020)  #  20 millisec

        # 4. Convert linear wheel distance (meters) and speed (m/s) into motor rotor rotations
        # Phoenix 6 uses rotations and rotations per second (RPS) for TalonFXSimState
        wheel_circumference = 2.0 * math.pi *  inches_to_meters(3.0)  # Wheel radius (inches converted to meters)
        # self.gearing = 10.71
        self.gearing = 1000

        left_rotor_rotations = (self.drivetrain_sim.get_left_position() / wheel_circumference) * self.gearing  ###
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
        # self.physics_controller.field.set_robot_pose(pose)

        # # Send the updated pose to the Field2d widget
        self.field.set_robot_pose(pose)
        telemetry.log("Field", self.field)   #### Display the robot on the field

        self.counter = self.counter + 1
        if (self.counter == 4):
            self.counter = 0
            print (f"X: {pose.x:5.2f}  Y: {pose.y:5.2f}  Z: {pose.rotation().degrees():.2f}        Left Encoder: {self.left_motor.get_position().value:6.3f}  Right Encoder: {self.right_motor.get_position().value:6.3f}")

# # - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -

