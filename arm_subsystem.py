import math
import wpilib
from commands2 import Subsystem
import wpilib_drivers
# from phoenix5 import TalonSRX, TalonSRXConfiguration, ControlMode, TalonSRXControlMode
import telemetry
import wpilib.simulation

from wpimath import DCMotor


#  NOTE: DUE TO THE UNKNOW STATUS OF 2027 Robotpy SUPPORT FOR CTRE's Phoenix 5 software, switching to PWM Control instead of CAN   

import rev
#  Needed to update pyproject.toml and syncing to add rev

'''
This Arm Subsystem consists of a standard 775 motor driving a Rev Robotics Gearbox.
The 775 motor is controlled by a CTRE Talon SRX.
Two shaft encoders are mounted on the output of the gearbox.
Two Beam Brakes are positioned at the ends of the range of motion (about 0 and 45 degrees).
The Beam Brakes provide a low signal on Digital Input/Output (DI/O) when the beam is broken.

One encoder is a Rev Robotics REV-11-1271 Through Bore Encoder. 
This encoder can operate in two modes; Absolute encoder mode and standard quadurature encoder.
The encoder cable breaks out the signals and they are connected to the RoboRIO inputs.

Absolute PWM = White, Red, Black
Quad A       = Blue, Red, Black
Quad B       = Yellow, Red, Black
Index signal = Green, Red, Black

The second encoder is a Rev Robotics MaxSpline encoder (REV-11-9008) that is read over the CAN bus.

The CAN address of the MaxSpline Encoder is set using the Rev Robotics Hardware Client Tool.
Since Rev Robotics is cheap, they did not put a USB-C connector on the device.  We can either 
a third party USB-CAN adaptor or place another Rev Robotics Device on the BUS and use it to
connect to the encoder.

Arm Software Requirements:
1) The right joystick vertical axis controls the position of the arm.
2) The arm rotation angle is limited to remain between the two beam breaks.

'''

# - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -
class Arm(Subsystem):

    def __init__(self) -> None:
        super().__init__()         # Call the parent's (Super) initialization function

        # - - Initialize the Arm Motor Controller - - - - - - - - - - - - - - - - - - - - - - 
        # >> Depricating CAN control:::  self.Arm_Motor: TalonSRX = TalonSRX(31)  ## CAN Address (Set with Phoenix Tuner Application)
        # >> Depricating CAN control:::  self.Arm_Motor.configFactoryDefault()

        self.arm_motor= wpilib_drivers.PWMTalonSRX(2)
        self.arm_motor.set_inverted(False)

        self.arm_motor_sim = wpilib.simulation.PWMMotorControllerSim(self.arm_motor)

        # • Set speed: .set_throttle(speed) (takes -1.0 to 1.0)
        # • Get speed: .get_throttle()
        # • Set voltage: .set_voltage(voltage)
        # • Invert motor: .set_inverted(is_inverted)
        # • Stop motor: .stop_motor()


        # - - Initialize the Rev Robotics REV-11-1271 Through Bore Encoder - - - - - - - - - - - - 

        # Initialize the REV Through Bore Encoder on Digital Input (DIO) channel 0
        
        # Make sure the physical switch on the encoder is set to 'A'
        self.arm_encoder = wpilib.DutyCycleEncoder(0,1,0.838)  ## Parmeters, Channel, rotations, position offset) # Zero position = 0.6 degrees
        self.arm_encoder_sim = wpilib.simulation.DutyCycleEncoderSim(self.arm_encoder)


        # - - Initialize the MaxSpline Encoder - - - - - - - - - - - - - - - - - - - - - - 
        # Initialize the MAXSpline Encoder with its CAN device ID (e.g., ID 12)
        # Pass wpilib.CANPort.CAN_S1 first, followed by the device ID (12)
        self.spline_encoder = rev.SplineEncoder(wpilib.CANPort.CAN_S1, 12)
        
        # Optional: Configure conversion factor (e.g., 360.0 for degrees, or 2 * math.pi for radians)
        
        config = rev.DetachedEncoderConfig()
        # config.angleConversionFactor(360.0)  # Converts rotations to degrees [0, 360) >>> NO LONGER SUPPORTED
        config.inverted(True)

        # Apply configuration (automatically persists across power cycles)
        # self.spline_encoder.configure( config, rev.ResetMode.kResetSafeParameters)    ##????????

        # self.spline_encoder.configure(
        #     config,
        #     rev.ResetMode.RESET_SAFE_PARAMETERS,
        #     rev.PersistMode.PERSIST_PARAMETERS,  # or NO_PERSIST_PARAMETERS
        # )

        # - - Initialize the Beam Break Digital I/O - - - - - - - - - - - - - - - - - 

        self.lowerlimit = wpilib.DigitalInput(1)
        self.upperlimit = wpilib.DigitalInput(2)


        if wpilib.RobotBase.is_simulation():   ###  WPI Library does not support pure "simulation_init()"  This is a work around
            self.simulation_init()


# - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -

    def set_arm_motor_speed(self, speed: float) -> None:
        self.arm_motor.set_throttle(speed)
        telemetry.log("arm/Arm Motor Speed", speed)


    def read_through_shaft_encoder(self):
        # Get the absolute position (returns a value from 0.0 to 1.0 for one full rotation)
        abs_position = self.arm_encoder.get()

        # Convert to degrees if desired
        angle_degrees = abs_position * 360.0
        telemetry.log("arm/Arm Angle", angle_degrees)

    def read_can_shaft_encoder(self):
        # Retrieve values from the MAXSpline Encoder
        position = self.spline_encoder.get_position()       # Relative position
        velocity = self.spline_encoder.get_velocity()       # Velocity
        raw_absolute_angle = self.spline_encoder.get_angle().get() * 360.0

        absolute_angle =  raw_absolute_angle - 8   # Offset to make arm at lowest  position = 0

        telemetry.log("arm/Spline Position", position)
        telemetry.log("arm/Spline Velocity", velocity)
        telemetry.log("arm/Spline Abs Angle", absolute_angle)

    def get_upper_limit_sensor(self):
        telemetry.log("arm/Upper Limit", self.upperlimit.get())

        return self.upperlimit.get()

    def get_lower_limit_sensor(self):
        telemetry.log("arm/Lower Limit", self.lowerlimit.get())
        return self.lowerlimit.get()

# - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -
    """
    Simulation Summary:

    Initialization
    - Create motor object
    - Create encoder object
    - Create simulated motor
    - Create simulated encoder
    - Create simulated arm


    Periodic
    - Calculate the current voltage required to drive the simulated motor at it's current speed
    - Apply the current voltage to the simulated arm and Update the physics simulation by 20ms (0.02s)
    - Get the current angle of the arm and feed it to the simulated encoder

    """
# - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -
    def simulation_init(self) -> None:     #  Not called by scheduler automatically
        """
        Simulation Initialization
        - Instantiate the simulator for the talon motors
        - Instantiate the simulated drivetrain
        """

        # # 2. Access the Phoenix 5 simulation states
        # self.arm_motor_sim = self.arm_motor.sim_state


        # Physics model for a single-jointed arm
        self.arm_sim = wpilib.simulation.SingleJointedArmSim(
            DCMotor.falcon500(1),           # Motor type & count
            100.0,                        # Gear reduction (e.g., 100:1)
            wpilib.simulation.SingleJointedArmSim.estimate_moi(0.5, 4.0), # Length (m), Mass (kg)
            0.5,                          # Arm length (meters)
            math.radians(-45),            # Min angle
            math.radians(45),             # Max angle
            True,                         # Simulate gravity
            math.radians(0)               # Starting angle
        )

# - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -

    def simulation_periodic(self):
        # 1. Calculate voltage applied to the motor
        applied_volts = (self.arm_motor_sim.get_throttle()  * wpilib.RobotController.get_battery_voltage())

        # 2. Update the physics simulation by 20ms (0.02s)
        self.arm_sim.set_input_voltage(applied_volts)
        self.arm_sim.update(0.020)

        # 3. Update the simulated encoder so your normal robot code reads the new angle
        self.arm_encoder_sim.set(self.arm_sim.get_angle())

        ##### OLD BELOW
            
        # # Push the calculated position and velocity into the simulated encoder
        # self.arm_encoder_sim.setDistance(self.physics_sim.getAngularPositionRotations())
        # self.arm_encoder_sim.setRate(self.physics_sim.getAngularVelocityRPM() / 60.0)

        #         # Read the simulated speed (-1.0 to 1.0)
        # motor_speed = self.arm_motor_sim.getSpeed()
        # # Multiply by battery voltage to get applied volts
        # applied_volts = motor_speed * wpilib.RobotController.getBatteryVoltage()

