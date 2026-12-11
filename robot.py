#!/usr/bin/env python3

import wpilib

from commands2 import Command, CommandScheduler, TimedCommandRobot
from commands2.button import JoystickButton

from led_subsystem import LEDSubsystem
from led_command import LEDCommand
from drivetrain_subsystem import DriveTrain
from teleop_drive_command import TeleopDrive
from one_button_drive_command import DriveShortDistance

### Adding to display field on simulation
import telemetry
import wpilib
from wpimath import Pose2d, Rotation2d

from wpilib import DriverStationDisplay



##  simulation 
import math
import wpilib
from wpilib.simulation import (
    BatterySim,
    DifferentialDrivetrainSim,
    FlywheelSim,
    RoboRioSim,
)
# from wpimath.system.plant import DCMotor, LinearSystemId
# from wpimath import DCMotor, Models
# from wpimath.units import inches_to_meters, lbs_to_kilograms

# from phoenix6 import sim
##

# - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -

class myrobot(TimedCommandRobot):
    """Main robot class"""

    def __init__(self):          # This is the new "robotInit"
        super().__init__()       # Need to call parent

        """Robot-wide initialization code should go here"""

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

        ### Adding to display field on simulation

        # 1. Create the Field2d object
        self.field = wpilib.Field2d()
        
        # Optional: grab a dedicated telemetry table
        self.telemetry_table = telemetry.get_table("/Telemetry")


        # Ensure the display is in default Line mode
        DriverStationDisplay.set_mode(DriverStationDisplay.Mode.LINE)

        ## DF: Added to display the field in the simulation - Not working yet
    def robot_periodic(self) -> None:
        # 2. Update the robot's pose (replace with your drivetrain odometry pose)
        current_pose = Pose2d(2.0, 3.0, Rotation2d.from_degrees(45))
        self.field.set_robot_pose(current_pose)

        # 3. Log the Field2d object via the 2027 telemetry API
        self.telemetry_table.log("/Telemetry/Field", self.field)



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
        
        CommandScheduler.getInstance().removeDefaultCommand(self.drivetrainSubSys)

    def autonomous_periodic(self):
        pass

# - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -
    def teleop_init(self):
        pass

    def teleop_periodic(self):
       """Called when operation control mode is enabled"""
       pass

# - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -


    # def simulation_init(self):
    #     print (f"simulation_init() -----------------------------------")


    # def simulation_periodic(self):
    #     pass


    # # def __init__(self, physics_controller, robot: "myrobot"):

    # def simulation_init(self):

    #     # self.physics_controller = physics_controller
    #     # self.robot = robot

    #     # ---------------------------------------------------------------------
    #     # 1. Access Phoenix 6 SimState objects from your robot's TalonFX motors
    #     # ---------------------------------------------------------------------
    #     # Note: Update these attribute paths to match your robot/subsystem layout
    #     self.left_leader_sim = robot.drivetrain.left_leader.sim_state
    #     self.right_leader_sim = robot.drivetrain.right_leader.sim_state
    #     self.shooter_sim = robot.shooter.motor.sim_state

    #     # Set mechanical orientation relative to the robot chassis.
    #     # (Use ChassisReference instead of relying on motor inversion configs)
    #     self.left_leader_sim.orientation = sim.ChassisReference.COUNTER_CLOCKWISE_POSITIVE
    #     self.right_leader_sim.orientation = sim.ChassisReference.CLOCKWISE_POSITIVE
    #     self.shooter_sim.orientation = sim.ChassisReference.COUNTER_CLOCKWISE_POSITIVE

    #     # ---------------------------------------------------------------------
    #     # 2. Configure WPILib Physics Models
    #     # ---------------------------------------------------------------------
    #     self.drive_gear_ratio = 8.45
    #     self.wheel_radius = inchesToMeters(3.0)

    #     # Differential Drivetrain Physics Model (2 Kraken X60s per side)
    #     self.drive_sim = DifferentialDrivetrainSim(
    #         driveMotor=DCMotor.krakenX60FOC(2),
    #         gearing=self.drive_gear_ratio,
    #         J=7.5,  # Moment of inertia (kg * m^2)
    #         mass=lbsToKilograms(125.0),
    #         wheelRadius=self.wheel_radius,
    #         trackWidth=inchesToMeters(24.0),
    #     )

    #     # Flywheel / Mechanism Physics Model (1 Kraken X60)
    #     self.shooter_gear_ratio = 1.5
    #     shooter_motor = DCMotor.krakenX60FOC(1)
    #     # shooter_plant = LinearSystemId.flywheelSystem(
    #     shooter_plant = Models.flywheelSystem(
    #         motor=shooter_motor,
    #         J=0.005,  # Moment of inertia (kg * m^2)
    #         gearing=self.shooter_gear_ratio,
    #     )
    #     self.shooter_flywheel_sim = FlywheelSim(shooter_plant, shooter_motor)

    # def simulation_periodic(self):
    # # def update_sim(self, now: float, tm_diff: float) -> None:

    #     """
    #     Called periodically by pyfrc to advance the simulation by tm_diff seconds.
    #     """
    #     # 1. Feed current simulated battery voltage into all TalonFX devices
    #     battery_voltage = wpilib.RobotController.getBatteryVoltage()
    #     self.left_leader_sim.set_supply_voltage(battery_voltage)
    #     self.right_leader_sim.set_supply_voltage(battery_voltage)
    #     self.shooter_sim.set_supply_voltage(battery_voltage)

    #     # 2. Read motor output voltages from Phoenix 6 and apply to physics models
    #     self.drive_sim.setInputs(
    #         self.left_leader_sim.motor_voltage,
    #         self.right_leader_sim.motor_voltage,
    #     )
    #     self.shooter_flywheel_sim.setInputVoltage(self.shooter_sim.motor_voltage)

    #     # 3. Step the physics simulations forward by tm_diff seconds
    #     self.drive_sim.update(tm_diff)
    #     self.shooter_flywheel_sim.update(tm_diff)

    #     # 4. Convert mechanism states back into ROTOR rotations & rotations/sec
    #     #    (Phoenix 6 expects rotor units, NOT mechanism/wheel units)
    #     wheel_circumference = 2.0 * math.pi * self.wheel_radius

    #     left_rotor_pos = (
    #         self.drive_sim.getLeftPosition() / wheel_circumference
    #     ) * self.drive_gear_ratio
    #     left_rotor_vel = (
    #         self.drive_sim.getLeftVelocity() / wheel_circumference
    #     ) * self.drive_gear_ratio

    #     right_rotor_pos = (
    #         self.drive_sim.getRightPosition() / wheel_circumference
    #     ) * self.drive_gear_ratio
    #     right_rotor_vel = (
    #         self.drive_sim.getRightVelocity() / wheel_circumference
    #     ) * self.drive_gear_ratio

    #     # FlywheelSim returns radians/sec -> convert to rotor rotations/sec
    #     shooter_mech_rps = self.shooter_flywheel_sim.getAngularVelocity() / (2.0 * math.pi)
    #     shooter_rotor_vel = shooter_mech_rps * self.shooter_gear_ratio

    #     # 5. Push updated sensor states back into TalonFXSimState
    #     self.left_leader_sim.set_raw_rotor_position(left_rotor_pos)
    #     self.left_leader_sim.set_rotor_velocity(left_rotor_vel)

    #     self.right_leader_sim.set_raw_rotor_position(right_rotor_pos)
    #     self.right_leader_sim.set_rotor_velocity(right_rotor_vel)

    #     self.shooter_sim.set_rotor_velocity(shooter_rotor_vel)
    #     self.shooter_sim.add_rotor_position(shooter_rotor_vel * tm_diff)

    #     # 6. Update battery sag and pyfrc 2D field visualization
    #     total_current = (
    #         self.drive_sim.getCurrentDraw()
    #         + self.shooter_flywheel_sim.getCurrentDraw()
    #     )
    #     RoboRioSim.setVInVoltage(
    #         BatterySim.calculateDefaultBatteryLoadedVoltage(total_current)
    #     )

    #     # Updates the robot's pose on the Glass / AdvantageScope Field2d widget
    #     self.physics_controller.field.setRobotPose(self.drive_sim.getPose())




    # @override
    def simulation_periodic(self) -> None:
        self.drivetrainSubSys.simulation_periodic()

