from math import pi, copysign
from typing import override
import traceback

from wpilib import RobotBase, DriverStation
from wpilib.simulation import LinearSystemSim_2_1_2
from wpimath.geometry import Rotation2d
from wpimath.kinematics import SwerveModuleState, SwerveModulePosition
from phoenix6.hardware import TalonFX, CANcoder
from phoenix6.configs import TalonFXConfiguration, CANcoderConfiguration
from phoenix6.signals import NeutralModeValue, FeedbackSensorSourceValue, StaticFeedforwardSignValue
from phoenix6.controls import DutyCycleOut, PositionVoltage, VelocityVoltage
from wpimath.system.plant import LinearSystemId, DCMotor
from wpimath.trajectory import TrapezoidProfile
from wpimath.units import volts
from wpilib.simulation import DCMotorSim
from phoenix6 import BaseStatusSignal

import src.subsystems.drive.swerve_constants as consts
from src.subsystems.abstract_controller.motor_controller import MotorConstants, MotorControlModes, BaseSimulatableMotorController


class SwerveDriveMotor(BaseSimulatableMotorController):
    def __init__(self, motor_id: int, motor_name: str):
        self.motor = TalonFX(motor_id)
        
        self.output_signal = self.motor.get_duty_cycle()
        self.position_signal = self.motor.get_position()
        self.velocity_signal = self.motor.get_velocity()
        
        self.control_mode: MotorControlModes = MotorControlModes.VELOCITY_TORQUE_VOLTAGE
        
        self.requester: DutyCycleOut | VelocityVoltage = VelocityVoltage(0.0)
        
        self.applied_output: float = 0
        self.position_setpoint: float = 0
        self.velocity_setpoint: float = 0
        self.acceraration_setpoint: float = 0
        self.feed_forward_voltage: float = 0
        
        super().__init__(
            motor_name,
            [
                MotorControlModes.PERCENTAGE_OUTPUT,
                MotorControlModes.VELOCITY_TORQUE_VOLTAGE,
            ],
            MotorConstants(
                consts.DRIVE_K_P,
                consts.DRIVE_K_I,
                consts.DRIVE_K_D,
                consts.DRIVE_K_S,
                consts.DRIVE_K_V,
                consts.DRIVE_K_A,
                consts.DRIVE_K_G,
            ),
            tuning=True,
        )
        
        self.config_motor()
    
    @override
    def sim_init(self) -> None:
        self.motor_gearbox = DCMotor.krakenX60()
        self.motor_plant = LinearSystemId.DCMotorSystem(self.motor_gearbox, consts.DRIVE_J, consts.DRIVE_GEAR_RATIO)
        self.motor_sim = DCMotorSim(self.motor_plant, self.motor_gearbox)
        
        self.motor_sim_state = self.motor.sim_state
        
        self.motor_sim_state.set_supply_voltage(12.0)
    
    @override
    def config_motor(self) -> None:
        motor_config = TalonFXConfiguration()
        
        motor_config.motor_output.neutral_mode = NeutralModeValue.BRAKE
        motor_config.feedback.sensor_to_mechanism_ratio = consts.DRIVE_GEAR_RATIO / (2.0 * pi * consts.WHEEL_RADIUS)
        
        motor_config.slot0.k_p = self.control_consts.kP
        motor_config.slot0.k_i = self.control_consts.kI
        motor_config.slot0.k_d = self.control_consts.kD
        
        motor_config.slot0.k_s = self.control_consts.kS
        motor_config.slot0.k_v = self.control_consts.kV
        motor_config.slot0.k_a = self.control_consts.kA
        
        motor_config.slot0.k_g = self.control_consts.kG
        
        motor_config.current_limits.stator_current_limit = 40
        motor_config.current_limits.stator_current_limit_enable = True
        
        status = self.motor.configurator.apply(motor_config)
        if not status.is_ok():
            raise RuntimeError(f"Failed to configure drive TalonFX {self.motor.device_id}: {status}")
    
    @override
    def set_control_mode(self, control_mode: MotorControlModes) -> None:
        self.control_mode = control_mode
        
        match self.control_mode:
            case MotorControlModes.PERCENTAGE_OUTPUT:
                self.requester = DutyCycleOut(0.0)
            case MotorControlModes.VELOCITY_TORQUE_VOLTAGE:
                self.requester = VelocityVoltage(0.0)
    
    @override
    def set_constants(self, motor_constants: MotorConstants) -> None:
        super().set_constants(motor_constants)
        
        self.config_motor()
    
    @override
    def set_setpoint(
        self,
        position_setpoint: float = 0,
        velocity_setpoint: float = 0,
        acceraration_setpoint: float = 0,
        applied_output: float = 0,
        feed_forward_voltage: float = 0,
    ) -> None:
        self.position_setpoint = position_setpoint
        self.velocity_setpoint = velocity_setpoint
        self.acceraration_setpoint = acceraration_setpoint
        self.applied_output = applied_output
        self.feed_forward_voltage = feed_forward_voltage
        
        match self.requester:
            case DutyCycleOut():
                self.motor.set_control(self.requester.with_output(self.applied_output))
            case VelocityVoltage():
                self.requester.with_velocity(self.velocity_setpoint)
                self.requester.with_feed_forward(self.feed_forward_voltage)
                self.motor.set_control(self.requester)
    
    def refresh_signals(self) -> bool:
        status = BaseStatusSignal.refresh_all(
            self.output_signal,
            self.position_signal,
            self.velocity_signal,
            report_error=True,
        )
        
        return status.is_ok()
    
    @override
    def get_applied_output(self) -> float:
        return self.output_signal.value
    
    @override
    def get_position(self) -> float:
        return self.position_signal.value
    
    @override
    def get_velocity(self) -> float:
        return self.velocity_signal.value
    
    @override
    def get_motor_control_mode(self) -> MotorControlModes:
        return self.control_mode
    
    @override
    def sim_periodic(self, dt: float = 0.02) -> None:
        motor_voltage = self.motor_sim_state.motor_voltage
        
        self.motor_sim.setInputVoltage(motor_voltage)
        self.motor_sim.update(dt)
        
        motor_pos_rot = self.motor_sim.getAngularPosition() / (2 * pi) * consts.DRIVE_GEAR_RATIO
        motor_rot_per_sec = self.motor_sim.getAngularVelocity() / (2 * pi) * consts.DRIVE_GEAR_RATIO
        
        self.motor_sim_state.set_raw_rotor_position(motor_pos_rot)
        self.motor_sim_state.set_rotor_velocity(motor_rot_per_sec)
    
    @override
    def periodic(self, dt: float = 0.02) -> None:
        super().periodic()
        
        self.refresh_signals()
    
    def zero_encoder_distance(self, new_position: float = 0) -> None:
        self.position_signal.refresh()
        self.motor.set_position(new_position)


class SwerveSteerMotor(BaseSimulatableMotorController):
    def __init__(self, motor_id: int, cancoder_id: int, motor_name: str, cancoder_offset: float):
        self.cancoder_offset = cancoder_offset
        
        self.motor = TalonFX(motor_id)
        
        self.cancoder = CANcoder(cancoder_id)
        
        self.output_signal = self.motor.get_duty_cycle()
        self.position_signal = self.motor.get_position()
        self.velocity_signal = self.motor.get_velocity()
        
        self.control_mode: MotorControlModes = MotorControlModes.POSITION_CONTROL
        
        self.requester: DutyCycleOut | PositionVoltage = PositionVoltage(0.0)
        
        self.applied_output: float = 0
        self.position_setpoint: float = 0
        self.velocity_setpoint: float = 0
        self.acceraration_setpoint: float = 0
        
        super().__init__(
            motor_name, [
                MotorControlModes.PERCENTAGE_OUTPUT,
                MotorControlModes.POSITION_CONTROL,
                MotorControlModes.MOTION_PROFILING,
            ], MotorConstants(
                consts.TURN_K_P,
                consts.TURN_K_I,
                consts.TURN_K_D,
                consts.TURN_K_S,
                consts.TURN_K_V,
                consts.TURN_K_A,
                consts.TURN_K_G,
            ), tuning=True)
        
        self.config_motor()
    
    @override
    def sim_init(self) -> None:
        self.motor_gearbox = DCMotor.krakenX44()
        self.motor_plant = LinearSystemId.DCMotorSystem(self.motor_gearbox, consts.TURN_J, consts.TURN_GEAR_RATIO)
        self.motor_sim = DCMotorSim(self.motor_plant, self.motor_gearbox)
        
        self.motor_sim_state = self.motor.sim_state
        self.cancoder_sim_state = self.cancoder.sim_state
        
        self.motor_sim_state.set_supply_voltage(12.0)
        self.cancoder_sim_state.set_supply_voltage(12.0)
    
    @override
    def config_motor(self) -> None:
        cancoder_config = CANcoderConfiguration()  # TODO: might need more config, cw vs ccw and sensor range
        cancoder_config.magnet_sensor.magnet_offset = self.cancoder_offset
        
        status = self.cancoder.configurator.apply(cancoder_config)
        if not status.is_ok():
            raise RuntimeError(f"Failed to configure CANcoder {self.cancoder.device_id}: {status}")
        
        motor_config = TalonFXConfiguration()
        
        motor_config.motor_output.neutral_mode = NeutralModeValue.BRAKE
        motor_config.feedback.sensor_to_mechanism_ratio = 1.0
        
        motor_config.slot0.k_p = self.control_consts.kP
        motor_config.slot0.k_i = self.control_consts.kI
        motor_config.slot0.k_d = self.control_consts.kD
        
        motor_config.slot0.k_s = self.control_consts.kS
        motor_config.slot0.k_v = self.control_consts.kV
        motor_config.slot0.k_a = self.control_consts.kA
        
        motor_config.slot0.k_g = self.control_consts.kG
        
        motor_config.motor_output.neutral_mode = NeutralModeValue.BRAKE
        motor_config.feedback.rotor_to_sensor_ratio = consts.TURN_GEAR_RATIO
        motor_config.closed_loop_general.continuous_wrap = True
        motor_config.feedback.feedback_remote_sensor_id = self.cancoder.device_id
        motor_config.feedback.feedback_sensor_source = FeedbackSensorSourceValue.REMOTE_CANCODER
        motor_config.slot0.static_feedforward_sign = StaticFeedforwardSignValue.USE_CLOSED_LOOP_SIGN
        
        status = self.motor.configurator.apply(motor_config)
        if not status.is_ok():
            raise RuntimeError(f"Failed to configure steer TalonFX {self.motor.device_id}: {status}")
    
    @override
    def set_control_mode(self, control_mode: MotorControlModes) -> None:
        if control_mode not in self.supported_control_modes:
            raise RuntimeError(f"Cannot set steer TalonFX {self.motor.device_id} to control mode: {control_mode.name}\n\tSupported control modes are {self.supported_control_modes}")
        
        self.control_mode = control_mode
        
        match self.control_mode:
            case MotorControlModes.PERCENTAGE_OUTPUT:
                self.requester = DutyCycleOut(0.0)
            case MotorControlModes.POSITION_CONTROL | MotorControlModes.MOTION_PROFILING:
                self.requester = PositionVoltage(0.0)
    
    @override
    def set_constants(self, motor_constants: MotorConstants) -> None:
        super().set_constants(motor_constants)
        
        self.config_motor()
    
    def set_setpoint(
        self,
        applied_output: float = 0,
        position_setpoint: float = 0,
        velocity_setpoint: float = 0,
        acceraration_setpoint: float = 0,
    ) -> None:
        self.applied_output = applied_output
        self.position_setpoint = position_setpoint
        self.velocity_setpoint = velocity_setpoint
        self.acceraration_setpoint = acceraration_setpoint
        
        match self.requester:
            case DutyCycleOut():
                self.motor.set_control(self.requester.with_output(applied_output))
            case PositionVoltage():
                if self.control_mode == MotorControlModes.POSITION_CONTROL:
                    self.motor.set_control(self.requester.with_position(self.position_setpoint))
                else:
                    self.requester.with_position(self.position_setpoint)
                    self.requester.with_velocity(self.velocity_setpoint)
                    self.requester.with_feed_forward(self.acceraration_setpoint * self.control_consts.kA)
                    self.motor.set_control(self.requester)
    
    def refresh_signals(self) -> bool:
        status = BaseStatusSignal.refresh_all(
            self.output_signal,
            self.position_signal,
            self.velocity_signal,
            report_error=True,
        )
        
        return status.is_ok()
    
    @override
    def get_applied_output(self) -> float:
        return self.output_signal.value
    
    @override
    def get_position(self) -> float:
        return self.position_signal.value
    
    @override
    def get_velocity(self) -> float:
        return self.velocity_signal.value
    
    @override
    def get_motor_control_mode(self) -> MotorControlModes:
        return self.control_mode
    
    @override
    def sim_periodic(self, dt: float = 0.02) -> None:
        motor_voltage = self.motor_sim_state.motor_voltage
        
        self.motor_sim.setInputVoltage(motor_voltage)
        self.motor_sim.update(dt)
        
        motor_pos_rot = self.motor_sim.getAngularPosition() / (2 * pi) * consts.TURN_GEAR_RATIO
        motor_rot_per_sec = self.motor_sim.getAngularVelocity() / (2 * pi) * consts.TURN_GEAR_RATIO
        
        motor_mech_rot = self.motor_sim.getAngularPosition() / (2 * pi)
        motor_mech_rps = self.motor_sim.getAngularVelocity() / (2 * pi)
        
        self.cancoder_sim_state.set_raw_position(motor_mech_rot)
        self.cancoder_sim_state.set_velocity(motor_mech_rps)
        
        self.motor_sim_state.set_raw_rotor_position(motor_pos_rot)
        self.motor_sim_state.set_rotor_velocity(motor_rot_per_sec)
    
    @override
    def periodic(self, dt: float = 0.02) -> None:
        super().periodic(dt)
        
        self.refresh_signals()


class SwerveModule:
    def __init__(self, module_name: str, drive_id: int, turn_id: int, cancoder_id: int, cancoder_offset: float):
        self.drive_controller = SwerveDriveMotor(drive_id, f"{module_name}-drive")
        self.steer_controller = SwerveSteerMotor(turn_id, cancoder_id, f"{module_name}-steer", cancoder_offset)
        
        # self.drive_controller.set_control_mode(MotorControlModes.PERCENTAGE_OUTPUT)
        # self.steer_controller.set_control_mode(MotorControlModes.PERCENTAGE_OUTPUT)
        
        self.desired_state = SwerveModuleState()
    
    def setDesiredState(self, desired_state: SwerveModuleState, drive_voltage_feed_forward: volts = 0) -> None:
        current_rot = self.steer_controller.get_position()
        current_angle = Rotation2d.fromRotations(current_rot)
        
        self.desired_state = SwerveModuleState(desired_state.speed, desired_state.angle)  # Create copy not to affect caller
        self.desired_state.optimize(current_angle)
        self.desired_state.speed *= (self.desired_state.angle - current_angle).cos()
        
        self.drive_controller.set_setpoint(
            velocity_setpoint=self.desired_state.speed,
            feed_forward_voltage=drive_voltage_feed_forward,
        )
        self.steer_controller.set_setpoint(position_setpoint=self.desired_state.angle.radians() / (2 * pi))
        # self.drive_controller.set_setpoint(applied_output=-0.1)
        # self.steer_controller.set_setpoint(applied_output=0.1)
    
    def get_state(self) -> SwerveModuleState:
        return SwerveModuleState(
            self.drive_controller.get_velocity(),
            Rotation2d.fromRotations(self.steer_controller.get_position()),
        )
    
    def get_position(self) -> SwerveModulePosition:
        return SwerveModulePosition(
            self.drive_controller.get_position(),
            Rotation2d.fromRotations(self.steer_controller.get_position()),
        )
    
    def update_state_inplace(self, out_state: SwerveModuleState) -> None:
        out_state.speed = self.drive_controller.get_velocity()
        out_state.angle = Rotation2d.fromRotations(self.steer_controller.get_position())
    
    def update_position_inplace(self, out_state: SwerveModulePosition) -> None:
        out_state.distance = self.drive_controller.get_position()
        out_state.angle = Rotation2d.fromRotations(self.steer_controller.get_position())
    
    def zero_encoder_distance(self, new_position: float = 0) -> None:
        self.drive_controller.zero_encoder_distance(new_position)
    
    def periodic(self, dt: float = 0.02):
        self.drive_controller.periodic(dt)
        self.steer_controller.periodic(dt)
