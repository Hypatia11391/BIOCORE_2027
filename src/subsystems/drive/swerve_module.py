from math import pi, copysign

from wpilib import RobotBase, DriverStation
from wpilib.simulation import LinearSystemSim_2_1_2
from wpimath.geometry import Rotation2d
from wpimath.kinematics import SwerveModuleState, SwerveModulePosition
from phoenix6.hardware import TalonFX, CANcoder
from phoenix6.configs import TalonFXConfiguration, CANcoderConfiguration
from phoenix6.signals import NeutralModeValue, FeedbackSensorSourceValue
from phoenix6.controls import VelocityVoltage, PositionVoltage
from wpimath.system.plant import LinearSystemId, DCMotor
from wpimath.trajectory import TrapezoidProfile
from wpilib.simulation import DCMotorSim
from phoenix6 import BaseStatusSignal

import src.subsystems.drive.swerve_constants as consts


class SwerveModule:
    def __init__(self, drive_id: int, turn_id: int, cancoder_id: int, cancoder_offset: float):
        self.drive_motor = TalonFX(drive_id)
        self.turn_motor = TalonFX(turn_id)
        
        self.cancoder = CANcoder(cancoder_id)
        
        self.drive_velocity_signal = self.drive_motor.get_velocity()
        self.drive_position_signal = self.drive_motor.get_position()
        self.turn_position_signal = self.turn_motor.get_position()
        
        self.config_motors(cancoder_offset)
        
        self.drive_velocity_requester = VelocityVoltage(0.0)
        self.turn_position_requester = PositionVoltage(0.0)
        
        self.turn_position_signal.refresh()
        self.turn_profile_state = TrapezoidProfile.State(self.turn_position_signal.value, 0.0)
        
        if RobotBase.isSimulation():
            self.init_sim()
        
        self.desired_state = SwerveModuleState()
    
    def init_sim(self) -> None:
        self.drive_gearbox = DCMotor.krakenX60()
        self.drive_plant = LinearSystemId.DCMotorSystem(self.drive_gearbox, consts.DRIVE_J, consts.DRIVE_GEAR_RATIO)
        self.drive_sim = DCMotorSim(self.drive_plant, self.drive_gearbox)
        
        self.turn_gearbox = DCMotor.krakenX44()
        self.turn_plant = LinearSystemId.DCMotorSystem(self.turn_gearbox, consts.TURN_J, consts.TURN_GEAR_RATIO)
        self.turn_sim = DCMotorSim(self.turn_plant, self.turn_gearbox)
        
        self.drive_sim_state = self.drive_motor.sim_state
        self.turn_sim_state = self.turn_motor.sim_state
        self.cancoder_sim_state = self.cancoder.sim_state
        
        self.drive_sim_state.set_supply_voltage(12.0)
        self.turn_sim_state.set_supply_voltage(12.0)
        self.cancoder_sim_state.set_supply_voltage(12.0)
        
        self.drive_ratio = consts.DRIVE_GEAR_RATIO / (2.0 * pi * consts.WHEEL_RADIUS)
    
    def setDesiredState(self, desired_state: SwerveModuleState) -> None:
        current_rot = self.turn_position_signal.value
        current_angle = Rotation2d.fromRotations(current_rot)
        
        self.desired_state = SwerveModuleState(desired_state.speed, desired_state.angle)  # Create copy not to affect caller
        self.desired_state.optimize(current_angle)
        self.desired_state.speed *= (self.desired_state.angle - current_angle).cos()
        
        self.drive_motor.set_control(self.drive_velocity_requester.with_velocity(self.desired_state.speed))
        self.turn_motor.set_control(self.turn_position_requester.with_position(self.desired_state.angle.degrees() / 360))
    
    def config_motors(self, cancoder_offset: float) -> None:
        cancoder_config = CANcoderConfiguration()  # TODO: might need more config, cw vs ccw and sensor range
        cancoder_config.magnet_sensor.magnet_offset = cancoder_offset
        
        status = self.cancoder.configurator.apply(cancoder_config)
        if not status.is_ok():
            raise RuntimeError(f"Failed to configure CANcoder {self.cancoder.device_id}: {status}")
        
        drive_config = TalonFXConfiguration()
        
        drive_config.motor_output.neutral_mode = NeutralModeValue.BRAKE
        drive_config.feedback.sensor_to_mechanism_ratio = consts.DRIVE_GEAR_RATIO / (2.0 * pi * consts.WHEEL_RADIUS)
        
        drive_config.slot0.k_p = consts.DRIVE_K_P
        drive_config.slot0.k_i = consts.DRIVE_K_I
        drive_config.slot0.k_d = consts.DRIVE_K_D
        
        drive_config.slot0.k_s = consts.DRIVE_K_S
        drive_config.slot0.k_v = consts.DRIVE_K_V
        drive_config.slot0.k_a = consts.DRIVE_K_A
        
        status = self.drive_motor.configurator.apply(drive_config)
        if not status.is_ok():
            raise RuntimeError(f"Failed to configure drive TalonFX {self.drive_motor.device_id}: {status}")
        
        turn_config = TalonFXConfiguration()
        
        turn_config.motor_output.neutral_mode = NeutralModeValue.BRAKE
        turn_config.feedback.rotor_to_sensor_ratio = consts.TURN_GEAR_RATIO
        turn_config.closed_loop_general.continuous_wrap = True
        turn_config.feedback.feedback_remote_sensor_id = self.cancoder.device_id
        turn_config.feedback.feedback_sensor_source = FeedbackSensorSourceValue.REMOTE_CANCODER
        
        turn_config.slot0.k_p = consts.TURN_K_P
        turn_config.slot0.k_i = consts.TURN_K_I
        turn_config.slot0.k_d = consts.TURN_K_D
        
        turn_config.slot0.k_s = consts.TURN_K_S
        turn_config.slot0.k_v = consts.TURN_K_V
        turn_config.slot0.k_a = consts.TURN_K_A
        
        status = self.turn_motor.configurator.apply(turn_config)
        if not status.is_ok():
            raise RuntimeError(f"Failed to configure turn TalonFX {self.turn_motor.device_id}: {status}")
    
    def get_state(self) -> SwerveModuleState:
        return SwerveModuleState(self.drive_velocity_signal.value, Rotation2d.fromRotations(self.turn_position_signal.value))
    
    def get_position(self) -> SwerveModulePosition:
        return SwerveModulePosition(self.drive_position_signal.value, Rotation2d.fromRotations(self.turn_position_signal.value))
    
    def update_state_inplace(self, out_state: SwerveModuleState) -> None:
        out_state.speed = self.drive_velocity_signal.value
        out_state.angle = Rotation2d.fromRotations(self.turn_position_signal.value)
    
    def update_position_inplace(self, out_state: SwerveModulePosition) -> None:
        out_state.distance = self.drive_position_signal.value
        out_state.angle = Rotation2d.fromRotations(self.turn_position_signal.value)
    
    def zero_encoder_distance(self, new_position: float = 0) -> None:
        self.drive_position_signal.refresh()
        self.drive_motor.set_position(new_position)
    
    def refresh_signals(self) -> bool:
        status = BaseStatusSignal.refresh_all(
            self.drive_velocity_signal,
            self.drive_position_signal,
            self.turn_position_signal,
            report_error=True,
        )
        return status.is_ok()
    
    def apply_friction(self, voltage: float, k_s: float, velocity: float) -> float:
        if abs(velocity) < 0.05:
            if abs(voltage) <= k_s:
                return 0.0
            return voltage - copysign(k_s, voltage)
        return voltage - copysign(k_s, velocity)
    
    def update_sim(self, dt=0.02) -> None:
        drive_voltage = self.drive_sim_state.motor_voltage
        
        self.drive_sim.setInputVoltage(drive_voltage)
        self.drive_sim.update(dt)
        
        drive_pos_rot = self.drive_sim.getAngularPosition() / (2 * pi) * consts.DRIVE_GEAR_RATIO
        drive_rot_per_sec = self.drive_sim.getAngularVelocity() / (2 * pi) * consts.DRIVE_GEAR_RATIO
        
        self.drive_sim_state.set_raw_rotor_position(drive_pos_rot)
        self.drive_sim_state.set_rotor_velocity(drive_rot_per_sec)
        
        turn_voltage = self.turn_sim_state.motor_voltage
        
        self.turn_sim.setInputVoltage(turn_voltage)
        self.turn_sim.update(dt)
        
        turn_pos_rot = self.turn_sim.getAngularPosition() / (2 * pi) * consts.TURN_GEAR_RATIO
        turn_rot_per_sec = self.turn_sim.getAngularVelocity() / (2 * pi) * consts.TURN_GEAR_RATIO
        
        turn_mech_rot = self.turn_sim.getAngularPosition() / (2 * pi)
        turn_mech_rps = self.turn_sim.getAngularVelocity() / (2 * pi)
        
        self.cancoder_sim_state.set_raw_position(turn_mech_rot)
        self.cancoder_sim_state.set_velocity(turn_mech_rps)
        
        self.turn_sim_state.set_raw_rotor_position(turn_pos_rot)
        self.turn_sim_state.set_rotor_velocity(turn_rot_per_sec)
