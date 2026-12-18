from math import pi, copysign

from wpilib import RobotBase, RobotController
from wpilib.simulation import LinearSystemSim_2_1_2
from wpimath.geometry import Rotation2d
from wpimath.kinematics import SwerveModuleState, SwerveModulePosition
from phoenix6.hardware import TalonFX, CANcoder
from phoenix6.configs import TalonFXConfiguration, CANcoderConfiguration
from phoenix6.signals import NeutralModeValue, FeedbackSensorSourceValue
from phoenix6.controls import VelocityVoltage, MotionMagicVoltage
from wpimath.controller import SimpleMotorFeedforwardMeters
from wpimath.system.plant import LinearSystemId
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
        self.turn_position_requester = MotionMagicVoltage(0.0)
        
        if RobotBase.isSimulation():
            self.init_sim()
        
        self.desired_state = SwerveModuleState()
    
    def init_sim(self) -> None:
        drive_plant = LinearSystemId.DCMotorSystem(
            consts.DRIVE_K_V,
            consts.DRIVE_K_A,
        )
        self.drive_sim = LinearSystemSim_2_1_2(drive_plant)
        
        turn_plant = LinearSystemId.DCMotorSystem(
            consts.TURN_K_V,
            consts.TURN_K_A,
        )
        self.turn_sim = LinearSystemSim_2_1_2(turn_plant)
        
        self.drive_sim_state = self.drive_motor.sim_state
        self.turn_sim_state = self.turn_motor.sim_state
        self.cancoder_sim_state = self.cancoder.sim_state
        
        self.drive_sim_state.set_supply_voltage(12.0)
        self.turn_sim_state.set_supply_voltage(12.0)
        self.cancoder_sim_state.set_supply_voltage(12.0)
        
        self.drive_ratio = consts.DRIVE_GEAR_RATIO / (2.0 * pi * consts.WHEEL_RADIUS)
    
    def setDesiredState(self, desired_state: SwerveModuleState) -> None:
        self.desired_state = desired_state
        self.desired_state.optimize(Rotation2d.fromRotations(self.turn_position_signal.value))
        
        self.drive_motor.set_control(self.drive_velocity_requester.with_velocity(self.desired_state.speed))
        self.turn_motor.set_control(self.turn_position_requester.with_position(self.desired_state.angle.radians() / (2.0 * pi)))
    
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
        turn_config.motion_magic.motion_magic_cruise_velocity = consts.TURN_MAX_VELOCITY
        turn_config.motion_magic.motion_magic_acceleration = consts.TURN_MAX_ACCELERATION
        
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
    
    def _apply_friction(self, voltage: float, k_s: float, velocity: float) -> float:
        if abs(voltage) - k_s <= 1e-4:
            return 0.0
        print(voltage - copysign(k_s, voltage), voltage, k_s, velocity)
        return voltage - copysign(k_s, voltage)
    
    def update_sim(self, dt: float = 0.020) -> None:
        print(self.desired_state, self.get_state())
        print(self.turn_position_signal.value)
        drive_voltage = self.drive_sim_state.motor_voltage
        drive_vel_mps = self.drive_sim.getOutput(1)
        
        if drive_voltage != 0.0 or abs(drive_vel_mps) > 1e-4:
            drive_v = self._apply_friction(drive_voltage, consts.DRIVE_K_S, drive_vel_mps)
            self.drive_sim.setInput([drive_v])
            self.drive_sim.update(dt)
            
            drive_pos_m = self.drive_sim.getOutput(0)
            drive_vel_mps = self.drive_sim.getOutput(1)
            
            self.drive_sim_state.set_raw_rotor_position(drive_pos_m * self.drive_ratio)
            self.drive_sim_state.set_rotor_velocity(drive_vel_mps * self.drive_ratio)
        
        turn_voltage = self.turn_sim_state.motor_voltage
        turn_vel_radps = self.turn_sim.getOutput(1)
        
        if turn_voltage != 0.0 or abs(turn_vel_radps) > 1e-4:
            turn_v = self._apply_friction(turn_voltage, consts.TURN_K_S, turn_vel_radps)
            self.turn_sim.setInput([turn_v])
            self.turn_sim.update(dt)
            
            turn_pos_rad = self.turn_sim.getOutput(0)
            turn_vel_radps = self.turn_sim.getOutput(1)
            
            turn_pos_rot = turn_pos_rad
            turn_vel_rps = turn_vel_radps
            
            self.cancoder_sim_state.set_raw_position(turn_pos_rot)
            self.cancoder_sim_state.set_velocity(turn_vel_rps)
            
            self.turn_sim_state.set_raw_rotor_position(turn_pos_rot * consts.TURN_GEAR_RATIO)
            self.turn_sim_state.set_rotor_velocity(turn_vel_rps * consts.TURN_GEAR_RATIO)
