from __future__ import annotations
from abc import ABC, abstractmethod
from enum import IntEnum
from dataclasses import dataclass, fields, astuple
from collections import Counter, defaultdict
from typing import ClassVar

from wpilib import RobotBase

from src.network_server.network_server import NetworkServer


class MotorControlModes(IntEnum):
    PERCENTAGE_OUTPUT = 0
    POSITION_CONTROL = 1
    VELOCITY_CONTROL = 2
    MOTION_PROFILING = 3
    VELOCITY_TORQUE_VOLTAGE = 4


@dataclass
class MotorConstants:
    kP: float = 0
    kI: float = 0
    kD: float = 0
    kS: float = 0
    kV: float = 0
    kA: float = 0
    kG: float = 0


# class MotorCommands(IntEnum):
#     SET_CONTROL_MODE = 0
#     SET_POSITION_SETPOINT = 1
#     SET_VELOCITY_SETPOINT = 2
#     SET_APPLIED_OUTPUT_SETPOINT = 3


class BaseMotorController(ABC):
    motor_counts = Counter()
    motors: ClassVar[defaultdict[str, list[BaseMotorController]]] = defaultdict(list)
    
    def __init__(
        self,
        motor_name: str,
        supported_control_modes: list[MotorControlModes],
        control_consts: MotorConstants,
        tuning=False,
    ):
        self.motor_id = self.motor_counts[motor_name]
        if len(self.motors[motor_name]) != self.motor_id:
            raise RuntimeError("Wrong number of motors")
        
        self.motor_counts[motor_name] += 1
        self.motors[motor_name].append(self)
        
        self.control_consts = control_consts
        
        self.supported_control_modes = supported_control_modes
        
        self.tuning = tuning
        
        if tuning:
            self.tuning_version_number = 0
            
            self.table = NetworkServer.get_instance().get_sub_table("motors").get_sub_table(motor_name)
            
            if self.motor_id == 0:
                self.table.set_int_list("supported-control-modes", self.supported_control_modes)
                self.table.set_float_list("consts", astuple(self.control_consts))
    
    @abstractmethod
    def config_motor(self) -> None:
        pass
    
    @abstractmethod
    def set_control_mode(self, control_mode: MotorControlModes) -> None:
        pass
    
    @abstractmethod
    def set_constants(self, motor_constants: MotorConstants) -> None:
        self.control_consts = motor_constants
    
    @abstractmethod
    def set_setpoint(
        self,
        position_setpoint: float = 0,
        velocity_setpoint: float = 0,
        acceraration_setpoint: float = 0,
        applied_output: float = 0,
    ) -> None:
        pass
    
    @abstractmethod
    def get_position(self) -> float:
        pass
    
    @abstractmethod
    def get_velocity(self) -> float:
        pass
    
    @abstractmethod
    def get_applied_output(self) -> float:
        pass
    
    @abstractmethod
    def get_motor_control_mode(self) -> MotorControlModes:
        pass
    
    @abstractmethod
    def periodic(self) -> None:
        if self.tuning:
            dashboard_version_number = self.table.get_int("dashboard-ver-num")
            
            if dashboard_version_number > self.tuning_version_number:
                data = self.table.get_float_list("consts")
                
                if len(data) == len(fields(MotorConstants)):
                    self.set_constants(MotorConstants(*data))
                
                self.tuning_version_number = dashboard_version_number
                self.config_motor()
            
            if self.motor_id == 0:
                self.table.set_float("position", self.get_position())
                self.table.set_float("velocity", self.get_velocity())
                self.table.set_float("applied-output", self.get_applied_output())


class BaseSimulatableMotorController(BaseMotorController):
    def __init__(
        self,
        motor_name: str,
        supported_control_modes: list[MotorControlModes],
        control_consts: MotorConstants,
        tuning=False,
    ):
        super().__init__(motor_name, supported_control_modes, control_consts, tuning)
        
        if RobotBase.isSimulation():
            self.sim_init()
    
    @abstractmethod
    def sim_init(self) -> None:
        pass
    
    @abstractmethod
    def sim_periodic(self, dt: float = 0.02) -> None:
        pass
    
    @abstractmethod
    def periodic(self, dt: float = 0.02) -> None:
        super().periodic()
        
        if RobotBase.isSimulation():
            self.sim_periodic(dt)
