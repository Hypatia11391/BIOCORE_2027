from typing import override

from commands2 import Command, CommandScheduler
from wpilib import DriverStation, Joystick, RobotBase

from src.constants import MAX_TELOP_SPEED
from src.buttons import Buttons
from src.subsystems.drive.drive_handler import DriveHandler, DriveTurnAndTranslationCommand, ClaimCommand


class DriveTelop(Command):
    def __init__(self, drive_handler: DriveHandler, controller: Joystick, homing_sequence_command: Command) -> None:
        
        self.drive_handler = drive_handler
        self.controller = controller
        
        self.drive_id = self.drive_handler.get_id()
        
        self.homing_sequence_command = homing_sequence_command
        
        self.addRequirements(
            self.drive_handler.get_dummy_translation(),
            self.drive_handler.get_dummy_turn(),
        )
    
    @override
    def initialize(self) -> None:
        self.drive_handler.push_command(
            ClaimCommand(self.drive_id, claim_translation=True, claim_turn=True),
        )
        
        if not DriverStation.isTeleopEnabled():
            self.drive_handler.push_command(DriveTurnAndTranslationCommand(self.drive_id, 0.0, 0.0, 0.0))
    
    @override
    def execute(self) -> None:
        forward_speed = -self.get_controller_axis(1)
        strafe_speed = self.get_controller_axis(0)
        turn_speed = -self.get_controller_axis(4)
        
        forward_speed = 0 if abs(forward_speed) < 0.05 else forward_speed
        strafe_speed = 0 if abs(strafe_speed) < 0.05 else strafe_speed
        turn_speed = 0 if abs(turn_speed) < 0.05 else turn_speed
        
        drive_command = DriveTurnAndTranslationCommand(
            self.drive_id,
            forward_speed * MAX_TELOP_SPEED,
            strafe_speed * MAX_TELOP_SPEED,
            turn_speed * MAX_TELOP_SPEED,
        )
        
        self.drive_handler.push_command(drive_command)
        
        x_homing_sequence = self.controller.getRawButton(Buttons.X.value)
        
        if x_homing_sequence:
            CommandScheduler.getInstance().schedule(self.homing_sequence_command)
    
    @override
    def end(self, interrupted: bool) -> None:
        pass
    
    @override
    def isFinished(self) -> bool:
        return False
    
    def get_controller_axis(self, axis) -> float:
        if not DriverStation.isTeleopEnabled():
            return 0
        if self.controller.getAxisCount() == 0 and RobotBase.isSimulation():
            return 0
        else:
            return self.controller.getRawAxis(axis)
