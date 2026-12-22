from typing import override

from commands2 import Command

from src.subsystems.drive.drive_handler import DriveHandler, ClaimCommand, DriveTurnAndTranslationCommand

SPEED_THRESHOLD = 0.05  # TODO: Tune


class StopCommand(Command):
    def __init__(self, drive: DriveHandler):
        self.drive = drive
        
        self.addRequirements(
            self.drive.get_dummy_translation(),
            self.drive.get_dummy_turn(),
        )
        
        self.id = self.drive.get_id()
        
        self.drive.push_command(ClaimCommand(self.id, True, True))
    
    @override
    def initialize(self):
        pass
    
    @override
    def execute(self):
        self.drive.push_command(DriveTurnAndTranslationCommand(self.id, 0, 0, 0))
    
    @override
    def end(self, interrupted: bool):
        pass
    
    @override
    def isFinished(self) -> bool:
        module_states = self.drive.get_module_states()  # TODO fix
        
        return all([
            abs(module_states[0].speed) < SPEED_THRESHOLD,
            abs(module_states[1].speed) < SPEED_THRESHOLD,
            abs(module_states[2].speed) < SPEED_THRESHOLD,
            abs(module_states[3].speed) < SPEED_THRESHOLD,
        ])
