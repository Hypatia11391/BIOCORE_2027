from typing import override

from commands2 import Command, CommandScheduler
from wpilib import Joystick

import src.commands.operation_constants as operation_consts
from src.buttons import Buttons
from src.joysticks_axes import JoystickAxes


class OperateTelop(Command):

    def __init__(
        self,
        controller: Joystick,
    ) -> None:
        super().__init__()
        self.controller = controller

        self.intake_lift_state = operation_consts.IntakeLiftState.OFF.value
        self.intake_feed_state = operation_consts.IntakeFeedState.OFF.value

    @override
    def initialize(self) -> None:
        pass

    @override
    def execute(self) -> None:
        pass

    @override
    def end(self, interrupted: bool) -> None:
        pass

    @override
    def isFinished(self) -> bool:
        return False
