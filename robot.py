import time

import wpilib
from commands2 import CommandScheduler
from wpilib.simulation import pauseTiming, resumeTiming, stepTiming

from src.network_server.network_server import NetworkServer
from src.robot_container import RobotContainer


class Robot(wpilib.TimedRobot):
    def robotInit(self):
        print("INFO: Robot initiation sequence")
        
        self.robot_container = RobotContainer()
        
        self.autonomous_command = self.robot_container.get_autonomous_command()
    
    def autonomousInit(self) -> None:
        self.autonomous_command = self.robot_container.get_autonomous_command()
        
        CommandScheduler.getInstance().schedule(self.autonomous_command)
    
    def autonomousPeriodic(self) -> None:
        pass
    
    def teleopInit(self) -> None:
        if CommandScheduler.getInstance().isScheduled(self.autonomous_command):
            self.autonomous_command.cancel()
        self.autonomous_command.cancel()
        self.robot_container.pose_handler.reset_pose_offset()
        self.robot_container.autonomus_disable()
    
    def teleopPeriodic(self) -> None:
        pass
    
    def testInit(self) -> None:
        pass
    
    def testPeriodic(self) -> None:
        pass
    
    def disabledPeriodic(self) -> None:
        pass
    
    def robotPeriodic(self) -> None:
        CommandScheduler.getInstance().run()
        
        NetworkServer.get_instance().set_float("v", wpilib.RobotController.getBatteryVoltage())
        
        self.robot_container.periodic()
    
    def simulationPeriodic(self) -> None:
        pass
