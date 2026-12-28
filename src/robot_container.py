import math

from commands2 import Command, cmd, DeferredCommand, CommandScheduler
from pathplannerlib.auto import NamedCommands, PathPlannerAuto, AutoBuilder
from pathplannerlib.auto import PathPlannerAuto
from pathplannerlib.logging import PathPlannerLogging
from pathplannerlib.path import PathConstraints
from wpilib import DriverStation, Field2d, Joystick, SmartDashboard
from wpimath.estimator import SwerveDrive4PoseEstimator3d
from wpimath.geometry import Rotation2d, Translation3d, Pose2d
from wpimath.kinematics import SwerveDrive4Kinematics, MecanumDriveWheelPositions
from wpimath.controller import PIDController

#import src.subsystems
from src.pose_estimation.pose_handler import PoseHandler
import src.constants as consts
import src.subsystems.drive.drive_train_constants as drive_consts
from src.commands.drive_telop import DriveTelop
from src.commands.operate_telop import OperateTelop
from src.commands.turn_to import TurnToCommand
from src.commands.stop import StopCommand
from src.navx.navx import Navx
from src.network_server.network_server import NetworkServer
from src.subsystems.drive.drive_train_swerve import DriveTrainSwerve
import src.subsystems.drive.swerve_constants as swerve_consts
from src.subsystems.drive.drive_handler import DriveHandler


class RobotContainer:
    def __init__(self):
        self.navx = Navx()
        
        self.kinematics = SwerveDrive4Kinematics(
            swerve_consts.FL_LOCATION,
            swerve_consts.FR_LOCATION,
            swerve_consts.RL_LOCATION,
            swerve_consts.RR_LOCATION,
        )
        
        self.field = Field2d()
        
        self.drive_handler = DriveHandler(DriveTrainSwerve(self.navx, self.kinematics))
        
        #self.pose_estimator = SwerveDrive4PoseEstimator3d(
        #    self.kinematics,
        #    self.navx.get_full_rotation(),
        #    self.drive_handler.get_module_positions(),
        #    consts.STARTING_POSE,
        #)
        
        # Have to do it this order because constructing the pose estimator,
        # takes module positions which require construction the drive train to get
        #self.drive_handler.set_pose_estimator(self.pose_estimator)
        
        self.field = Field2d()
        
        self.pose_handler = PoseHandler(self.drive_handler)  # <--------------------------------ToDo
        
        self.controller_drive = Joystick(0)
        self.controller_operate = Joystick(1)
        
        self.drive_handler.get_dummy_translation().setDefaultCommand(DriveTelop(self.drive_handler, self.controller_drive))
        
        self.autonomous_command = cmd.none()
        
        NetworkServer.get_instance().set_string_list("auto-list", ["Drive Forward 1m and Turn 90 Clockwise", "Drive Forward 1m", "Drive With Turn", "Turn 90 Clockwise"])
        
        # PathPlannerLogging.setLogActivePathCallback(lambda poses: self.field.getObject("trajectory").setPoses(poses))
    
    def get_autonomous_command(self) -> Command:
        command_str = NetworkServer.get_instance().get_string("selected-auto")
        
        print(command_str)
        
        if command_str != "":
            self.autonomous_command = PathPlannerAuto(command_str)
            self.autonomous_command = self.autonomous_command.beforeStarting(
                lambda *args: NetworkServer.get_instance().set_bool("is-in-auto", True),
            )
            self.autonomous_command = self.autonomous_command.finallyDo(
                lambda *args: NetworkServer.get_instance().set_bool("is-in-auto", False),
            )
        
        else:
            self.autonomous_command = cmd.none()
        
        self.autonomous_command.addRequirements(
            self.drive_handler.get_dummy_turn(),
            self.drive_handler.get_dummy_translation(),
        )
        return self.autonomous_command
    
    def periodic(self) -> None:
        pose_before_yaw_zero = None
        if not self.navx.zeroed:
            pose_before_yaw_zero = self.pose_estimator.getEstimatedPosition()
        
        self.navx.periodic()
        if pose_before_yaw_zero is not None and self.navx.zeroed:
            self.pose_estimator.update(
                self.navx.get_full_rotation(),
                self.drive_handler.get_module_positions(),
            )
            self.pose_estimator.resetPose(pose_before_yaw_zero)
        
        relative_speeds = self.drive_handler.get_relative_speeds()
        self.field.setRobotPose(self.pose_estimator.getEstimatedPosition().toPose2d())
        # self.field.getObject("velocity").setPose(
        #     relative_speeds.vx,
        #     relative_speeds.vy,
        #     Rotation2d(relative_speeds.omega),
        # )
        
        self.pose_handler.periodic()
        
        self.field.setRobotPose(self.pose_handler.get_pose_2d(0))
        self.field.getObject("velocity").setPose(
            self.drive_handler.get_relative_speeds().vx,
            self.drive_handler.get_relative_speeds().vy,
            Rotation2d(self.drive_handler.get_relative_speeds().omega),
        )
        
        if not DriverStation.isAutonomous():
            self.field.getObject("trajectory").setPoses([])
        
        NetworkServer.get_instance().set_field("field", self.field, relative_speeds)
        # SmartDashboard.putData("Field", self.field)
        
        if not CommandScheduler.getInstance().isScheduled(self.autonomous_command):
            self.drive_handler.periodic()
