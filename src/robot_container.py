import math

from commands2 import Command, cmd, DeferredCommand
from pathplannerlib.auto import NamedCommands, PathPlannerAuto, AutoBuilder
from pathplannerlib.auto import PathPlannerAuto
from pathplannerlib.logging import PathPlannerLogging
from pathplannerlib.path import PathConstraints
from wpilib import DriverStation, Field2d, Joystick, SmartDashboard
from wpimath.estimator import SwerveDrive4PoseEstimator3d
from wpimath.geometry import Rotation2d, Translation3d, Pose2d
from wpimath.kinematics import SwerveDrive4Kinematics, MecanumDriveWheelPositions
from wpimath.controller import PIDController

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
        
        self.pose_estimator = SwerveDrive4PoseEstimator3d(
            self.kinematics,
            self.navx.get_full_rotation(),
            self.drive_handler.get_module_positions(),
            consts.STARTING_POSE,
        )
        
        # Have to do it this order because constructing the pose estimator,
        # takes module positions which require construction the drive train to get
        self.drive_handler.set_pose_estimator(self.pose_estimator)
        
        self.controller_drive = Joystick(0)
        self.controller_operate = Joystick(1)
        
        self.drive_handler.get_dummy_translation().setDefaultCommand(DriveTelop(
            self.drive_handler,
            self.controller_drive,
            self.get_homing_sequence_command(),
        ))
        
        self.autonomous_command = cmd.none()
        
        NetworkServer.getInstance().set_string_list("auto-list", ["Drive Forward 1m and Turn 90 Clockwise", "Drive Forward 1m", "Drive With Turn", "Turn 90 Clockwise"])
        
        PathPlannerLogging.setLogActivePathCallback(lambda poses: self.field.getObject("trajectory").setPoses(poses))
    
    def get_autonomous_command(self) -> Command:
        
        command_str = NetworkServer.getInstance().get_string("selected-auto")
        
        print(command_str)
        
        if command_str != "":
            self.autonomous_command = PathPlannerAuto(command_str)
            self.autonomous_command = self.autonomous_command.beforeStarting(
                lambda *args: NetworkServer.getInstance().set_bool("is-in-auto", True),
            )
            self.autonomous_command = self.autonomous_command.finallyDo(
                lambda *args: NetworkServer.getInstance().set_bool("is-in-auto", False),
            )
        
        else:
            self.autonomous_command = cmd.none()
        
        self.autonomous_command.addRequirements(
            self.drive_handler.get_dummy_turn(),
            self.drive_handler.get_dummy_translation(),
        )
        return self.autonomous_command
    
    def get_drive_to_pos_command(self, target_pos: Pose2d) -> Command:
        constraints = PathConstraints(
            maxVelocityMps=2,
            maxAccelerationMpsSq=1,
            maxAngularVelocityRps=2 * math.pi,
            maxAngularAccelerationRpsSq=math.pi,
            nominalVoltage=12,
        )
        
        drive_to_pos_command = AutoBuilder.pathfindToPose(
            target_pos,
            constraints,
            goal_end_vel=0,
        )
        
        return drive_to_pos_command
    
    def get_homing_sequence_command(self) -> Command:
        homing_sequence_command = self.get_drive_to_pos_command(Pose2d(0, 0, Rotation2d()))
        homing_sequence_command.addRequirements(
            self.drive_handler.get_dummy_turn(),
            self.drive_handler.get_dummy_translation(),
        )
        return homing_sequence_command
    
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
        
        if not DriverStation.isAutonomous():
            self.field.getObject("trajectory").setPoses([])
        
        NetworkServer.getInstance().set_field("field", self.field, relative_speeds)
        SmartDashboard.putData("Field", self.field)
        
        self.drive_handler.periodic()
