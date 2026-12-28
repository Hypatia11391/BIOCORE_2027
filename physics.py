import time

from pyfrc.physics.core import PhysicsInterface
from wpilib.simulation import SimDeviceSim, pauseTiming, stepTiming
from wpimath.kinematics import SwerveModuleState
from phoenix6 import unmanaged

from robot import Robot


class PhysicsEngine:
    def __init__(self, physics_controller: PhysicsInterface, robot: Robot):
        self.physics_controller = physics_controller
        self.robot = robot
        self.kinematics = robot.robot_container.kinematics
        
        self.navx_sim = SimDeviceSim("navX-Sensor[4]")
        self.navx_yaw = self.navx_sim.getDouble("Yaw")
    
    def update_sim(self, now: float, tm_diff: float):
        if self.robot.robot_container.drive_handler.drive.pending_simuation_robot_pose_zero is not None and self.physics_controller.field is not None:
            self.physics_controller.field.setRobotPose(self.robot.robot_container.drive_handler.drive.pending_simuation_robot_pose_zero.toPose2d())
            self.robot.robot_container.drive_handler.drive.pending_simuation_robot_pose_zero = None
        
        module_states = self.robot.robot_container.drive_handler.get_module_states()
        
        chassis_speeds = self.kinematics.toChassisSpeeds(module_states)
        
        pose = self.physics_controller.drive(chassis_speeds, tm_diff)
        self.navx_yaw.set(-pose.rotation().degrees())
