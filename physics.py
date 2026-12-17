from pyfrc.physics.core import PhysicsInterface
from wpilib.simulation import SimDeviceSim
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
        module_states = (
            self.robot.robot_container.drive_handler.drive.fl_module.get_state(),
            self.robot.robot_container.drive_handler.drive.fr_module.get_state(),
            self.robot.robot_container.drive_handler.drive.rl_module.get_state(),
            self.robot.robot_container.drive_handler.drive.rr_module.get_state(),
        )
        
        chassis_speeds = self.kinematics.toChassisSpeeds(module_states)
        
        pose = self.physics_controller.drive(chassis_speeds, tm_diff)
        self.navx_yaw.set(-pose.rotation().degrees())
        print(f"omega={chassis_speeds.omega:.3f} tm_diff={tm_diff:.4f} pose_deg={pose.rotation().degrees():.3f}")
