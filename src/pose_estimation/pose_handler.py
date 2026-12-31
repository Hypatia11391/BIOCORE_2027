from typing import override
from time import time_ns
import sys

from wpilib import RobotBase
from wpimath.geometry import Pose3d, Pose2d
from wpimath.estimator import SwerveDrive4PoseEstimator3d
import numpy as np

import src.constants as consts
from src.navx.navx import Navx
from src.network_server.network_server import NetworkServer
from src.subsystems.drive.drive_handler import DriveHandler


class PoseHandler():
    def __init__(self, drive: DriveHandler):
        self.robot_poses_in_camera = consts.ROBOT_POSES_IN_CAMERA
        
        self.poses = [Pose3d(), Pose3d(), Pose3d()]
        
        self.navx = Navx()
        
        self.drive_handler = drive
        
        print("INFO: Initializing pose estimator")
        self.pose_estimators: list[SwerveDrive4PoseEstimator3d] = []
        for i in range(len(self.poses)):
            single_pose_estimator = SwerveDrive4PoseEstimator3d(self.drive_handler.drive.kinematics, self.navx.get_full_rotation(), self.drive_handler.get_module_positions(), consts.STARTING_POSE)
            self.pose_estimators.append(single_pose_estimator)
    
    def transform_cov_mat(self, cov_in, T_mat):
        R_mat = T_mat[:3, :3]
        
        J = np.zeros((6, 6), float)
        t_skew = np.array([[0, -T_mat[2, 3], T_mat[1, 3]], [T_mat[2, 3], 0, -T_mat[0, 3]], [-T_mat[1, 3], T_mat[0, 3], 0]])
        
        J[:3, :3] = R_mat
        J[:3, 3:] = t_skew @ R_mat
        J[3:, 3:] = R_mat
        
        cov_out = J @ cov_in @ J.T
        
        return cov_out
    
    def periodic(self):
        for i in range(len(self.pose_estimators)):
            # Update Odometry
            self.pose_estimators[i].update(self.navx.get_full_rotation(), self.drive_handler.get_module_positions())
            
            # Update current poses
            self.poses[i] = self.pose_estimators[i].getEstimatedPosition()
        
        self.add_new_vision_measurements()
    
    def add_new_vision_measurements(self):
        vals = NetworkServer.get_instance().get_float_list("robot_pose")
        
        if len(vals) < 15:
            return
        
        # Pull info
        timestamp, camera_id, apriltag_set_number, *data = vals  # <--------------------- ToDo: Ask Luca about what the * does.
        camera_id = int(camera_id)
        apriltag_set_number = int(apriltag_set_number)
        
        # Pull and reshape pose and uncertainty data
        pose = np.array(data[:16], dtype=np.float64).reshape((4, 4), order='F')  # order='F' specifies column-major order, which is how cpp Eigen library stores it by default and is therefore  how it is serialized on the raspberry pi side
        pose_cov_mat = np.array(data[16:], dtype=np.float64)
        print("Camera Pose:")
        print(pose)
        
        print(f"{timestamp - NetworkServer.get_instance().get_synced_time() / 1e3=}")
        
        # Convert pose to robot in global fram (instead of camera in global frame)
        pose = self.robot_poses_in_camera[camera_id, :, :] @ pose
        
        last_line_errors = pose[3, :] - np.array([0, 0, 0, 1])
        last_line_check = np.abs(last_line_errors) > 1e-6
        if np.any(last_line_check):
            print(f"Pose matrix last line corrupted. Error val was: {last_line_errors}", file=sys.stderr)
        
        pose[3, :] = np.array([0, 0, 0, 1])
        
        # Convert and format uncertainty info
        pose_cov_mat = self.transform_cov_mat(pose_cov_mat, self.robot_poses_in_camera[camera_id, :, :])
        angle_sigmas_squared = np.array([pose_cov_mat[3, 3], pose_cov_mat[4, 4], pose_cov_mat[5, 5]])
        angle_sigma = np.average(np.sqrt(angle_sigmas_squared))
        sigmas = (pose_cov_mat[0, 0], pose_cov_mat[1, 1], pose_cov_mat[2, 2], angle_sigma)
        
        # Input vision measurements
        self.pose_estimators[apriltag_set_number].addVisionMeasurement(Pose3d.fromMatrix(pose), timestamp, sigmas)
    
    def get_pose_2d(self, frame_id) -> Pose2d:
        return self.poses[frame_id].toPose2d()
    
    def get_pose_3d(self, frame_id) -> Pose3d:
        return self.poses[frame_id]
    
    def reset_pose_offset(self, new_pose: Pose2d):
        self.path_planner_offset = new_pose - self.poses[0].toPose2d()
        
        self.pending_simuation_robot_pose_zero = self.get_pose_3d(0)
    
    def get_pathplanner_pose_2d(self) -> Pose2d:
        return self.poses[0].toPose2d() + self.path_planner_offset
