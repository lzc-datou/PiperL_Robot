"""Observe a configured board layout from a fixed camera and the moving wrist."""
import numpy as np
from scipy.spatial.transform import Rotation

from .configuration import offset_matrix
from .perception import Board, Camera, square_corners


class FixedBoards:
    def __init__(self, model, q, config, tcp_camera):
        self.model = model
        self.tcp_camera = tcp_camera
        self.camera = Camera(640, 480, np.array([[380., 0., 319.5], [0., 380., 239.5], [0., 0., 1.]]),
                             np.zeros(5))
        pose = config['sim_global_pose']
        if pose is None:
            self.global_pose = self.wrist_pose(q) @ offset_matrix([-.02, 0., -.01, 0., 0., 0.])
        else:
            self.global_pose = offset_matrix(pose)
        self.local_depth = config['depth_range_m']
        self.global_depth = config['global_camera']['depth_range_m']
        self.boards = []
        for item in config['sim_boards']:
            if item['id'] not in config['ids']:
                continue
            rotation = Rotation.from_euler('xyz', item['rpy_deg'], degrees=True).as_matrix()
            center = np.asarray(item['position_m'])
            corners = square_corners(item['size_m']) @ rotation.T+center
            self.boards.append(Board(item['id'], 0., center, rotation[:, 2], corners, 200))

    def wrist_pose(self, q):
        return self.model.transforms(q)[0] @ self.tcp_camera

    def capture(self, stamp, q):
        return self.visible(stamp, self.wrist_pose(q), self.local_depth)

    def capture_global(self, stamp):
        return self.visible(stamp, self.global_pose, self.global_depth)

    def visible(self, stamp, pose, depth):
        base_to_optical = np.linalg.inv(pose)
        seen = []
        for board in self.boards:
            optical = Board(board.id, stamp, board.center, board.normal,
                            board.corners, board.inliers, board.rms_m).in_frame(base_to_optical)
            if (depth[0] <= optical.center[2] <= depth[1] and optical.center @ optical.normal < 0.
                    and self.camera.margin(optical.corners) >= 3.):
                seen.append(optical)
        return stamp, seen, {}
