"""Measure camera-only pose jitter from a running preview, without arm feedback."""
import time
from datetime import datetime
from zoneinfo import ZoneInfo

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.qos import qos_profile_sensor_data

from collector import atomic_json, pose_matrix, quality_rms, stamp_ns
from paths import RESULT_ROOT
from verify import spread


def run(topic, frame, cfg):
    rclpy.init(args=[])
    node = rclpy.create_node('handeye_static_check')
    poses, quality = {}, {}
    start = node.get_clock().now().nanoseconds

    def accept(msg):
        key = stamp_ns(msg)
        return (msg.header.frame_id == frame and key >= start
                and 0 <= node.get_clock().now().nanoseconds - key <= 500_000_000)

    def detect(msg):
        if accept(msg):
            try:
                poses[stamp_ns(msg)] = pose_matrix(msg)
            except ValueError:
                return

    def measure(msg):
        if accept(msg):
            quality[stamp_ns(msg)] = quality_rms(msg, frame)

    try:
        node.create_subscription(PoseStamped, topic, detect, qos_profile_sensor_data)
        node.create_subscription(DiagnosticArray, topic + '/quality', measure, qos_profile_sensor_data)
        print('请保持相机和板静止，收集 100 个不同曝光的有效位姿。', flush=True)
        deadline = time.monotonic() + 90
        while rclpy.ok() and len(poses) < 100 and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
        if len(poses) < 100:
            raise SystemExit(f'仅收到 {len(poses)}/100 个有效位姿，请检查预览、板面和 ROS 域。')
        matrices = np.array(list(poses.values()))
        result = spread(matrices)
        result['xyz_std_mm'] = (matrices[:, :3, 3].std(axis=0)*1000).tolist()
        path = RESULT_ROOT / datetime.now(ZoneInfo('Asia/Shanghai')).strftime('%Y%m%d_%H%M%S_%f_static')
        path.mkdir(parents=True)
        atomic_json(path/'static.json', dict(config=cfg, frame=frame, topic=topic, summary=result,
                    observations=[dict(stamp_ns=k, camera_T_marker=v.tolist(), reprojection_rms_px=quality.get(k))
                                  for k, v in poses.items()]))
        print(f'相机系位置 RMS {result["position_rms_mm"]:.3f} mm，最大偏差 {result["position_max_mm"]:.3f} mm，'
              f'方向 RMS {result["rotation_rms_deg"]:.4f}°。仅统计有效检测帧。\n{path}/static.json')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
