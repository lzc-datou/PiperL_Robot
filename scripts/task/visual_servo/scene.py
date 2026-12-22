"""Independent board in base_link. The virtual camera follows measured mock joints."""
import json
from collections import Counter
import sys
import time

import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import Pose, PoseStamped
import numpy as np
import rclpy
from piper_servo_tracking.msg import ArucoFrame, ArucoMarker, SimTrackingFrame
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import Bool, Float64, Float64MultiArray, Header, Int32MultiArray, String

from servo_tracking.core import JOINTS, RobotModel
from servo_tracking.node import pose_message
from scripts.task.common.aruco import Camera, aruco_dictionary, square_corners, transform_points
from scripts.tools.handeye_calibration.chessboard import PROJECTION_QOS
from .aruco import PREVIEW_TOPIC, aruco_settings, frame_topic
from .geometry import calibration, matrix, pose7, settings, SIM_FRAME, SIM_TOPIC, uses_joint_qp
from .observation import read_pose
from . import sim_trajectory
from .sim_trajectory import demo_offset as demo_offset

COLOR = '/piper_servo/sim/camera/color'
K = np.array([[620., 0., 320.], [0., 620., 240.], [0., 0., 1.]])
MARKER_OFFSETS_M = [(0., 0.), (.12, 0.), (0., .10), (-.08, 0.)]


class BoardScene:
    def __init__(self, cfg, ec, initial_tcp):
        self.ec = ec
        self.tool = initial_tcp
        nx, ny = cfg['pattern']
        self.center = np.array([nx-1, ny-1, 0.])*cfg['size']/2
        self.origin = initial_tcp[:3, 3] + initial_tcp[:3, 2]*cfg['distance_m']

    def board_pose(self, offset):
        # The board is independent of the moving wrist/camera.
        bh = self.tool @ offset
        bh[:3, 3] += self.origin-self.tool[:3, 3]
        return bh

    def camera_board(self, measured_tcp, offset):
        bg = self.board_pose(offset)
        bg[:3, 3] -= bg[:3, :3] @ self.center
        return np.linalg.solve(measured_tcp @ self.ec, bg)


def combined_wave(t, frequency, smooth):
    """Normalized smooth-start wave for the optional continuous fixture."""
    duration = sim_trajectory.load()['continuous_wave']['cycles']/frequency
    t = np.clip(t, 0., duration)
    wave = np.sin(2.*np.pi*frequency*t)
    if smooth:
        ramp = np.minimum(1., 2.*frequency*np.minimum(t, duration-t))
        wave *= .5*(1.-np.cos(np.pi*ramp))
    return wave


def render_board(cg, cfg):
    image = np.full((480, 640, 3), 255, dtype=np.uint8)
    if cg[2, 3] <= 0:
        return image
    r = Rotation.from_matrix(cg[:3, :3]).as_rotvec()
    for y in range(-1, cfg['pattern'][1]):
        for x in range(-1, cfg['pattern'][0]):
            if (x+y) % 2:
                continue
            square = (np.array([[0., 0., 0.], [1., 0., 0.], [1., 1., 0.], [0., 1., 0.]])
                      + [x, y, 0.])*cfg['size']
            pixels, _ = cv2.projectPoints(square, r, cg[:3, 3], K, None)
            cv2.fillConvexPoly(image, np.rint(pixels[:, 0, :]*16).astype(np.int32),
                               (0, 0, 0), lineType=cv2.LINE_AA, shift=4)
    return image


def marker_texture(dictionary, marker_id):
    generate = getattr(cv2.aruco, 'generateImageMarker', None) or cv2.aruco.drawMarker
    return generate(dictionary, marker_id, 128)


def render_depth(polygons):
    depth = np.zeros((480, 640), np.float32)
    for pose, pixels in polygons:
        xy = pixels.round().astype(np.int32)
        x0, y0 = np.maximum(0, xy.min(axis=0))
        x1, y1 = np.minimum(depth.shape[::-1], xy.max(axis=0)+1)
        if x1 <= x0 or y1 <= y0:
            continue
        # Draw the same polygon in its clipped ROI. The ray grid is
        # separable and avoids two full-size nonzero index arrays per tag.
        roi = depth[y0:y1, x0:x1]
        mask = np.zeros(roi.shape, np.uint8)
        cv2.fillConvexPoly(mask, xy-[x0, y0], 1)
        y, x = np.ogrid[y0:y1, x0:x1]
        normal = pose[:3, 2]
        # Same ray/plane intersection without allocating an N x 3 array.
        denominator = ((x-K[0, 2])*(normal[0]/K[0, 0]) +
                       (y-K[1, 2])*(normal[1]/K[1, 1]) + normal[2])
        z = (normal @ pose[:3, 3])/denominator
        keep = (mask != 0) & (z > 0) & ((roi == 0) | (z < roi))
        np.copyto(roi, z, where=keep, casting='same_kind')
    return depth


def render_aruco(markers, textures, *, crop=False):
    image = np.full((480, 640), 255, dtype=np.uint8)
    square = np.array([[0, 0], [127, 0], [127, 127], [0, 127]], dtype=np.float32)
    for marker_id, _, pixels, *_ in markers:
        transform = cv2.getPerspectiveTransform(square, pixels.astype(np.float32))
        region = image
        if crop:
            # Include the half-pixel nearest-neighbour border. For a
            # projection crossing the focal plane keep OpenCV's full image.
            outer = (square-63.5)*(128./127.)+63.5
            uvz = np.column_stack((outer, np.ones(4))) @ transform.T
            if np.all(uvz[:, 2] > 1e-8):
                uv = uvz[:, :2]/uvz[:, 2, None]
                x0, y0 = np.clip(np.floor(uv.min(axis=0))-1, 0, [640, 480]).astype(int)
                x1, y1 = np.clip(np.ceil(uv.max(axis=0))+2, 0, [640, 480]).astype(int)
                if x0 >= x1 or y0 >= y1:
                    continue
                region = image[y0:y1, x0:x1]
                transform[:2] -= np.array([[x0], [y0]])*transform[2]
        projected = cv2.warpPerspective(textures[marker_id], transform, region.shape[::-1],
                                       flags=cv2.INTER_NEAREST, borderValue=255)
        np.minimum(region, projected, out=region)
    return cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)


class Fixture(Node):
    single = False
    renderer = None
    camera = Camera(640, 480, K, np.zeros(5))

    def __init__(self):
        super().__init__('sim_board')
        self.cfg = settings(self.declare_parameter('visual_config', '').value)
        name = sim_trajectory.scenario_name(self.cfg)
        self.get_logger().info(f'模拟板自动轨迹 {name}')
        urdf = self.declare_parameter('robot_description', '').value
        self.model = RobotModel(urdf)
        self.ec, _, _ = calibration(self.cfg, self.declare_parameter('handeye_dir', '').value, sim=True,
            work_offset=self.declare_parameter('work_tcp_offset', [0.]*6).value, urdf=urdf)
        self.images = self.declare_parameter('sim_input', 'pose').value == 'image'
        self.dictionary, self.dictionary_count, self.marker_size, self.marker_sizes = aruco_settings(self.cfg, sim=True)
        self.aruco_ids = [100, 200] if self.dictionary_count > 200 else [0, 1]
        self.single = self.cfg.get('pose_source') in ('rgb_pnp', 'sim_current')
        if self.single:
            from .sim_rgb import ColorRenderer, d405
            self.camera = d405(hd=self.cfg.get('sim_pnp_hd', False))
            self.aruco_ids = [100]
            if self.images != (self.cfg['pose_source'] == 'rgb_pnp'):
                raise ValueError('单码仿真的观测来源不符')
            if self.images:
                cv2.setNumThreads(1)
                self.renderer = ColorRenderer(self.camera)
        self.slots = {(marker_id, 0): i for i, marker_id in enumerate(self.aruco_ids)}
        self.textures = {}
        self.texture_dictionary = aruco_dictionary(self.dictionary) if self.images else None
        self.target_type = self.cfg['target']
        reference = self.declare_parameter('board_reference_joints', [0.]*6).value
        self.scene = BoardScene(self.cfg, self.ec, matrix(self.model.pose(reference)))
        self.feedback = self.manual = self.started = None
        self.motion = None
        self.sync_start = self.cfg.get('sim_start_after_ready', False)
        if uses_joint_qp(self.cfg):
            cv2.setNumThreads(1)
        self.wave_ack = self.create_publisher(Float64MultiArray, 'sim/wave_ack', 1)
        self.create_subscription(Float64MultiArray, 'sim/continuous_wave', self.set_wave, 1)
        self.demo_epoch = self.create_publisher(Float64, 'sim/demo_epoch', 1)
        self.visible = True
        self.last_stamp = None
        self.create_subscription(JointState, 'commanded_joint_states', self.joints, 1)
        self.create_subscription(String, 'status', self.status, 1)
        self.create_subscription(Pose, 'sim/board_offset', self.move, 1)
        self.create_subscription(Bool, 'sim/visible', self.visibility, 1)
        self.create_subscription(Int32MultiArray, 'sim/aruco_ids', self.set_aruco_ids, 1)
        self.reference_display = None
        self.display_active = False
        self.last_display_ns = None
        self.processors = {}
        self.replay = None
        if 'sim_replay' in self.cfg and self.images:
            from .sim_replay import SensorReplay
            self.replay = SensorReplay(self.cfg['sim_replay'], rgb_noise=self.cfg.get('sim_rgb_noise'))
            self.create_timer(.002, self.deliver)
        self.locked = None
        if self.images:
            if self.cfg.get('sim_local_rgbd'):
                from .aruco_detector import RGBDProcessor
                # Same registered RGB and depth as the published camera. Run
                # only the active detector and keep large images off the servo executor.
                self.reference_display = self.create_publisher(SimTrackingFrame, 'sim/tracking_reference', 1)
                self.extrinsic = np.eye(4)
                display = self.create_publisher(Image, PREVIEW_TOPIC, qos_profile_sensor_data)
                for kind in (('aruco',) if self.single else ('chessboard', 'aruco')):
                    self.processors[kind] = RGBDProcessor(self, self.cfg, sim=True,
                                                         chess=kind == 'chessboard', display=display)
            self.bridge = CvBridge()
            self.image = self.create_publisher(Image, COLOR+'/image_raw', qos_profile_sensor_data)
            self.depth = None if self.single else self.create_publisher(
                Image, COLOR.rsplit('/', 1)[0]+'/depth/image_rect_raw', qos_profile_sensor_data)
            self.info = self.create_publisher(CameraInfo, COLOR+'/camera_info', qos_profile_sensor_data)
        else:
            self.pose = self.create_publisher(PoseStamped, SIM_TOPIC, 1)
            self.misses = self.create_publisher(Header, SIM_TOPIC + "/not_visible", 1)
            self.projection = self.create_publisher(CameraInfo, SIM_TOPIC + '/camera_info', PROJECTION_QOS)
            topic = frame_topic(self.cfg)
            self.aruco_frames = self.create_publisher(ArucoFrame, topic, 1)
            self.aruco_projection = self.create_publisher(CameraInfo, topic+'/camera_info', PROJECTION_QOS)
            info = self.camera_info()
            info.header.frame_id = SIM_FRAME
            self.projection.publish(info)
            self.aruco_projection.publish(info)
        # Standalone RGB-D source for testing the real QP profile at D405 cadence.
        default_hz = 30 if self.images and self.cfg.get('joint_solver') == 'unified' else 25
        self.create_timer(1./self.cfg.get('sim_camera_hz', default_hz), self.expose)

    def camera_info(self):
        return CameraInfo(height=self.camera.height, width=self.camera.width, distortion_model='plumb_bob',
                          d=self.camera.distortion.tolist(), k=self.camera.matrix.ravel().tolist())

    def joints(self, msg):
        try:
            q = [msg.position[msg.name.index(name)] for name in JOINTS]
            # Single-marker fixtures need FK only for the 30 Hz exposures.
            self.feedback = (msg.header.stamp, q if self.single else matrix(self.model.pose(q)))
        except (ValueError, IndexError):
            return
        if self.reference_display is not None and self.reference_display.get_subscription_count():
            self.display_reference(msg.header.stamp, q)

    def status(self, msg):
        state = json.loads(msg.data)
        if self.renderer and self.locked != state.get('visual_locked_id'):
            self.processors['aruco'].detector.pnp.reset()
        self.target_type = state.get('visual_target_type', self.cfg['target'])
        self.locked = state.get('visual_locked_id')
        self.display_active = (state['active'] and state.get('guard_state') == 'running'
                               and not state.get('waiting_for_target') and not state.get('frozen_target')
                               and not state.get('waiting_frame'))
        ready = not self.sync_start or state.get('guard_state') == 'running'
        if state['active'] and self.started is None and ready:
            epoch = self.get_clock().now().nanoseconds*1e-9
            self.started = epoch+sim_trajectory.load()['start_delay_s'] if self.sync_start else time.monotonic()
            if self.replay is not None and self.sync_start:
                # Align trace indices across trials without changing exposure times.
                self.replay.origin = self.started
            if self.manual is None and self.cfg.get('sim_dynamic_board'):
                # Test oracle only. No servo node subscribes to this clock.
                start = self.started if self.sync_start else epoch
                self.get_logger().info(f'sim_demo_epoch={start:.9f}')
                self.demo_epoch.publish(Float64(data=start))

    def set_wave(self, msg):
        if len(msg.data) != 4 or not np.isfinite(msg.data).all():
            return
        epoch, frequency, tilt, smooth = msg.data
        if .05 <= frequency <= .8 and 0 <= tilt <= 12 and smooth in (0., 1.):
            self.motion = (epoch, frequency, tilt, smooth)
            self.wave_ack.publish(msg)

    def move(self, msg):
        try:
            self.manual = read_pose(msg)
        except ValueError as exc:
            self.get_logger().warning(str(exc))

    def visibility(self, msg):
        self.visible = msg.data

    def set_aruco_ids(self, msg):
        if self.single and len(msg.data) > 1:
            return
        if len(msg.data) <= len(MARKER_OFFSETS_M) and all(0 <= i < self.dictionary_count for i in msg.data):
            self.aruco_ids = list(msg.data)

    def projected_markers(self, grid):
        occurrences = Counter()
        slots = {}
        for marker_id in self.aruco_ids:
            index = occurrences[marker_id]
            occurrences[marker_id] += 1
            key = (marker_id, index)
            if key in self.slots:
                slots[key] = self.slots[key]
        available = [i for i in range(len(MARKER_OFFSETS_M)) if i not in slots.values()]
        occurrences.clear()
        for marker_id in self.aruco_ids:
            key = (marker_id, occurrences[marker_id])
            occurrences[marker_id] += 1
            if key not in slots:
                slots[key] = available.pop(0)
            dx, dy = MARKER_OFFSETS_M[slots[key]]
            pose = grid.copy()
            pose[:3, 3] += grid[:3, :3] @ (self.scene.center+[dx, dy, 0.])
            pose[:3, 1:3] *= -1.  # Printed face +Z points towards the camera.
            size = self.marker_sizes.get(marker_id, self.marker_size)
            corners = transform_points(pose, square_corners(size if size is not None else .060))
            if np.any(corners[:, 2] <= 0.) or pose[:3, 3] @ pose[:3, 2] >= 0.:
                continue
            pixels = self.camera.project(corners)
            if self.images and marker_id not in self.textures:
                self.textures[marker_id] = marker_texture(self.texture_dictionary, marker_id)
            yield marker_id, pose, pixels, corners, size
        self.slots = slots

    def publish_aruco_pose(self, header, projected):
        visible = [(i, pose, px, corners, size) for i, pose, px, corners, size in projected
                   if np.all((px >= 1) & (px <= [638, 478]))]
        counts = Counter(p[0] for p in visible)
        markers = [
            ArucoMarker(id=i, center=pose[:3, 3].tolist(), normal=pose[:3, 2].tolist(),
                        corners=corners.ravel().tolist(), reprojection_px=0.,
                        area_px=abs(cv2.contourArea(px.astype(np.float32))),
                        center_distance_px=float(np.linalg.norm(px.mean(axis=0)-[320., 240.])))
            for i, pose, px, corners, size in visible if size is not None and counts[i] == 1]
        self.aruco_frames.publish(ArucoFrame(header=header, dictionary=self.dictionary,
                                            detected_ids=[p[0] for p in visible], markers=markers))

    def reference_board(self, offset):
        if not self.display_active or not self.visible:
            return None
        board = self.scene.board_pose(offset)
        if self.target_type == 'aruco':
            if self.aruco_ids.count(self.locked) != 1:
                return None
            slot = self.slots.get((self.locked, 0))
            if slot is None:
                return None
            board[:3, 3] += board[:3, :2] @ MARKER_OFFSETS_M[slot]
            edge = self.marker_sizes.get(self.locked, self.marker_size) or .060
            return board, (edge, edge)
        return board, (np.array(self.cfg['pattern'])+1)*self.cfg['size']

    def display_reference(self, stamp, feedback):
        # Independent of RGB-D detection and IK approval. The RViz plugin only
        # takes the latest pair and does its own display-only IK at render time.
        ns = stamp.sec*10**9+stamp.nanosec
        if self.last_display_ns is not None and 0 <= ns-self.last_display_ns < 7_500_000:
            return
        self.last_display_ns = ns
        frame = SimTrackingFrame(header=Header(stamp=stamp, frame_id='base_link'), feedback=feedback)
        if self.display_active:
            board = self.reference_board(self.board_offset(stamp.sec+1e-9*stamp.nanosec))
            if board is not None:
                pose, size = board
                frame.has_target = True
                frame.board = pose_message(pose7(pose))
                frame.size_m = list(map(float, size))
                frame.distance_m = self.cfg['distance_m']
        self.reference_display.publish(frame)

    def board_offset(self, exposure):
        clock = exposure if self.sync_start else time.monotonic()
        t = max(0., clock-self.started) if self.started else 0.
        offset = self.manual
        if self.motion is not None:
            epoch, frequency, tilt, smooth = self.motion
            wave = combined_wave(exposure-epoch, frequency, smooth)
            offset = np.eye(4)
            offset[1, 3] = sim_trajectory.load()['continuous_wave']['amplitude_mm']*.001*wave
            offset[:3, :3] = Rotation.from_euler('x', wave*tilt, degrees=True).as_matrix()
        elif offset is None:
            name = sim_trajectory.scenario_name(self.cfg)
            offset = sim_trajectory.offset_at(t*self.cfg.get('sim_target_rate', 1.),
                                               sim_trajectory.load()['profiles'][name])
        return offset

    def deliver(self):
        frame = self.replay.pop_ready(self.get_clock().now().nanoseconds*1e-9)
        if frame is not None:
            self.publish_images(*frame)

    def publish_images(self, header, info, bgr, metres):
        stamp = header.stamp
        if self.processors:
            processor = self.processors[self.target_type]
            try:
                processor.detect(stamp.sec*10**9+stamp.nanosec, info, cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY),
                                 self.camera, metres, self.camera, self.extrinsic, self.locked)
            except (ValueError, cv2.error) as exc:
                self.get_logger().warning(f'模拟 RGB-D 图像无效：{exc}', throttle_duration_sec=2.)
        # Keep the camera topics available for independent recording.
        self.info.publish(info)
        for publisher, pixels, encoding in ((self.depth, metres, '32FC1'), (self.image, bgr, 'bgr8')):
            if publisher is None:
                continue
            if not self.processors or publisher.get_subscription_count():
                msg = self.bridge.cv2_to_imgmsg(pixels, encoding=encoding)
                msg.header = header
                publisher.publish(msg)

    def expose(self):
        if self.feedback is None or self.feedback[0] == self.last_stamp:
            return
        stamp, be = self.feedback
        if self.single:
            be = matrix(self.model.pose(be))
        self.last_stamp = stamp
        offset = self.board_offset(stamp.sec+1e-9*stamp.nanosec)
        cg = self.scene.camera_board(be, offset)
        if self.replay is not None:
            # Rotate noise around the board centre rather than the grid origin.
            pivot = self.scene.center
            cg[:3, 3] += cg[:3, :3] @ pivot
            cg, depth_pose, ready, drop = self.replay.capture(stamp.sec+1e-9*stamp.nanosec, cg)
            if drop:
                return
            for grid in (cg, depth_pose):
                grid[:3, 3] -= grid[:3, :3] @ pivot
        aruco = self.target_type == 'aruco'
        projected = list(self.projected_markers(cg)) if aruco else []
        if not self.visible:
            projected = []
        if self.images:
            if self.renderer:
                bgr = self.renderer.render(projected, self.textures)
            elif aruco:
                bgr = render_aruco(projected, self.textures, crop=bool(self.processors))
            else:
                bgr = render_board(cg, self.cfg) if self.visible else np.full((480, 640, 3), 255, np.uint8)
            header = Header(stamp=stamp, frame_id=SIM_FRAME)
            info = self.camera_info()
            info.header = header
            if self.renderer:
                if self.replay is not None:
                    self.replay.pending.append((ready, (header, info, bgr, None)))
                else:
                    self.publish_images(header, info, bgr, None)
                return
            depth_markers = projected
            if self.replay is not None and aruco and self.visible:
                depth_markers = list(self.projected_markers(depth_pose))
                if not self.replay.opts['rgb_depth_skew_ms']:
                    # Keep the RGB footprint for the measured plane slope.
                    depth_markers = [(key, pose, rgb[2], corners, size)
                                     for (key, pose, _, corners, size), rgb in zip(depth_markers, projected)
                                     if key == rgb[0]]
            polygons = [(pose, px) for _, pose, px, _, _ in depth_markers]
            if not aruco and self.visible and cg[2, 3] > 0:
                nx, ny = self.cfg['pattern']
                corners = np.array([[-1,-1,0],[nx,-1,0],[nx,ny,0],[-1,ny,0]])*self.cfg['size']
                xyz = transform_points(cg, corners) @ K.T
                plane = depth_pose if self.replay is not None else cg
                if self.replay is not None and self.replay.opts['rgb_depth_skew_ms']:
                    xyz = transform_points(plane, corners) @ K.T
                polygons = [(plane, xyz[:, :2]/xyz[:, 2, None])]
            metres = render_depth(polygons)
            if self.replay is not None:
                self.replay.degrade(metres)
                self.replay.pending.append((ready, (header, info, bgr, metres)))
            else:
                self.publish_images(header, info, bgr, metres)
        elif aruco:
            self.publish_aruco_pose(Header(stamp=stamp, frame_id=SIM_FRAME), projected)
        elif self.visible:
            msg = PoseStamped(pose=pose_message(pose7(cg)))
            msg.header.stamp, msg.header.frame_id = stamp, SIM_FRAME
            self.pose.publish(msg)
        else:
            self.misses.publish(Header(stamp=stamp, frame_id=SIM_FRAME))


def main():
    rclpy.init()
    cv2.setNumThreads(2)
    if sys.argv[1:2] == ['detect']:
        cfg = settings(sys.argv[2])
        from .aruco_detector import ArucoSource
        node = ArucoSource(cfg, chess=True, simulated=True)
    else:
        node = Fixture()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
