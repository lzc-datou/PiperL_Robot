"""200 Hz ideal-position benchmark with optional RViz display. No camera or CAN."""
import argparse
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime
import gc
import json
from time import monotonic, sleep

import numpy as np
from sensor_msgs.msg import CameraInfo

from scripts.piperl.robot_model import d405_front_tcp
from scripts.task.common.aruco import square_corners
from scripts.task.visual_servo import sim_trajectory
from scripts.task.visual_servo.geometry import CameraTarget, matrix, pose7
from scripts.task.visual_servo.frame_motion import FrameMotion
from scripts.task.visual_servo.ideal_movej import IdealMoveJ, SampledMetric, DT, HZ
from scripts.task.visual_servo.sim_rgb import SimulatedSquare, d405
from scripts.task.visual_servo.visibility import BoardView
from scripts.task.common.servo.timing import CycleTiming, wait_until
from scripts.task.common.servo_sim import Inspector, configure_ideal, robot_description
from scripts.task.servo_tracking.ideal_marker import MarkerPlant, marker_config
from servo_tracking.core import joint_speed_limits
from servo_tracking.joint_velocity import movej_position
from tests.visual_pnp_ideal import setup
from tests.visual_s2r import OUTPUT

CORNERS = square_corners(.060) @ np.diag([1., -1., -1.])
SUBSTEPS = 10


class RenderedObservation:
    """Render a print, then recover its pose from image pixels only."""

    def __init__(self, camera):
        from scripts.task.visual_servo.aruco import SquareDetector
        self.camera = camera
        self.square = SimulatedSquare(camera)
        self.detector = SquareDetector(('DICT_ARUCO_ORIGINAL', None, .060, {}), fit_edges=True,
                                       pnp_solver='ippe_lm')
        self.costs = []
        self.observations = []
        self.completed = []

    def measure(self, corners, stamp):
        import cv2
        start = monotonic()
        bgr = self.square.render(corners)
        begin = monotonic()
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        _, hits = self.detector.detect(gray, self.camera, stamp)
        if set(hits) != {self.square.marker_id}:
            raise ValueError(f'单码识别失败 {self.detector.diagnostics}')
        board = hits[self.square.marker_id][0]
        optical = CameraTarget(board.center, -board.normal, corners=board.corners,
                               reprojection_px=board.reprojection_px)
        self.costs.append(((begin-start)*1000., (monotonic()-begin)*1000.))
        self.observations.append(np.concatenate((board.center, -board.normal)))
        self.completed.append(monotonic())
        return optical


class BoardInspector(Inspector):
    min_view = np.inf

    def observe(self, view, tcp, board):
        optical = np.linalg.solve(tcp @ view.ec, board)
        corners = CORNERS @ optical[:3, :3].T + optical[:3, 3]
        pixels, _ = view.project(corners, np.eye(4))
        margin = view.margin(pixels)
        if not margin >= view.safe_margin:
            raise ValueError(f'视野不足 {margin=}')
        self.min_view = min(self.min_view, margin)
        return CameraTarget(optical[:3, 3], optical[:3, 2], corners=corners)


def board_at(base, profile, distance, phase):
    board = base @ sim_trajectory.offset_at(phase, profile)
    board[:3, 3] += distance*base[:3, 2]
    return board


def errors(tcp, board, distance):
    target = board[:3, 3]-distance*board[:3, 2]
    angle = np.arccos(np.clip(tcp[:3, 2] @ board[:3, 2], -1., 1.))
    return 1000.*np.linalg.norm(tcp[:3, 3]-target), np.rad2deg(angle)


def score(before, held, profile, rate, distance):
    # A held TCP is static between jumps. Bound the gap from any instant to
    # its nearest sample by Vmax*dt/2. Sum of Euler rates bounds angular speed.
    sine = profile['sine']
    speeds = [2*np.pi*rate*abs(sine[k][0]*sine[k][1]) for k in sim_trajectory.AXES]
    angular = sum(speeds[3:])
    linear = np.linalg.norm(speeds[:3])+1000.*distance*np.deg2rad(angular)
    if (held.shape != (len(before), SUBSTEPS+1, 2) or before.shape != (len(before), 2)
            or not len(before) or not np.isfinite(before).all() or not np.isfinite(held).all()):
        raise ValueError('全程验收采样不完整')
    pre = before.max(axis=0)
    post = held.max(axis=(0, 1))
    peaks = np.maximum(pre, post)
    bounds = np.maximum(pre, post+np.array([linear, angular])*(DT/SUBSTEPS/2))
    return dict(before_max_mm_deg=pre.tolist(), after_max_mm_deg=held[:, 0].max(axis=0).tolist(),
                position_max_mm=peaks[0], normal_max_deg=peaks[1],
                position_bound_mm=bounds[0], normal_bound_deg=bounds[1],
                meets_goal=bool(bounds[0] < 1. and bounds[1] < 2.))


def run(output, speed=150., cycles=2, center_hold=True, *, view=None, scenario='combined', source='camera',
        realtime=False, control_cpu=None, prediction='polynomial', phase=0., async_rgb=False, latency_ms=0.):
    if latency_ms and (not 0. < latency_ms <= 60 or async_rgb or source not in ('sampled', 'rgb')):
        raise ValueError('固定观测延迟仅支持同步 sampled/rgb，最多 60 ms')
    if async_rgb and (source != 'rgb' or not realtime or view or phase):
        raise ValueError('独立图像线程需要 --headless --realtime --source rgb 和零起始相位')
    profile = sim_trajectory.load()['profiles'][scenario]
    rate = sim_trajectory.combined_rate(speed, profile)
    if cycles < 1:
        raise ValueError('周期数必须为正')
    # Include the whole ramp followed by N complete periods.
    end = (profile['ramp_s']+sim_trajectory.trial_duration(profile, cycles))/rate
    robot = robot_description(d405_front_tcp())
    inspector = BoardInspector(robot, output, audit=True)
    visual, config, ec, model, probe = setup(robot)
    visual.update(feedforward_gain=1., feedforward_max_mps=.22, normal_goal_rate_deg_s=48.,
                  tracking_response_s=0.)
    configure_ideal(config)
    if source not in ('marker', 'camera', 'sampled', 'rgb'):
        raise ValueError('未知目标来源')
    if not 0. <= phase < 1.:
        raise ValueError('采样相位须在 [0, 1) 内')
    motion = None
    if source in ('sampled', 'rgb'):
        if prediction == 'metric':
            motion = SampledMetric(visual, 1./30.)
        else:
            motion = FrameMotion(visual, 1./30., 'polynomial' if prediction == 'frame' else prediction,
                                 noisy=source == 'rgb')
    elif prediction in ('frame', 'metric'):
        raise ValueError('预测器对照需要 sampled 或 rgb 观测')
    if latency_ms:
        motion.validity = min(.10, visual['max_age_s'])
    queue = deque()
    received = None
    frames, estimates, exposures = [], [], []
    cam = d405(hd=source == 'rgb')
    image = RenderedObservation(cam) if source == 'rgb' else None
    measured_frames = []
    info = CameraInfo(width=cam.width, height=cam.height, distortion_model='plumb_bob',
                      k=cam.matrix.ravel().tolist(), d=cam.distortion.tolist())
    board_view = BoardView(info, ec, visual)
    timing = CycleTiming()
    t = 0.
    worker = ThreadPoolExecutor(max_workers=1) if async_rgb else None
    pending = None
    arrivals = []
    captures = 0
    try:
        if source != 'marker':
            servo = IdealMoveJ(visual, config, ec, model, probe, board_view, center_hold=center_hold)
        else:
            config = marker_config()
            servo = MarkerPlant(config, model, probe, inspector, center_hold=center_hold)
        q = movej_position(config['initial_joints'], model.lower, model.upper)
        base = matrix(model.pose(q))
        distance = visual['distance_m']
        anchor = pose7(base)
        times = np.arange(int(np.ceil(end*HZ)))*DT
        if source != 'marker':
            probe.prime(q)
        joints, poses = [q], [inspector.check(servo, q, base)]
        # Collect setup objects before starting the simulation clock. Leave GC enabled.
        gc.collect()
        if view is not None:
            initial = board_at(base, profile, distance, 0.)
            view.start(robot, output, speed, end, HZ, distance, (0., q, initial))
        if worker:
            servo.control.controller.delayed_normal_recovery = True
            # Arm the logical clock only after an initial stationary image is ready.
            first = inspector.observe(board_view, poses[-1], board_at(base, profile, distance, 0.))
            initial = worker.submit(image.measure, first.corners, 1.).result()
            pending = (0., matrix(model.pose(q)), None)
            captures = 1
        timing.bind(control_cpu)
        def capture(exposure, tcp):
            # Schedule the camera on its own clock after the prior jump,
            # rather than waiting for the following control tick to render.
            sleep(max(0., epoch+exposure-monotonic()))
            observed = board_at(base, profile, distance, exposure*rate)
            optical = np.linalg.solve(tcp @ ec, observed)
            return image.measure(CORNERS @ optical[:3, :3].T + optical[:3, 3], 1.+exposure)

        epoch = monotonic()
        for t in times:
            release = None
            if view is not None:
                view.wait(t)
                release = view.deadline
            elif realtime:
                release = epoch+t
                wait_until(release)
            timing.start(release)
            board = board_at(base, profile, distance, t*rate)
            sample = inspector.observe(board_view, poses[-1], board)
            if motion is not None:
                # Exposure may lie strictly between ticks. The robot held poses[-1]
                # throughout that interval. An exposure at t precedes the jump.
                exposure = (captures-phase)/30.
                if pending is not None:
                    stamp, tcp, future = pending
                    if future is None or future.done():
                        optical = initial if future is None else future.result()
                        measured = servo.geometry.measure(tcp, optical)
                        arrivals.append(t)
                        pending = None
                    else:
                        measured = None
                else:
                    measured = None
                if not worker and exposure <= t+1e-12:
                    if pending is not None:
                        raise ValueError('图像处理跨越下一曝光，停止本次测试')
                    exposure = min(t, exposure)
                    observed = board_at(base, profile, distance, exposure*rate)
                    optical = inspector.observe(board_view, poses[-1], observed)
                    captures += 1
                    if image is not None:
                        optical = image.measure(optical.corners, 1.+exposure)
                    stamp = exposure
                    measured = servo.geometry.measure(matrix(model.pose(q)), optical)
                if latency_ms:
                    # Bootstrap once at rest. Delay all later observations, never
                    # rendering an old image with a more recent feedback pose.
                    if measured is not None:
                        queue.append((stamp, measured))
                    measured = None
                    if queue and (not frames or queue[0][0]+latency_ms*.001 <= t+1.e-12):
                        stamp, measured = queue.popleft()
                        received = 1.+t
                if measured is not None:
                    motion.accept(measured, 1.+stamp, round(1.+t, 12) if worker else 1.+t)
                    frames.append(stamp)
                    measured_frames.append(np.concatenate((measured.center, measured.normal)))
            timing.mark('scene')
            if motion is not None:
                # The logical grid is integral milliseconds. Construct its
                # epoch once so a 50 ms deadline is not crossed by roundoff.
                now = round(1.+t, 12) if worker else 1.+t
                target, corners = motion.predict(now)
                board_view.forecast = motion.view_forecast(target, corners, board_view.horizon)
                exposures.append(target.observed_at-1.)
                q = servo.control.step(q, target, now, view_constraint=(board_view, corners), received_time=received)
                estimate = servo.control.controller.tracking_goal.copy()
                if center_hold:
                    estimate[:3] += .5*DT*target.velocity
                estimates.append(estimate)
            elif source == 'camera':
                q = servo.step(q, sample)
            else:
                # Current point and normal only. Keep identical camera half-spaces
                # for the controlled comparison, independent of target estimation.
                current = pose7(board)
                current[:3] -= distance*board[:3, 2]
                corners = CORNERS @ board[:3, :3].T + board[:3, 3]
                q = servo.step((current, '', True), view_constraint=(board_view, corners), roll_reference=anchor)
            timing.mark('control')
            joints.append(q)
            if source != 'marker':
                poses.append(inspector.check(servo, q, anchor))
                probe.prepare(q)
            else:
                poses.append(servo.tcp)
            inspector.observe(board_view, poses[-1], board)
            if worker and captures/30. <= t+DT+1e-12 and captures/30. < end:
                if pending is not None:
                    raise ValueError('图像超时，停止本次测试')
                exposure = captures/30.
                pending = (exposure, matrix(model.pose(q)), worker.submit(capture, exposure, poses[-1]))
                captures += 1
            if view is not None:
                view.update((t, q, board))
            timing.mark('validation')
            timing.finish()
        inspector.audit_minimum(probe)
    except ValueError as exc:
        if worker:
            (output/'failure.json').write_text(json.dumps(dict(time_s=t, reason=str(exc),
                completed_ticks=len(timing.samples['cycle']), accepted_frames=len(frames),
                timing=timing.summary() if timing.samples['cycle'] else {}), indent=2))
        raise ValueError(f't={t:.6f} s, {exc}') from exc
    finally:
        timing.restore()
        if worker:
            worker.shutdown(wait=True)
        probe.close()

    # Simulation truth at intermediate times is evaluated only after control ends.
    before, held = [], []
    for i, t in enumerate(times):
        before.append(errors(poses[i], board_at(base, profile, distance, t*rate), distance))
        held.append([errors(poses[i+1], board_at(base, profile, distance, s*rate), distance)
                     for s in np.linspace(t, min(t+DT, end), SUBSTEPS+1)])
    before, held = np.asarray(before), np.asarray(held)
    result = score(before, held, profile, rate, distance)
    limits = [joint_speed_limits(config), config['joint_acceleration'], config['control']['joint_jerk_limit']]
    diffs = np.array(joints)
    for name, limit in zip(('speed_rad_s', 'accel_rad_s2', 'jerk_rad_s3'), limits):
        diffs = np.diff(diffs, axis=0, prepend=diffs[:1])/DT
        peaks = abs(diffs).max(axis=0)
        if not np.all(peaks <= limit+1e-7):
            raise ValueError(f'位置序列差分超限 {name} {peaks}')
        result[name] = peaks.tolist()
    costs = timing.samples['control']
    stages = timing.summary()
    result.update(timing=stages, control_cpu=control_cpu,
                  meets_5ms=stages['response']['over_5ms'] == 0 if 'response' in stages else None,
                  pacing='rviz' if view else 'realtime' if realtime else 'unpaced',
                  source=source, scenario=scenario, profile=profile, board_peak_mm_s=speed, rate_multiplier=rate,
                  limits_rad=[limits[0].tolist(), *limits[1:]], feedback_gain=servo.control.controller.prediction_gain,
                  cycles=cycles, duration_s=end, ticks=len(times), hz=HZ, delay_s=latency_ms*.001, distance_m=distance,
                  center_hold=center_hold, substeps=SUBSTEPS, max_roll_deg=np.rad2deg(inspector.max_roll),
                  min_clearance_mm=1000.*inspector.min_clearance, min_view_px=inspector.min_view,
                  control_ms_p50_p99_max=np.percentile(costs, [50, 99, 100]).tolist(),
                  over_5ms=int(np.count_nonzero(np.array(costs) > 5.)))
    extra = {}
    if motion is not None:
        truth = np.array([board_at(base, profile, distance, t*rate) for t in frames])
        centers, normals = np.hsplit(np.array(measured_frames), 2)
        center_diff = centers-truth[:, :3, 3]
        normal_diff = normals-truth[:, :3, 2]
        observed_errors = np.column_stack((1000.*np.linalg.norm(center_diff, axis=1),
            np.rad2deg(np.arccos(np.clip(np.sum(normals*truth[:, :3, 2], axis=1), -1., 1.))),
            1000.*np.linalg.norm(center_diff-distance*normal_diff, axis=1)))
        extra.update(measured_center_normal=measured_frames, measured_mm_deg_mm=observed_errors)
        result.update(measurement_p95_peak_mm_deg_mm=np.percentile(observed_errors, [95, 100], axis=0).tolist())
        if image is not None:
            indices = np.maximum(0, np.ceil(np.asarray(frames)/DT-1e-10).astype(int))
            cameras = np.asarray(poses)[indices] @ ec
            depth = np.sum((truth[:, :3, 3]-cameras[:, :3, 3])*cameras[:, :3, 2], axis=1)
            extra['depth_abs_mm'] = 1000.*abs(depth-np.asarray(image.observations[:len(frames)])[:, 2])
            result['depth_abs_mm_p95_max'] = np.percentile(extra['depth_abs_mm'], [95, 100]).tolist()
            extra.update(render_detect_ms=image.costs[:len(frames)], optical_center_normal=image.observations[:len(frames)])
            if worker:
                ctrl_gain = servo.control.controller.config['gains']['feedforward_p']['orientation_gain']
                ready = np.asarray(image.completed[:len(frames)])-epoch
                extra.update(ready_s=ready, consumed_s=arrivals)
                result.update(async_rgb=True, delay_s=None, normal_gain=ctrl_gain, captured_frames=captures, pending_at_end=captures-len(frames),
                              exposure_to_ready_ms_p50_p99_max=np.percentile(
                                  1000.*(ready[1:]-frames[1:]), [50, 99, 100]).tolist())
            result.update(render_detect_ms_p50_p99_max=np.percentile(image.costs, [50, 99, 100], axis=0).tolist(),
                          image_size=[cam.width, cam.height], marker_id=image.square.marker_id)
        prediction_error = np.array([errors(matrix(p), board_at(base, profile, distance, t*rate), distance)
                                     for t,p in zip(times, estimates)])
        extra.update(observed_at_s=exposures, exposure_s=frames, predicted_pose=estimates,
                     prediction_mm_deg=prediction_error)
        result.update(observation_hz=30., frame_count=len(frames), prediction=prediction, phase=phase,
                      prediction_peak_mm_deg=prediction_error.max(axis=0).tolist(),
                      age_max_ms=float(1000.*np.max(times-exposures)))
    np.savez_compressed(output/'trace.npz', times_s=times, joints_rad=joints, tcp=poses, **extra,
                        before_mm_deg=before, held_mm_deg=held,
                        **{name+'_ms': data for name, data in timing.samples.items()})
    (output/'summary.json').write_text(json.dumps(result, indent=2, allow_nan=False)+'\n')
    timing.report()
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--target-speed-mm-s', type=float, default=150.)
    parser.add_argument('--cycles', type=int, default=2)
    parser.add_argument('--source', choices=('camera', 'marker', 'sampled', 'rgb'), default='camera')
    parser.add_argument('--prediction', '--predictor', choices=('hold', 'linear', 'polynomial', 'metric', 'frame'), default='polynomial')
    parser.add_argument('--phase', type=float, default=0., help='30 Hz 起始观测年龄，以帧周期为单位')
    parser.add_argument('--sim-path', choices=('combined', 'sweep'), default='combined')
    parser.add_argument('--baseline', action='store_true', help='关闭零阶保持半拍修正')
    parser.add_argument('--headless', action='store_true', help='不启动 RViz，直接完成验收')
    parser.add_argument('--realtime', action='store_true', help='无窗口也按墙钟每 5 ms 调度，统计截止期超时')
    parser.add_argument('--async-rgb', action='store_true', help='独立渲染和检测线程，启动前预取静止首帧')
    parser.add_argument('--control-cpu', type=int, help='可选，固定控制线程到指定逻辑 CPU')
    args = parser.parse_args()
    if args.source == 'rgb':
        import cv2
        cv2.setNumThreads(1)
    root = OUTPUT/'ideal_200hz'
    view = None
    if not args.headless:
        from scripts.task.common.servo_rviz import LiveView
        view = LiveView()
    output = root/datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    output.mkdir(parents=True)
    try:
        result = run(output, args.target_speed_mm_s, args.cycles, not args.baseline, view=view,
                     scenario=args.sim_path, source=args.source, prediction=args.prediction,
                     phase=args.phase, realtime=args.realtime, control_cpu=args.control_cpu, async_rgb=args.async_rgb)
        print(output/'summary.json')
        print(f"{args.sim_path} · {HZ} Hz · {result['ticks']} 拍 · {result['board_peak_mm_s']} mm/s")
        print(f"采样峰值 {result['position_max_mm']:.4f} mm / {result['normal_max_deg']:.4f}°"
              f"  全程上界 {result['position_bound_mm']:.4f} mm / {result['normal_bound_deg']:.4f}°", flush=True)
        if view is not None:
            view.finish(result)
        if args.realtime and not result['meets_5ms']:
            return 2
        return 0 if result['meets_goal'] else 1
    except (InterruptedError, KeyboardInterrupt):
        print('仿真已停止')
        return 130
    finally:
        if view is not None:
            view.close()


if __name__ == '__main__':
    raise SystemExit(main())
