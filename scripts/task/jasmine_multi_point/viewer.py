"""Read-only D405 display. Keep GUI and ROS spinning independent of terminal prompts."""

import socket
import sys
import time
from collections import Counter, deque
from concurrent.futures import ThreadPoolExecutor
from contextlib import closing

import cv2
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from scripts.task.common.runtime import Runtime
from scripts.tools.monitoring.jasmine_view import bgr

from .camera.configuration import prepare
from .camera.device import camera_present
from .camera.rgbd import depth_image
from .camera.source import Source
from .paths import ROOT
from .perception import inference
from .perception.capture import WINDOW, fuse_surfaces, memory_worker, surface_buds
from .perception.surface import guide, locate

TITLE = 'D405  |  Jasmine'
GREEN = (95, 245, 90)
AMBER = (35, 185, 255)


def label(image, text, x, y, color=(252, 250, 240)):
    for ink, width in [((14, 12, 10), 3), (color, 1)]:
        cv2.putText(image, text, (x, y), 0, 0.51, ink, width, cv2.LINE_AA)


def render(image, response, pixels, reason, stage, serial, fused=False):
    frame = cv2.copyMakeBorder(image, 0, 58, 0, 0, cv2.BORDER_CONSTANT, value=(36, 28, 22))
    ref = response.get('guide')
    if ref is not None:
        cyan = (245, 235, 40)
        cv2.drawMarker(frame, tuple(ref), cyan, cv2.MARKER_CROSS, 20, 2)
        label(frame, 'O ref 150 mm', int(ref[0]) + 10, int(ref[1]) - 8, cyan)
    count = 0
    for det in response['detections']:
        if det['confidence'] < 0.25:
            continue
        count += 1
        x, y, xx, yy = map(round, det['box_xyxy'])
        ink = AMBER if det['class_id'] == 0 else (255, 185, 75)
        cv2.rectangle(frame, (x, y), (xx, yy), ink, 2)
        label(frame, f"{det['confidence']:.2f}", x, max(16, y - 4), ink)
    samples = response.get('surfaces', [])
    text_lines = []
    for i, row in enumerate(samples, 1):
        x, y, r, b = map(round, row['box'])
        tag = 'T' + str(row['track']) if row['track'] is not None else 'D' + str(i)
        info = row['reason']
        if 'work_m' in row:
            px, py = map(round, row['pixel'])
            cv2.drawMarker(frame, (px, py), GREEN, cv2.MARKER_CROSS, 12, 2)
            xyz = tuple(round(a * 1000) for a in row['work_m'])
            info = f"Z{row['camera_m'][2]*1000:.0f} W{xyz} {info}"
        pos = min(x, max(0, 610 - 10 * len(info)))
        line = min(476, b + 15)
        for offset in range(0, 480, 18):
            options = [
                k
                for k in (line + offset, line - offset)
                if 16 <= k <= 476 and all(abs(k - j) >= 17 for j in text_lines)
            ]
            if options:
                line = options[0]
                break
        text_lines.append(line)
        if line != min(476, b + 15):
            cv2.line(frame, (x, b), (pos, line), AMBER, 1)
        label(frame, tag + ' ' + info, pos, line, GREEN if not row['reason'] else AMBER)
    for i, pixel in enumerate(pixels, 1):
        x, y = map(round, pixel)
        cv2.drawMarker(frame, (x, y), GREEN, cv2.MARKER_CROSS, 20, 2)
        label(frame, ('P' if fused else '#') + str(i), x + 6, y + 17, GREEN)
    n = sum('work_m' in item for item in samples)
    label(
        frame,
        f'{stage}   frame {serial}   YOLO: {count}   surface: {n}   fused: {len(pixels) if fused else 0}',
        10,
        503,
    )
    label(frame, reason or 'RGB-D candidate', 10, 527, GREEN if pixels else AMBER)
    return frame


def address(session):
    return '\0jasmine.display.' + session


def publish(session, *args):
    frame = render(*args)
    ok, data = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 85])
    if ok:
        with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as sender:
            sender.setblocking(False)
            try:
                sender.sendto(data, address(session))
            except (BlockingIOError, ConnectionRefusedError):
                pass  # Drop frames if the display is busy or closed.


def camera(rt, topic):
    if not camera_present(topic):
        rt.spawn(
            'camera',
            [
                'bash',
                'scripts/tools/handeye_calibration/session.sh',
                'camera',
                '--camera-options',
                'scripts/task/aruco_board_visit/config/camera_options.yaml',
            ],
        )


def show(topic, session):
    inbox = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    inbox.bind(address(session))
    inbox.setblocking(False)
    blank = np.zeros((538, 640, 3), np.uint8)
    latest = []

    def receive(msg):
        latest[:] = [bgr(msg), time.monotonic()]

    rclpy.init(args=[])
    node = rclpy.create_node('jasmine_live_display')
    node.create_subscription(Image, topic + '/color/image_raw', receive, qos_profile_sensor_data)
    right = blank.copy()
    label(right, 'Waiting for YOLO + RGB-D ...', 160, 250)

    try:
        cv2.namedWindow(TITLE, cv2.WINDOW_AUTOSIZE)
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.03)
            left = blank.copy()
            if latest and time.monotonic() - latest[1] < 0.6:
                image = latest[0]
                if image.shape[:2] == (480, 640):
                    left[:480] = image
                    label(left, 'LIVE   /   D405', 10, 503, GREEN)
                else:
                    left[:480] = cv2.resize(image, (640, 480))
                    label(left, '2D only   /   RGB-D requires 640 x 480', 10, 503, AMBER)
            else:
                label(left, 'Waiting for live color stream ...', 160, 250, AMBER)
            label(left, 'Right: last inference   |   Z camera, W sleeve (x,y,z) mm', 10, 527)
            try:
                data = inbox.recv(256000)
                result = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
                if result is not None and result.shape == blank.shape:
                    right = result
            except BlockingIOError:
                pass
            cv2.imshow(TITLE, np.hstack([left, right]))
            if cv2.waitKey(1) in (27, ord('q')) or cv2.getWindowProperty(TITLE, cv2.WND_PROP_VISIBLE) < 1:
                break
    finally:
        inbox.close()
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.try_shutdown()


def launch(rt, topic):
    return rt.spawn('viewer', [sys.executable, '-Bm', __name__, topic, rt.logdir.name])


def view(args, log):
    settings = prepare(
        'observe',
        handeye_dir=args.handeye_dir,
        tcp_file=args.tcp_file,
        serial=args.serial,
        scene_path=args.scene,
    )
    settings['hardware_exposure_clock'] = True
    topic = settings['limits']['camera_topic']
    rt = Runtime(None, ROOT, log.directory)
    session = log.directory.name
    try:
        camera(rt, topic)
        gui = None if args.headless else launch(rt, topic)
        rclpy.init(args=[])
        node = rclpy.create_node('jasmine_camera_only')
        packets = deque(maxlen=1)
        colors = deque(maxlen=1)
        node.create_subscription(
            Image, topic + '/color/image_raw', lambda msg: colors.append(msg), qos_profile_sensor_data
        )

        sync_errors, reasons = Counter(), Counter()
        stats = dict(
            pairs=0,
            header_leads=0,
            max_header_lead_ms=0.0,
            max_skew_ms=0.0,
            max_age_ms=0.0,
            max_gap_ms=0.0,
            inferred=0,
            paired_inference=0,
            frames_with_xyz=0,
            frames_with_track=0,
            windows=0,
            stable_windows=0,
        )
        previous = None

        def ready(color, depth, pair, timing):
            nonlocal previous
            t, u = [v.exposure_s for v in pair]
            stats['pairs'] += 1
            lead = (max(item['header_ns'] for item in timing) - time.time_ns()) / 1e6
            stats['header_leads'] += int(lead > 0)
            stats['max_header_lead_ms'] = max(stats['max_header_lead_ms'], lead)
            stats['max_skew_ms'] = max(stats['max_skew_ms'], abs(t - u) * 1000)
            stats['max_age_ms'] = max(stats['max_age_ms'], (time.time() - min(t, u)) * 1000)
            if previous is not None:
                stats['max_gap_ms'] = max(stats['max_gap_ms'], (t - previous) * 1000)
            previous = t
            packets.append((color, depth, pair[0].serial, min(t, u)))

        def reject(reason, fatal=False):
            sync_errors[reason] += 1
            packets.clear()
            if fatal:
                raise RuntimeError(reason)

        try:
            with memory_worker() as channel, closing(
                inference.Client(channel)
            ) as detector, ThreadPoolExecutor(max_workers=1) as pool:
                print('仅相机识别', detector.info['gpu'], flush=True)
                source = Source(node, settings, session, ready, reject)

                window = []
                last_stamp = None
                stable_pixels = []

                def detect(image, depth, serial, index, stamp):
                    nonlocal last_stamp
                    response = detector.predict(image, index)
                    stats['inferred'] += 1
                    why = '2D only: ' + (source.reason or 'waiting_for_rgbd')
                    rows = []
                    if depth is not None and 0 <= time.time() - stamp <= settings['limits']['max_age_s']:
                        stats['paired_inference'] += 1
                        rows = locate(depth_image(depth), source.optics, response)
                        response['surfaces'] = rows
                        response['guide'] = guide(source.optics)
                        if (
                            last_stamp is not None
                            and stamp - last_stamp > settings['limits']['max_sample_gap_s']
                        ):
                            window.clear()
                            stable_pixels.clear()
                        last_stamp = stamp
                        window.append(surface_buds(rows, serial, 'work_m'))
                        if len(window) == WINDOW:
                            stats['windows'] += 1
                            buds = fuse_surfaces(window)
                            stable_pixels[:] = [b.pixel for b in buds]
                            if buds:
                                stats['stable_windows'] += 1
                                stats['last_stable_work_mm'] = [
                                    (b.view.surface * 1000).round(2).tolist() for b in buds
                                ]
                            window.clear()
                        reasons.update(r['reason'] or 'tracked' for r in rows)
                        measured = [r for r in rows if 'work_m' in r]
                        if measured:
                            stats['frames_with_xyz'] += 1
                            stats['last_xyz'] = measured
                        if any(not r['reason'] for r in rows):
                            stats['frames_with_track'] += 1
                        why = 'RGB-D   ' + (
                            '  '.join(sorted(set(r['reason'] or 'tracked' for r in rows)))
                            or 'no mature detection'
                        )
                    elif depth is not None:
                        why = '2D only: stale_inference'
                    if gui is not None:
                        if 'surfaces' not in response:
                            window.clear()
                            stable_pixels.clear()
                        publish(session, image, response, stable_pixels, why, 'VIEW', serial, True)
                    if index == 1 or index % 150 == 0:
                        print(
                            '识别',
                            index,
                            '同步',
                            stats['pairs'],
                            '有三维坐标的帧数',
                            stats['frames_with_xyz'],
                            why,
                            flush=True,
                        )

                start = time.monotonic()
                pending = None
                index = 0
                last_pair = time.monotonic()
                while (gui is None or gui.poll() is None) and rclpy.ok():
                    if args.seconds and time.monotonic() - start >= args.seconds:
                        break
                    rclpy.spin_once(node, timeout_sec=0.05)
                    if pending is not None:
                        if not pending.done():
                            continue
                        pending.result()
                        pending = None
                    if packets:
                        color, depth, serial, stamp = packets.pop()
                        colors.clear()
                        last_pair = time.monotonic()
                    elif colors and time.monotonic() - last_pair > 0.3:
                        color, depth, serial, stamp = colors.pop(), None, '-', None
                    else:
                        continue
                    image = bgr(color)
                    if depth is None:
                        image = cv2.resize(image, (640, 480))
                    index += 1
                    pending = pool.submit(detect, image, depth, serial, index, stamp)
                if pending is not None:
                    pending.result()
                if args.headless and not stats['paired_inference']:
                    raise RuntimeError('没有同步彩深推理帧，检查 rgbd.json 和 camera.log')
                if gui is not None and gui.poll():
                    raise RuntimeError(f'显示窗口启动失败，查看 {log.directory}/viewer.log')
        except KeyboardInterrupt:
            pass
        finally:
            if 'start' in locals():
                stats.update(
                    seconds=time.monotonic() - start,
                    device=source.serial,
                    reliable=source.reliable,
                    sync_errors=dict(sync_errors),
                    detections=dict(reasons),
                )
                log.write('rgbd.json', stats)
                print('彩深汇总', {k: v for k, v in stats.items() if k != 'last_xyz'}, flush=True)
            node.destroy_node()
            rclpy.try_shutdown()
    finally:
        rt.close()


if __name__ == '__main__':
    show(*sys.argv[1:])
