"""只订阅 D405 彩色图，在本机显示 YOLO26s 检测和 BoT-SORT 轨迹。"""
import argparse
import json
import os
from pathlib import Path
import time

import cv2
import numpy as np
import yaml

from scripts.tools.jasmine_edge_kit.runtime import run_vision as vision

WINDOW = 'D405 | YOLO26s + BoT-SORT | 2D only'
COLORS = ((80, 235, 80), (20, 190, 255), (255, 185, 75))


def color_topic():
    path = Path(__file__).resolve().parents[1] / 'handeye_calibration/config/config.yaml'
    cfg = yaml.safe_load(path.read_bytes())
    return '/' + '/'.join([cfg['camera_namespace'].strip('/'), cfg['camera_name'].strip('/'),
                           'color/image_raw'])


def bgr(msg):
    fmt = msg.encoding.lower()
    h, w, step = msg.height, msg.width, msg.step
    if fmt not in ('rgb8', 'bgr8') or min(h, w) <= 0 or step < w * 3 or len(msg.data) != h * step:
        raise ValueError(f'彩色图像格式或长度错误 {fmt} {w}x{h} step={step}')
    pixels = np.frombuffer(msg.data, np.uint8).reshape(h, step)[:, :w*3].reshape(h, w, 3)
    return cv2.cvtColor(pixels, cv2.COLOR_RGB2BGR) if fmt == 'rgb8' else pixels.copy()


def annotate(image, tracks, threshold):
    for row in tracks:
        if row['confidence'] < threshold:
            continue
        x, y, right, bottom = (round(n) for n in row['box_xyxy'])
        color = COLORS[row['class_id']]
        cv2.rectangle(image, (x, y), (right, bottom), color, 2)
        label = f"#{row['track_id']} {row['class_name']} {row['confidence']:.2f}"
        pos = (min(x, max(0, image.shape[1] - 220)), max(18, y - 5))
        cv2.putText(image, label, pos, cv2.FONT_HERSHEY_SIMPLEX, .54, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(image, label, pos, cv2.FONT_HERSHEY_SIMPLEX, .54, color, 1, cv2.LINE_AA)
    return image


def observe(node, infer, threshold):
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Image

    topic = color_topic()
    print(f"只读预览 {topic}  ROS_DOMAIN_ID={os.environ.get('ROS_DOMAIN_ID')}  按 Q 或 Esc 退出", flush=True)
    latest = None

    def receive(msg):
        nonlocal latest
        latest = msg

    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    node.create_subscription(Image, topic, receive, qos)
    cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(WINDOW, 960, 720)
    waiting = np.zeros((480, 640, 3), np.uint8)
    cv2.putText(waiting, 'Waiting for D405 color...   Q: exit', (35, 240),
                cv2.FONT_HERSHEY_SIMPLEX, .8, (240, 240, 240), 2, cv2.LINE_AA)
    last = None
    index = 0
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=.03)
        if latest is not None:
            image = bgr(latest)
            latest = None
            _, tracks = infer(image, index)
            index += 1
            cv2.imshow(WINDOW, annotate(image, tracks, threshold))
            last = time.monotonic()
        elif last is None or time.monotonic() - last > .5:
            cv2.imshow(WINDOW, waiting)
        if cv2.waitKey(1) & 0xff in (27, ord('q'), ord('Q')) or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
            break


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--device', default='0', choices=('0', 'cpu'), help='默认 CUDA 0')
    parser.add_argument('--min-confidence', type=float, help='仅过滤显示框，范围 0.25 到 1')
    args = parser.parse_args()
    if args.min_confidence is not None and not .25 <= args.min_confidence <= 1:
        parser.error('显示置信度必须在 0.25 到 1 之间')
    if not os.environ.get('DISPLAY') and not os.environ.get('WAYLAND_DISPLAY'):
        parser.error('请在有图形桌面的本机终端运行')
    import rclpy
    from rclpy.executors import ExternalShutdownException
    import torch
    if args.device == '0' and not torch.cuda.is_available():
        parser.error('当前 Python 未找到 CUDA，可在主机终端运行或指定 --device cpu')
    weights = vision.KIT / 'models/best.pt'
    vision.check_weight(weights)
    settings = json.loads((vision.RUNTIME / 'settings.json').read_text())
    if settings['detection'].get('half') is False:
        settings['detection'].pop('half')  # Same FP32 default as the offline worker.
    threshold = args.min_confidence or settings['report_confidence']
    print('推理设备', torch.cuda.get_device_name(0) if args.device == '0' else 'CPU', flush=True)
    infer = vision.build_inference(weights, args.device, settings)
    rclpy.init(args=[])
    node = rclpy.create_node('jasmine_color_view', enable_rosout=False, start_parameter_services=False)
    try:
        observe(node, infer, threshold)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
