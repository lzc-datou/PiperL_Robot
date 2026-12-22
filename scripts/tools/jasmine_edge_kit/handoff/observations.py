#!/usr/bin/env python3
"""Validate image observations and optionally relay them on a dedicated ROS 2 topic."""

import argparse
from contextlib import nullcontext
import json
import math
from pathlib import Path
import sys
import time


TOPIC = "/jasmine/vision/observations"
SCHEMA = "jasmine.vision.observation.v1"
TIME_SOURCES = {"recorded_capture_ms", "video_position_ms", "host_received_unix_ms", "unavailable"}


def require(condition, message):
    if not condition:
        raise ValueError(message)


def number(value):
    return type(value) in (int, float) and math.isfinite(value)


def index(value):
    return type(value) is int and value >= 0


def text_value(value):
    return isinstance(value, str) and bool(value.strip())


def validate_measurement(item, target=False):
    box = item["box_xyxy"]
    require(isinstance(box, list) and len(box) == 4 and all(number(x) for x in box),
            "box_xyxy must contain four finite pixel coordinates")
    require(box[2] > box[0] and box[3] > box[1], "empty or inverted box_xyxy")
    score = item["confidence"]
    if target and "confidence_source" in item:
        require(item["confidence_source"] == "not_provided_by_sam2_mask" and score is None,
                "the SAM2 mask confidence marker requires a null score")
    else:
        require(number(score) and 0 <= score <= 1, "confidence must be between 0 and 1")
    if target and item["class_id"] is None and item["class_name"] is None:
        return
    require(index(item["class_id"]) and text_value(item["class_name"]), "invalid class_id/class_name")


def observation(frame):
    require(isinstance(frame, dict), "expected a JSON object")
    require(index(frame["frame_index"]), "invalid frame_index")
    for key in ("camera_id", "frame_id", "source", "model_version"):
        require(text_value(frame[key]), f"invalid {key}")
    require(frame["coordinate_frame"] == "image_pixels", "coordinate_frame must be image_pixels")
    size = frame["image_size"]
    require(isinstance(size, list) and len(size) == 2 and all(index(n) and n > 0 for n in size),
            "image_size must be [width, height] in pixels")
    timestamp = frame["timestamp_ms"]
    source = frame["timestamp_source"]
    require(source in TIME_SOURCES, "unknown timestamp_source")
    require(timestamp is None if source == "unavailable" else number(timestamp) and timestamp >= 0,
            "timestamp_ms must match timestamp_source")
    require(frame["point_camera_m"] is None and frame["point_base_m"] is None,
            "metric points are outside this observation schema")
    require(isinstance(frame["detections"], list), "detections must be a list")
    for detection in frame["detections"]:
        validate_measurement(detection)
    target = frame["target"]
    phase = target["status"]
    require(phase in ("tracked", "lost", "uninitialized"), "unknown tracking status")
    require(target["track_id"] is None if phase == "uninitialized" else index(target["track_id"]),
            "invalid track_id for tracking status")
    if phase == "tracked":
        validate_measurement(target, target=True)
    else:
        require(all(target[k] is None for k in ("class_name", "class_id", "box_xyxy", "confidence")),
                "unobserved target has measurements")

    # Select fields explicitly so extensions cannot introduce motion commands.
    keys = ("frame_index", "timestamp_ms", "timestamp_source", "image_size", "coordinate_frame",
            "source", "camera_id", "frame_id", "model_version", "point_camera_m", "point_base_m")
    packet = {key: frame[key] for key in keys}
    if "source_frame" in frame:
        require(frame["source_frame"] is None or index(frame["source_frame"]), "invalid source_frame")
        packet["source_frame"] = frame["source_frame"]
    if "run_id" in frame:
        require(text_value(frame["run_id"]), "invalid run_id")
        packet["run_id"] = frame["run_id"]
    if "measurement_source" in frame:
        require(text_value(frame["measurement_source"]), "invalid measurement_source")
        packet["measurement_source"] = frame["measurement_source"]
    measurement = ("class_id", "class_name", "confidence", "box_xyxy")
    packet["detections"] = [{key: det[key] for key in measurement} for det in frame["detections"]]
    packet["target"] = {key: target[key] for key in ("track_id", "status", *measurement)}
    if phase == "tracked" and "confidence_source" in target:
        packet["target"]["confidence_source"] = target["confidence_source"]
    packet.update(schema_version=SCHEMA, status="observe_again" if phase == "tracked" else "invalid",
                  calibration_version=None, result_age_ms=None, grasp_point_m=None, cut_point_m=None,
                  stem_axis_unit_vector=None, frame_id_3d=None)
    return packet


def load_packet(raw, wire=False):
    try:
        frame = json.loads(raw)
        packet = observation(frame)
        if wire:
            require(frame == packet, "message does not match observation schema v1")
        return packet
    except (KeyError, TypeError, OverflowError) as exc:
        raise ValueError(f"invalid observation field: {exc}") from exc


def packets(source):
    with (nullcontext(sys.stdin) if source == "-" else Path(source).open(encoding="utf-8")) as stream:
        count = 0
        for line_no, line in enumerate(stream, 1):
            if line.strip():
                try:
                    packet = load_packet(line)
                except ValueError as exc:
                    raise ValueError(f"{source}, line {line_no}: {exc}") from exc
                count += 1
                yield packet
        require(count > 0, "input contains no observations")


def encode(packet):
    return json.dumps(packet, ensure_ascii=False, allow_nan=False, separators=(",", ":"))


def relay_ros(args):
    try:
        import rclpy
        from rclpy.duration import Duration
        from std_msgs.msg import String
    except ImportError as exc:
        raise ValueError("ROS 2 environment required. Source its setup.bash and use its Python.") from exc

    rclpy.init(args=[])
    node = rclpy.create_node("jasmine_observation_" + args.command)
    try:
        if args.command == "publish":
            pub = node.create_publisher(String, TOPIC, 10)
            deadline = time.monotonic() + args.timeout
            while not pub.get_subscription_count():
                if time.monotonic() >= deadline:
                    raise ValueError("no observation subscriber discovered before timeout")
                rclpy.spin_once(node, timeout_sec=0.1)
            count = 0
            for packet in packets(args.input):
                msg = String()
                msg.data = encode(packet)
                pub.publish(msg)
                count += 1
                if args.hz:
                    time.sleep(1 / args.hz)
            if not pub.wait_for_all_acked(Duration(seconds=args.timeout)):
                raise ValueError("middleware acknowledgement timed out")
            return count

        received = 0
        last = time.monotonic()

        def on_message(msg):
            nonlocal received, last
            packet = load_packet(msg.data, wire=True)
            print(encode(packet), flush=True)
            received += 1
            last = time.monotonic()

        node.create_subscription(String, TOPIC, on_message, 10)
        while args.count == 0 or received < args.count:
            rclpy.spin_once(node, timeout_sec=0.2)
            if time.monotonic() - last > args.timeout:
                raise ValueError(f"receiver timed out after {received} observations")
        return received
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    offline = commands.add_parser("replay", help="validate input and write wire JSONL to stdout")
    publish = commands.add_parser("publish", help=f"publish observations to {TOPIC}")
    receive = commands.add_parser("receive", help="validate received observations and print JSONL")
    for item in (offline, publish):
        item.add_argument("input", help="runtime or recorded JSONL path, or - for stdin")
    publish.add_argument("--hz", type=float, default=5, help="replay rate; 0 uses producer rate")
    receive.add_argument("--count", type=int, default=0, help="stop after N messages; 0 listens continuously")
    for item in (receive, publish):
        item.add_argument("--timeout", type=float, default=30, help="discovery, idle, or ack timeout in seconds")
    args = parser.parse_args()
    count = 0
    try:
        if args.command == "replay":
            for packet in packets(args.input):
                print(encode(packet), flush=True)
                count += 1
        else:
            require(number(args.timeout) and args.timeout > 0, "timeout must be positive")
            if args.command == "publish":
                require(number(args.hz) and args.hz >= 0, "hz must be nonnegative")
            elif args.count < 0:
                raise ValueError("count must be nonnegative")
            count = relay_ros(args)
    except KeyboardInterrupt:
        return 130
    except (OSError, ValueError) as exc:
        print(exc, file=sys.stderr)
        return 1
    print(f"{args.command}: {count} observations", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
