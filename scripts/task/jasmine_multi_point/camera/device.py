"""Read-only discovery and D405 preflight."""

import time


def camera_present(topic):
    """Discovery only. Do not open a second instance of an existing D405."""
    import rclpy

    namespace, name = topic.rsplit('/', 1)
    rclpy.init(args=[])
    node = rclpy.create_node('jasmine_camera_discovery', enable_rosout=False, start_parameter_services=False)
    try:
        until = time.monotonic() + 1.35
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=0.06)
            if (name, namespace) in node.get_node_names_and_namespaces() or node.count_publishers(
                topic + '/color/image_raw'
            ):
                return True
        return False
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def confirm_device(opts, timeout=9.0):
    """Do not even start the physical stack without a matching live RGB-D stream."""
    import numpy as np
    import rclpy

    from scripts.tools.monitoring.jasmine_view import bgr

    from .rgbd import depth_image
    from .source import Source

    rclpy.init(args=[])
    node = rclpy.create_node('jasmine_rgbd_check', enable_rosout=False, start_parameter_services=False)
    good, bad = [], []

    def good_frame(c, d, pair, timing):
        # Confirm pixel payloads as well as transport and metadata. This
        # does not grant a motion lease or select a flower for the task.
        bgr(c)
        depth = depth_image(d)
        if np.count_nonzero((depth >= 70) & (depth <= 500)) < 45:
            raise ValueError('no_usable_depth_in_preflight')
        if good and pair[0].exposure_s - good[-1] > opts['limits']['max_sample_gap_s']:
            good.clear()
        good.append(pair[0].exposure_s)

    def bad_frame(reason, fatal):
        good.clear()
        if fatal:
            bad.append(reason)

    try:
        sensor = Source(node, opts, 'preflight', good_frame, bad_frame)
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and not bad and len(good) < 5:
            rclpy.spin_once(node, timeout_sec=0.05)
        if bad or len(good) < 5:
            raise ValueError('驱动未启动，D405 预检未通过 ' + (bad[0] if bad else sensor.reason))
        return sensor.snapshot
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
