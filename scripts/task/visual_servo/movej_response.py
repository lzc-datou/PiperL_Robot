"""Read-only position response analysis. Never open CAN or publish arm commands."""
import argparse
from datetime import datetime
import json
from pathlib import Path
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[3]/'outputs/tasks/visual_servo/movej_response'


def series(rows):
    if len(rows) < 3:
        raise ValueError('缺少连续位置样本')
    t = np.array([r[0] for r in rows], float)
    q = np.asarray([r[1] for r in rows], float)
    if (q.shape != (len(rows), 6) or not np.isfinite(t).all() or not np.isfinite(q).all()
            or np.any(np.diff(t) <= 0)):
        raise ValueError('六轴位置或时间戳异常')
    return t, q


def analyse(commands, feedback):
    """Match ROS header times within a contiguous motion, not arrival order."""
    t, q = series(commands)
    f, y = series(feedback)
    dt = np.diff(t)
    j = np.searchsorted(t, f, side='right')-1
    valid = (j >= 0) & (f <= t[-1]) & (f-t[j] < .04)
    if valid.sum() < 3:
        raise ValueError('缺少时间重合的指令与反馈')
    err = np.rad2deg(np.abs(q[j[valid]]-y[valid]))
    result = dict(samples=[len(t), len(f)], matched=int(valid.sum()),
                  timebase='ROS header, no CAN timestamps',
                  interval_ms_p50_p99_max=np.percentile(dt*1000., [50, 99, 100]).tolist(),
                  gaps_over_40ms=int(np.sum(dt > .04)), feedback_gaps_over_40ms=int(np.sum(np.diff(f) > .04)),
                  following_abs_deg_p95_max=np.percentile(err, [95, 100], axis=0).tolist(),
                  axes={})
    # Use identical samples for all candidate shifts. A cut makes latency and
    # settling ambiguous, so report the discontinuity instead of joining runs.
    continuous = not (result['gaps_over_40ms'] or result['feedback_gaps_over_40ms'])
    keep = (f >= t[0]+.30) & (f <= t[-1])
    lags = np.arange(0, 301, 5)
    for i in range(6):
        axis = dict(span_deg=float(np.rad2deg(np.ptp(q[:, i]))), lag_ms=None,
                    similarity=None, excursion_deg=None, settled_after_ms=None)
        result['axes'][f'J{i+1}'] = axis
        if not continuous or axis['span_deg'] < .05:
            continue
        post = (f >= t[0]) & (f <= t[-1]+.5)
        axis['excursion_deg'] = float(np.rad2deg(max(0., y[post,i].max()-q[:,i].max(),
                                                        q[:,i].min()-y[post,i].min())))
        # Last significant change of the position target, then a full 200 ms
        # of feedback inside 0.05 deg. This is not a hardware stop timestamp.
        changing = np.flatnonzero(abs(q[:,i]-q[-1,i]) > np.deg2rad(.005))
        if changing.size:
            last = t[changing[-1]+1]
            outside = np.flatnonzero((f >= last) & (abs(y[:,i]-q[-1,i]) > np.deg2rad(.05)))
            start = max(np.searchsorted(f, last), outside[-1]+1 if outside.size else 0)
            if start < len(f) and f[-1]-f[start] >= .20:
                axis['settled_after_ms'] = float(1000.*(f[start]-last))
        if keep.sum() < 50 or np.ptp(y[keep,i]) < np.deg2rad(.05):
            continue
        ref = np.interp(f[keep][None,:]-lags[:,None]*.001, t, q[:,i])
        ref -= ref.mean(axis=1, keepdims=True)
        measured = y[keep,i]-y[keep,i].mean()
        corr = (ref @ measured)/np.maximum(1e-15, np.linalg.norm(ref,axis=1)*np.linalg.norm(measured))
        best = int(corr.argmax())
        axis['similarity'] = float(corr[best])
        if 0 < best < len(corr)-1 and corr[best] >= .9:
            axis['lag_ms'] = int(lags[best])
    return result


def read_trial(directory):
    cfg = json.loads((directory/'configuration.json').read_text())
    if cfg.get('joint_command_mode') != 'movej_tracking' or cfg.get('mode') not in ('sim', 'real'):
        raise ValueError('需要 MoveJ 会话')
    topic = 'control/joint_states' if cfg['mode'] == 'real' else 'control/movej_reference'
    chunks = {}
    with (directory/'execution_endpoint.jsonl').open() as stream:
        for r in map(json.loads, stream):
            if r.get('topic') != topic or r.get('velocities'):
                raise ValueError('执行通道或位置指令格式不匹配')
            key = r.get('generation'), r.get('guard_epoch')
            chunks.setdefault(key, [[], []])[0].append((r['stamp'], r['positions']))
    with (directory/'control_ticks.jsonl').open() as stream:
        for r in map(json.loads, stream):
            key = r.get('generation'), r.get('guard_epoch')
            if key not in chunks or r.get('feedback_stamp') is None or r.get('joints_rad') is None:
                continue
            feedback = chunks[key][1]
            item = (r['feedback_stamp'], r['joints_rad'])
            if not feedback or feedback[-1] != item:
                feedback.append(item)
    if not chunks:
        raise ValueError('没有 MoveJ 指令')
    results = {}
    for key, (commands, feedback) in chunks.items():
        try:
            results[str(key)] = analyse(commands, feedback)
        except ValueError as exc:
            results[str(key)] = dict(error=str(exc), samples=[len(commands), len(feedback)])
    return dict(mode=cfg['mode'], topic=topic, segments=results)


def record(seconds):
    """Only subscribe to the existing Guard and official driver in the operator's domain."""
    import rclpy
    from sensor_msgs.msg import JointState
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from scripts.task.servo_tracking.core import JOINTS
    if not 1 <= seconds <= 120:
        raise ValueError('记录时长须在 1～120 秒')
    data = dict(commands=[], feedback=[])
    rclpy.init(args=[])
    node = rclpy.create_node('movej_response_recorder')
    def receive(msg, channel):
        if any(msg.name.count(name) != 1 for name in JOINTS) or len(msg.position) != len(msg.name):
            raise ValueError('关节名或反馈不完整')
        if channel == 'commands' and (msg.velocity or msg.effort):
            raise ValueError('非位置指令')
        stamp = msg.header.stamp
        data[channel].append((stamp.sec+1e-9*stamp.nanosec,
                              [msg.position[msg.name.index(name)] for name in JOINTS]))
    try:
        node.create_subscription(JointState, '/piper_servo/control/joint_states',
                                 lambda msg: receive(msg, 'commands'), 100)
        node.create_subscription(JointState, '/piper_servo/feedback/joint_states',
                                 lambda msg: receive(msg, 'feedback'),
                                 QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT))
        end = time.monotonic()+seconds
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.05)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return data


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    selection = parser.add_mutually_exclusive_group(required=True)
    selection.add_argument('--session', type=Path)
    selection.add_argument('--record-seconds', type=int)
    selection.add_argument('--samples', type=Path)
    args = parser.parse_args()
    folder = ROOT/datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    folder.mkdir(parents=True)
    print(folder, flush=True)
    if args.session:
        result = dict(source=str(args.session.resolve()), **read_trial(args.session))
    else:
        raw = record(args.record_seconds) if args.samples is None else json.loads(args.samples.read_text())
        (folder/'samples.json').write_text(json.dumps(raw, allow_nan=False))
        result = analyse(raw['commands'], raw['feedback'])
    (folder/'response.json').write_text(json.dumps(result, indent=2, allow_nan=False, ensure_ascii=False))
    if 'segments' in result and any('error' in r for r in result['segments'].values()):
        return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
