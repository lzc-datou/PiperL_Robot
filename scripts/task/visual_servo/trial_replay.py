"""Compare braking settings on identical recorded feedback; no simulated plant or ROS."""
import argparse
import json
from pathlib import Path

import numpy as np

from scripts.task.servo_tracking.cartesian_control import DirectPBVS, load_control_config
from scripts.task.visual_servo.trial_report import read_rows


def compare(directory, start, duration):
    cfg = load_control_config(directory/'control.yaml')
    controllers = [DirectPBVS(cfg, linear_braking_delay_s=d) for d in (0., .16)]
    for controller in controllers:
        controller.record_linear_trial = True
    ticks = read_rows(directory/'control_ticks.jsonl')
    samples = []
    previous = None
    for row in ticks:
        stamp = row['command_stamp']
        if not start <= stamp < start+duration:
            continue
        if row['guard'] != 'running' or row['frozen'] or any(row[k] is None for k in (
                'desired_twist', 'approved_target', 'feedback_tcp_pose')):
            previous = None
            continue
        if previous is None or not 0 < stamp-previous <= cfg['max_dt']:
            for controller in controllers:
                controller.reset()
        previous = stamp
        outputs = [c.update(row['approved_target'], row['feedback_tcp_pose'], stamp, stamp,
                    row['speed_scale'], actual_time=row['feedback_stamp'], linear_feedforward=np.zeros(3))
                   for c in controllers]
        trace = controllers[1].linear_trial
        samples.append((trace['distance_m']-trace['available_m'], np.linalg.norm(outputs[0][:3]-outputs[1][:3])))
    if not samples:
        raise ValueError('指定时间范围内没有可配对控制拍')
    distance, speed = np.array(samples).T
    return dict(input='historical_feedback_fixed_zero_feedforward', start=start, duration_s=duration,
                paired_ticks=len(samples), effective_deduction_gt_1mm=int(sum(distance>.001)),
                deduction_mm_p50_p95=(1000*np.percentile(distance,[50,95])).tolist(),
                output_difference_mm_s_p50_p95=(1000*np.percentile(speed,[50,95])).tolist())


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('--start', type=float, required=True)
    parser.add_argument('--duration', type=float, required=True)
    print(json.dumps(compare(**vars(parser.parse_args())), indent=2))
