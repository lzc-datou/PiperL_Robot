"""Reproduce one pre-refactor ablation with the same built-in image trajectory."""
import argparse

import rclpy
import yaml

from tests.visual_demo import ROOT, run

BASE = ROOT/'scripts/task/visual_servo/config/combined_follow.yaml'
VARIANTS = {
    'A': {},  # MIT, no --predictive
    'B': {},  # prior predictive controller
    'C': dict(periodic_fit=False),
    'D': dict(limit_pursuit=False),
    'E': dict(dynamic_view=True),
    'F': dict(roll_relief=False),
    'G': dict(sim_servo='simplified'),
}


def config_for(variant, directory):
    config = yaml.safe_load(BASE.read_text())
    config.update(VARIANTS[variant])
    for name in ('board_config', 'servo_config', 'tcp_file'):
        if config.get(name):
            config[name] = str((BASE.parent/config[name]).resolve())
    directory.mkdir(parents=True, exist_ok=True)
    output = directory/(variant+'.yaml')
    output.write_text(yaml.safe_dump(config, allow_unicode=True))
    return output


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('variant', choices=VARIANTS)
    parser.add_argument('--cycles', type=int, default=2)
    args = parser.parse_args()
    args.config = config_for(args.variant, ROOT/'outputs/tasks/visual_servo/ablation_configs')
    args.input, args.legacy = 'image', args.variant == 'A'
    rclpy.init(args=[])
    try:
        run(args)
    finally:
        rclpy.try_shutdown()
