"""Start only a planner or a measured-position controller, never a CAN driver."""

import os
from pathlib import Path
from scripts.task.jasmine_multi_point.planner import planning


def generate_launch_description():
    initial = Path(os.environ['JASMINE_OBSERVATION_FILE']).resolve(strict=True)
    mode = os.environ['JASMINE_PLANNING_MODE']
    if mode not in ('preview', 'execute'):
        raise ValueError('invalid physical planning mode')
    return planning(initial, mode)
