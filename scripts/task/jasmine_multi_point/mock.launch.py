import os
from pathlib import Path
from scripts.task.jasmine_multi_point.camera.configuration import transport
from scripts.task.jasmine_multi_point.planner import planning


def generate_launch_description():
    transport('sim')
    return planning(
        Path(os.environ.get('JASMINE_MOCK_INITIAL', Path(__file__).parent / 'config/initial.yaml')), 'sim'
    )
