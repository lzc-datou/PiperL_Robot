#!/usr/bin/env python3
"""Capture owned CAN panel windows using static data, without any CAN backend."""
import argparse
import importlib.util
import os
from pathlib import Path
import queue
import sys

os.environ['QT_QPA_PLATFORM'] = 'offscreen'
ROOT = Path(__file__).resolve().parents[3]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from PyQt5 import QtWidgets
from scripts.tools.control_panel.backend import PORT_BUSY, command_message
from scripts.tools.control_panel.core import COMMANDS, DEFAULT_HOME_SPEED, home_frames


class PreviewBackend:
    demo = True
    home_speed = DEFAULT_HOME_SPEED

    def __init__(self, scenario):
        connected = scenario != 'normal'
        self.events = queue.Queue()
        self.state = dict(interfaces={'can0': (connected, 1000000, 'ERROR-ACTIVE' if connected else 'STOPPED'),
                                     'can1': (False, 1000000, 'STOPPED')},
                          channel='can0', scanned=True, can_connect=not connected,
                          connected=connected, busy=scenario == 'busy', coordinated=scenario == 'coordinated')
        messages = {
            'normal': 'can0 未启用',
            'connected': 'can0 已连接',
            'coordinated': '机械臂使能已确认 · 六轴反馈正常',
            'busy': command_message('reset', [COMMANDS['reset']], demo=False),
            'home': command_message('home', home_frames(self.home_speed), demo=False),
            'error': PORT_BUSY,
        }
        self.events.put(messages[scenario])

    def snapshot(self):
        return dict(self.state)

    def select(self, channel):
        raise RuntimeError('Preview must not select a port')

    def submit(self, action):
        raise RuntimeError('Preview must not submit an operation')

    def emergency_stop(self):
        raise RuntimeError('Preview must not request a stop')

    def close(self):
        pass


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--label', choices=('before', 'after'), default='after')
    parser.add_argument('--source', type=Path, help='Optional saved app.py for reproducing the baseline')
    parser.add_argument('--output-dir', type=Path,
                        default=ROOT/'outputs/generated_images/control_panel')
    args = parser.parse_args()
    if args.source:
        spec = importlib.util.spec_from_file_location('control_panel_preview_source', args.source)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        Panel = module.Panel
    else:
        from scripts.tools.control_panel.app import Panel
    application = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    output = args.output_dir/args.label
    output.mkdir(parents=True, exist_ok=True)
    for scenario in ('normal', 'connected', 'coordinated', 'busy', 'home', 'error'):
        for width, height in ((900, 720), (720, 640), (520, 480)):
            panel = Panel(PreviewBackend(scenario))
            try:
                panel.timer.stop()
                panel.resize(width, height)
                panel.show()
                application.processEvents()
                path = output/f'{scenario}_{width}x{height}.png'
                if not panel.grab().save(str(path)):
                    raise RuntimeError(f'Cannot save preview: {path}')
                print(path)
            finally:
                panel.close()
                application.processEvents()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
