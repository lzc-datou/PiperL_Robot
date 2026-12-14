#!/usr/bin/env python3
"""Run the desktop panel; --demo never opens CAN or starts ROS."""
import argparse
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))


def main():
    from scripts.tools.control_panel.mit_home import DEFAULT_SPEED
    parser = argparse.ArgumentParser(description='PiPER-L 底层 CAN 五按钮面板')
    parser.add_argument('--demo', action='store_true', help='离线演示，不打开 CAN')
    parser.add_argument('--screenshot', type=Path, help='仅演示模式：保存界面截图后退出')
    parser.add_argument('--home-speed', type=int, default=DEFAULT_SPEED, help='MoveJ 速度百分比，默认 10%%。trajectory 下指定 1–100 时按 1 rad/s 的百分比限速')
    parser.add_argument('--home-mode', choices=('movej', 'mit', 'trajectory'), default='movej',
                        help='默认 movej 由控制器规划。mit 单次发六轴零位，无面板限速。trajectory 使用六轴独立 MIT 实时伺服')
    parser.add_argument('--mit-integral', action='store_true', help='仅 trajectory 模式启用实验性 MIT 积分力矩补偿')
    args = parser.parse_args()
    if args.mit_integral and args.home_mode != 'trajectory':
        parser.error('--mit-integral 仅用于 --home-mode trajectory')
    if args.home_mode == "mit" and args.home_speed is not None:
        parser.error("MIT 单次回零不支持 --home-speed，请使用 --home-mode trajectory")
    if args.home_speed is not None and not 1 <= args.home_speed <= 100:
        parser.error('--home-speed 必须为 1–100')
    if args.screenshot and not args.demo:
        parser.error('--screenshot 必须与 --demo 一起使用')
    from PyQt5 import QtCore, QtGui, QtWidgets
    from scripts.tools.control_panel.backend import Backend
    from scripts.tools.control_panel.app import Panel
    application = QtWidgets.QApplication(sys.argv[:1])
    application.setFont(QtGui.QFont('Noto Sans CJK SC', 10))
    settings = None if args.demo else QtCore.QSettings('PiperL', 'RawCanPanel')
    channel = 'can0' if args.demo else (settings.value('last_port', '', type=str) or None)
    backend = Backend(channel, demo=args.demo, home_speed=args.home_speed, home_mode=args.home_mode,
                      mit_integral=args.mit_integral)
    window = Panel(backend, settings)
    window.show()
    if args.screenshot:
        def capture():
            args.screenshot.parent.mkdir(parents=True, exist_ok=True)
            if not window.grab().save(str(args.screenshot)):
                raise RuntimeError('无法保存截图')
            window.close()
        QtCore.QTimer.singleShot(1800, capture)
    return application.exec_()


if __name__ == '__main__':
    raise SystemExit(main())
