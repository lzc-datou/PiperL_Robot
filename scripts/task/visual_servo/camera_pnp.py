"""Configure the D405 color stream before starting the existing camera launcher."""
import argparse
from decimal import Decimal, InvalidOperation
import os
from pathlib import Path
from tempfile import NamedTemporaryFile

import yaml


CONFIG = Path(__file__).with_name('config')
OUTPUT = Path(__file__).resolve().parents[3]/'outputs/tasks/visual_servo/camera_options'
PRESETS = {'--exposure-2ms': 2, '--exposure-4ms': 4, '--short-exposure': 8}


def exposure_us(value):
    try:
        ms = Decimal(value)
    except InvalidOperation:
        ms = Decimal('NaN')
    if not ms.is_finite() or not Decimal('0.001') <= ms <= Decimal('2147483.647'):
        raise argparse.ArgumentTypeError('曝光须为正数，单位 ms，最小输入精度 0.001 ms')
    us = int(ms*1000)
    if Decimal(us)/1000 != ms:
        raise argparse.ArgumentTypeError('曝光必须能精确换算为整数微秒，例如 4.5')
    return us


def main(argv=None):
    parser = argparse.ArgumentParser(prog='run_local.sh camera-pnp', allow_abbrev=False,
                                     description='D405 彩色流。省略曝光和增益时使用自动曝光。')
    exposure = parser.add_mutually_exclusive_group()
    exposure.add_argument('--exposure-ms', dest='us', type=exposure_us, metavar='MS',
                          help='固定曝光时间（毫秒），例如 4、4.5、6')
    for flag, ms in PRESETS.items():
        exposure.add_argument(flag, dest='us', action='store_const', const=ms*1000,
                              help=f'固定曝光 {ms} ms')
    parser.add_argument('--gain', type=int, help='手动增益，指定曝光时默认 64')
    parser.add_argument('--dry-run', action='store_true', help='只打印请求配置，不启动相机')
    parser.add_argument('--tracking', action='store_true', help=argparse.SUPPRESS)
    parser.add_argument('--color-only', action='store_true', help=argparse.SUPPRESS)
    args = parser.parse_args(argv)
    if args.gain is not None:
        if args.us is None:
            parser.error('--gain 需要同时指定曝光，例如 --exposure-ms 4 --gain 64')
        if not 0 <= args.gain <= 2**31-1:
            parser.error('--gain 需要非负整数，实际范围由相机驱动决定')

    profile = CONFIG/'camera_pnp.yaml'
    options = yaml.safe_load(profile.read_text())
    if args.us is not None:
        gain = 64 if args.gain is None else args.gain
        options.update({'depth_module.enable_auto_exposure': False,
                        'depth_module.exposure': args.us, 'depth_module.gain': gain})
        print(f'D405 请求 {args.us/1000:g} ms 曝光、增益 {gain}。实际值请核对同帧元数据。', flush=True)
    if args.dry_run:
        print(yaml.safe_dump(options), end='')
        return
    if args.us is not None:
        # The ROS launch process reads this file after exec. Never overwrite
        # another session's settings or modify the checked-in camera profiles.
        OUTPUT.mkdir(parents=True, exist_ok=True)
        with NamedTemporaryFile('w', dir=OUTPUT, prefix=f'{args.us}us_g{gain}_',
                                suffix='.yaml', delete=False) as stream:
            yaml.safe_dump(options, stream)
            profile = Path(stream.name)
    command = ['bash', 'scripts/tools/handeye_calibration/session.sh', 'camera',
               '--color-only', '--camera-options', str(profile)]
    if args.tracking:
        command.append('--tracking')
    os.execvp('bash', command)


if __name__ == '__main__':
    main()
