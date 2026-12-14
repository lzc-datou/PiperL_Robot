#!/usr/bin/env python3
"""Passive PiPER-L payload reader. No sending, enabling or motion APIs."""
import argparse
from datetime import datetime
import json
import math
from pathlib import Path
import sys
import time

import numpy as np

if __package__ in (None, ''):
    sys.path.insert(0, str(Path(__file__).resolve().parents[3]))

from scripts.tools.payload_identification.can_data import candump, frames_to_samples, live
from scripts.tools.payload_identification.identify import eligible, groups, pair_rows
from scripts.tools.payload_identification.model import DOWN, ROOT, current_scales, gravity, joint_limits
from scripts.tools.payload_identification.report import markdown, report
from scripts.tools.payload_identification.stationary import Stationary

MODES = {'mit': 6, 'movej': 1}
SCHEMA = 'piper_l.static.v1'


def parser():
    cli = argparse.ArgumentParser(description='PiPER-L 只读末端负载辨识，按模式独立拟合')
    sub = cli.add_subparsers(dest='action', required=True)
    collect = sub.add_parser('collect', help='被动监听本机 SocketCAN')
    collect.add_argument('--channel', default='can0')
    collect.add_argument('--mode', choices=MODES, default='mit', help='只指定计数目标，不改变控制模式')
    collect.add_argument('--poses', type=int, default=20, help='目标模式的独立姿态数')
    collect.add_argument('--seconds', type=float, help='最长监听秒数，默认不限时')
    replay = sub.add_parser('replay', help='重放一个或多个 candump -L 文件')
    replay.add_argument('files', type=Path, nargs='+')
    fit = sub.add_parser('fit', help='用已保存的 poses.json 重新计算')
    fit.add_argument('files', type=Path, nargs='+')
    for cmd in (collect, replay, fit):
        cmd.add_argument('--output', type=Path, help='新建的输出目录，不覆盖历史会话')
        cmd.add_argument(
            '--down-base',
            nargs=3,
            metavar=('X', 'Y', 'Z'),
            type=float,
            default=DOWN,
            help='基座系重力方向，默认 0 0 -1',
        )
        cmd.add_argument('--reference', type=Path, help='同模式空载参考 poses.json')
    return cli


def _save(path, obj):
    temp = path.with_suffix('.tmp')
    temp.write_text(
        json.dumps(obj, ensure_ascii=False, indent=2, allow_nan=False) + '\n', encoding='utf-8'
    )
    temp.replace(path)


def _read(path, down):
    data = json.loads(path.read_text(encoding='utf-8'))
    if (
        not isinstance(data, dict)
        or data.get('schema') != SCHEMA
        or not isinstance(data.get('rows'), list)
    ):
        raise ValueError(f'{path} 不是本工具保存的静止记录')
    if not np.allclose(gravity(data['gravity_base_m_s2']), gravity(down), atol=1e-7):
        raise ValueError(f'{path} 的基座重力方向不一致')
    seen = set()
    for row in data['rows']:
        if not isinstance(row, dict):
            raise ValueError('静止记录格式错误')
        key = (row['source'], row['start_s'])
        if row['mode'] not in (1, 6) or not math.isfinite(row['start_s']) or key in seen:
            raise ValueError('静止记录重复或模式、时间错误')
        eligible(row)  # Validate measurement vectors even for later excluded poses.
        seen.add(key)
    return data['rows']


def _bounded(frames, seconds):
    start = time.monotonic()
    for frame in frames:
        if seconds is not None and time.monotonic() - start >= seconds:
            break
        yield frame


def _stream(frames, source, data, path, args, reference=None):
    collecting = args.action == 'collect'
    rows = data['rows']
    stats = dict(source=source, valid=0, holds=0)
    data['sources'].append(stats)
    det = Stationary()
    last_print = -math.inf
    total = 0
    try:
        for sample in frames_to_samples(frames):
            stats['valid'] += int(sample['valid'])
            pose = det.update(sample)
            if pose:
                rows.append(dict(source=source, **pose))
                stats['holds'] += 1
            if not collecting:
                continue
            if pose:
                _save(path, data)
                useful = [r for r in rows if r['mode'] == MODES[args.mode] and eligible(r)]
                matched = pair_rows(useful, MODES[args.mode], reference)
                total = len(groups([r for r, _ in matched], args.down_base))
                if pose['mode'] != MODES[args.mode]:
                    det.status = '记录到其他控制模式，单独统计'
                elif not eligible(pose):
                    det.status = '距关节边界过近，已剔除'
                elif not any(r is rows[-1] for r, _ in matched):
                    det.status = '未配到同模式、各轴相差不超过 0.5° 的空载姿态'
            now = time.monotonic()
            if pose or now - last_print >= 3:
                label = '配对姿态' if reference is not None else '独立姿态'
                print(f'{args.mode.upper()} {label} {total}/{args.poses}  {det.status}', flush=True)
                last_print = now
            if total >= args.poses:
                break
    except KeyboardInterrupt:
        if not collecting:
            raise
        print('监听已结束，正在分析已记录的静止段。')
    stats['events'] = dict(det.counts)
    print(f"{source}  完整测量组 {stats['valid']}，静止段 {stats['holds']}", flush=True)


def run(args):
    output = args.output or ROOT / 'outputs' / 'payload_identification' / datetime.now().strftime(
        '%Y%m%d_%H%M%S_%f'
    )
    data = dict(schema=SCHEMA, gravity_base_m_s2=gravity(args.down_base).tolist(), rows=[], sources=[])
    current_scales()
    joint_limits()
    reference = None
    if args.reference:
        reference = _read(args.reference, args.down_base)
        if not reference:
            raise ValueError('空载对照没有静止记录')
    if args.action == 'collect':
        if reference is not None:
            available = sum(r['mode'] == MODES[args.mode] and eligible(r) for r in reference)
            if not available:
                raise ValueError('空载对照没有目标模式的可用姿态')
            if available < args.poses:
                print(
                    f'空载对照仅有 {available} 段同模式可用记录，配对目标降为 {available}，验收条件不变。'
                )
                args.poses = available
        if args.poses < 1 or (
            args.seconds is not None and (not math.isfinite(args.seconds) or args.seconds <= 0)
        ):
            raise ValueError('目标姿态数和监听时长必须为正')
    else:
        if len({f.resolve() for f in args.files}) != len(args.files):
            raise ValueError('同一文件不能重复输入')
        for f in args.files:
            if not f.is_file():
                raise ValueError(f'输入文件不存在 {f}')
    output.mkdir(parents=True, exist_ok=False)
    path = output / 'poses.json'
    try:
        if args.action == 'collect':
            print(
                f'只监听 {args.channel}，不发送任何指令。按 Ctrl+C 提前结束并分析。\n{output}',
                flush=True,
            )
            frames = live(args.channel)
            try:
                _stream(_bounded(frames, args.seconds), args.channel, data, path, args, reference)
            finally:
                frames.close()
        elif args.action == 'replay':
            for f in args.files:
                _stream(candump(f), str(f), data, path, args)
                _save(path, data)
        else:
            for f in args.files:
                rows = _read(f, args.down_base)
                data['sources'].append(dict(source=str(f), holds=len(rows)))
                data['rows'].extend(rows)
            if len({(r['source'], r['start_s']) for r in data['rows']}) != len(data['rows']):
                raise ValueError('会话包含重复的静止记录')
        if reference is not None:
            keys = {(r['source'], r['start_s']) for r in reference}
            if any((r['source'], r['start_s']) in keys for r in data['rows']):
                raise ValueError('装载数据与空载对照包含相同记录')
        _save(path, data)
        info = report(
            data['rows'],
            data['sources'],
            args.down_base,
            reference,
            str(args.reference) if args.reference else None,
        )
        _save(output / 'report.json', info)
        (output / 'report.md').write_text(markdown(info), encoding='utf-8')
    except BaseException:
        if not any(output.iterdir()):
            output.rmdir()
        else:
            print(f'已保留部分数据 {output}', file=sys.stderr)
        raise
    for name in MODES:
        fit = info[name]
        status = '通过离线检查' if fit['result'] else '未通过，' + '，'.join(fit['reasons'])
        print(f"{name.upper()}  {fit['poses']} 组独立姿态，{status}")
    print(f"报告 {output/'report.md'}")
    if args.action == 'collect':
        return 0 if info[args.mode]['result'] else 2
    return 0 if any(info[name]['result'] for name in MODES) else 2


def main(argv=None):
    args = parser().parse_args(argv)
    try:
        return run(args)
    except (OSError, ValueError, TypeError, KeyError, RuntimeError, np.linalg.LinAlgError) as exc:
        print(f'辨识中止，{exc}', file=sys.stderr)
        return 1


if __name__ == '__main__':
    sys.exit(main())
