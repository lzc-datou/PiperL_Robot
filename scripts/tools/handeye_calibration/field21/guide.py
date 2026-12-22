"""2026-12-16 固定板验证。每次人工回车采一组，仅订阅已有反馈，不启动设备或求解手眼。"""
import argparse
import hashlib
import json
import os
import subprocess
import sys
from datetime import datetime
from pathlib import Path
from zoneinfo import ZoneInfo

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException

from cli import ROOT, TOOL, RESULT_ROOT, config, target_settings, validate_target
from collector import CheckedCalibration, PoseMartix, atomic_json, stamp, stamp_ns
from diagnostics import nearest_joint

# Keep the frozen collector, CLI, experiment order and evaluator intact. Only this
# opt-in entry point depends on the local research package and the original images.
STUDY = ROOT / 'outputs/piperl_goal_20261216'
LOCK_SHA = '3465ec508adbac93743cf37653bf91d2cffddd847b12ec9cad6cf05f0743d28e'
SCORER = STUDY / 'src/field.py'
TRAIN = '20261214_182620_929847'
DEG = np.pi / 180


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def offline_check(mode, folder=None):
    # Run the original file-only CLI separately. The ROS process never imports
    # candidate models, adjusts joint angles or sends poses to the controller.
    command = [sys.executable, '-B', str(SCORER), mode]
    if folder is not None:
        command.append(folder.name)
    result = subprocess.run(command, stdin=subprocess.DEVNULL,
                            stdout=subprocess.DEVNULL if mode == 'plan' else None)
    if result.returncode:
        if mode == 'plan':
            raise ValueError('验证方案或离线评分环境异常，未开始采样。')
        raise ValueError(f'检查未通过，停止采样并保留会话 {folder}。请核对上方信息，勿删除或替换样本。')


def read_plan():
    if not SCORER.is_file() or not (STUDY / 'field_lock.json').is_file():
        raise ValueError(f'未找到本轮验证所需的离线方案和评分程序，请检查 {STUDY}。')
    raw = (STUDY / 'field_lock.json').read_bytes()
    if hashlib.sha256(raw).hexdigest() != LOCK_SHA:
        raise ValueError('锁定方案与 2026-12-16 版本不符。')
    offline_check('plan')
    return json.loads(raw)


def settings():
    cfg = config()
    kind, marker, _ = target_settings(cfg)
    validate_target(cfg, kind)
    frame = f"{cfg['camera_name']}_color_optical_frame"
    meta = dict(cfg, marker_pose_topic=marker, camera_frame=frame, mode='eye_in_hand',
                transform=f"{cfg['end_frame']}_T_{frame}", capture_schema_version=2,
                convention='p_end = R_end_camera @ p_camera + t_end_camera; meters; quaternion xyzw',
                ros_domain_id=os.environ.get('ROS_DOMAIN_ID'),
                dependencies=json.loads((TOOL / 'config/dependencies.json').read_text()))
    old = json.loads((RESULT_ROOT / TRAIN / 'session.json').read_text())
    for key in ('target', 'chessboard', 'camera_frame', 'marker_pose_topic', 'base_frame',
                'end_frame', 'transform', 'convention', 'capture_schema_version', 'capture'):
        if meta[key] != old[key]:
            raise ValueError(f'{key} 与原实验不同，请先核对配置。')
    # Compute the same eight source digests as calibrate, and explicitly record
    # the extra interface and analysis code in a separate provenance entry.
    meta['tool_sources_sha256'] = {name: sha(TOOL / name) for name in (
        'cli.py', 'collector.py', 'chessboard.py', 'quality.py', 'feedback.py',
        'diagnostics.py', 'config/config.yaml', 'config/aruco_camera_info.patch')}
    meta['validate21'] = dict(lock_sha256=LOCK_SHA, guide_sha256=sha(Path(__file__)),
                              session_sh_sha256=sha(TOOL / 'session.sh'), field_sha256=sha(SCORER))
    return meta


def instruction(plan, index):
    order = plan['order']
    label = order[index]
    if index == len(order) - 1:
        purpose = '回到起点，检查漂移'
    elif label in order[:index]:
        purpose = '反向返回'
    else:
        purpose = '参考' if label in plan['references'] else '检验'
    angles = '  '.join(map(str, plan['raw_readout_design_deg'][label]))
    return f'[{index + 1:02d}/{len(order)}] {label}（{purpose}）  J1–J6 原始读数（°）  {angles}'


class GuidedSampler(CheckedCalibration):
    def __init__(self, output, meta, plan):
        super().__init__(output, meta['camera_frame'],
                         capture_config={**meta['capture'], 'base_frame': meta['base_frame']},
                         camera_topic=f'/{meta["camera_namespace"]}/{meta["camera_name"]}/color')
        self.plan = plan

    def _sample_candidate(self, marker, requested_at, now):
        # The parent writes the PNG before returning. Reject a wrong point here
        # so a retry cannot leave an orphan image or count as a saved sample.
        if stamp(marker) >= requested_at + self.capture['duration_s']:
            label = self.plan['order'][len(self.accepted_samples)]
            joint = nearest_joint(self.joints, stamp_ns(marker),
                                  self.agx_arm_topic.rsplit('/', 1)[0] + '/joint_states')
            if joint is None:
                raise ValueError('等待与本帧曝光相差不超过 20 ms 的六轴反馈。')
            q = np.array(joint['radians'])
            target = np.array(self.plan['raw_readout_design_deg'][label]) * DEG
            limit = self.plan['gates']['q_deg']
            gap = np.abs(q - target) / DEG
            axis = int(np.argmax(gap))
            if gap[axis] > limit:
                raise RuntimeError(f'{label} 位置不符，J{axis+1} 实测 {q[axis]/DEG:.3f}°，'
                                   f'偏差 {gap[axis]:.3f}° 超过 ±{limit:g}°。')
        return super()._sample_candidate(marker, requested_at, now)

    def collect(self):
        order = self.plan['order']
        while rclpy.ok() and len(self.accepted_samples) < len(order):
            index = len(self.accepted_samples)
            label = order[index]
            print('\n' + instruction(self.plan, index), flush=True)
            command = input('停稳约 2 秒并确认整板可见  [回车] 记录  [c 回车] 退出 > ').strip()
            if command.lower() == 'c':
                print(f'已保留 {index} 组，未完成整轮，不评分。')
                return
            if command:
                print('仅支持空回车采样或 c 退出。组名自动填写。')
                continue
            try:
                marker, robot = self.subscribe_message()
            except (RuntimeError, ValueError) as exc:
                print(f'{label} 未采入，仍在当前项。{exc}', flush=True)
                continue
            self.agx_arm_poses.append(PoseMartix(robot.pose, True, self.mode))
            self.marker_poses.append(PoseMartix(marker.pose, False, self.mode))
            self._pending_sample['repeat_group'] = label
            self.accepted_samples.append(self._pending_sample)
            self.used_frame_stamps.add(stamp_ns(marker))
            self._write_samples()
            count = len(self.accepted_samples)
            print(f'已保存 {count}/{len(order)}  {label}', flush=True)
            # Eligibility checks and scoring happen only after the atomic save.
            # Never retry, delete, or replace a saved observation on failure.
            if count in (1, len(self.plan['references']), len(order)):
                mode = 'score' if count == len(order) else 'pilot'
                print('正在按冻结方案评分…' if mode == 'score' else '正在检查后续取景…', flush=True)
                offline_check(mode, self.output)
                if mode == 'score':
                    print('评分报告', self.output / 'analysis/goal_20261216_blind/final.md')
                    return


def start(meta, plan):
    if not sys.stdin.isatty():
        raise ValueError('请在交互终端运行，每个点均需人工回车确认。')
    output = RESULT_ROOT / datetime.now(ZoneInfo('Asia/Shanghai')).strftime('%Y%m%d_%H%M%S_%f')
    output.mkdir(parents=True)
    print('新会话', output, flush=True)
    atomic_json(output / 'session.json', meta)
    rclpy.init(args=['--ros-args', '-p', 'mode:=eye_in_hand', '-p', 'min_num:=21',
                     '-p', f'marker_topic:={meta["marker_pose_topic"]}',
                     '-p', f'agx_arm_topic:={meta["robot_pose_topic"]}',
                     '-p', f'result_save_path:={output}'])
    node = None
    try:
        node = GuidedSampler(output, meta, plan)
        node._write_samples()
        node.configure_feedback(meta['robot_pose_topic'])
        if node.agx_arm_topic != '/piper_servo/feedback/tcp_pose':
            raise ValueError('此验证要求原手柄反馈 /piper_servo/feedback/tcp_pose。')
        node.collect()
    except (KeyboardInterrupt, EOFError, ExternalShutdownException):
        print('已退出，已保存的记录保留。')
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


def main():
    parser = argparse.ArgumentParser(prog='run.sh validate21', description=__doc__,
                                     epilog='validate21 --offline-test 可运行离线回归。')
    parser.add_argument('--check', action='store_true', help='仅核对本地方案和配置，列出顺序，不启动 ROS 或创建会话')
    args = parser.parse_args()
    try:
        plan = read_plan()
        meta = settings()
        print('2026-12-16 锁定方案，先按现场操作单核对安全、零 TCP 和预览。全程手动移动。')
        if args.check:
            for i in range(len(plan['order'])):
                print(instruction(plan, i))
            return
        start(meta, plan)
    except (ValueError, OSError, RuntimeError, KeyError) as exc:
        parser.exit(2, f'验证停止。{exc}\n')


if __name__ == '__main__':
    main()
