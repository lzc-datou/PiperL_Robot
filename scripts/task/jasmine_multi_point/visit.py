"""Ranked approach poses and stationary observations, no visual servo loop."""

import json
from contextlib import nullcontext

import numpy as np
from rosidl_runtime_py.convert import message_to_ordereddict

from scripts.piperl.robot_model import d405_front_tcp
from scripts.task.servo_tracking.core import RobotModel

from .approach import Approaches, choose_pair, waypoint
from .camera.configuration import verify_mount
from .contacts import contact_policy
from .motion import UnplannedPair, config, execute_pair, joint, plan_pair
from .perception.capture import MIN_OBSERVATIONS, Bud, Unconfirmed, capture, memory_worker
from .perception.surface import Surface
from .startup import aligned
from .targets import ENDPOINT_MM, FRONT_EXTENT, HOLD_SECONDS, PADDING, envelope


def errors(view, work, origin=None):
    offset = work[:3, :3].T @ (view.surface - work[:3, 3])
    normal = (work if origin is None else origin)[:3, 2]
    cosine = float(normal @ work[:3, 2])
    if cosine <= 0:
        raise ValueError('筒口方向与观察位不一致')
    distance = (normal @ (view.surface - work[:3, 3]) - FRONT_EXTENT) / cosine
    return dict(
        lateral_mm=float(np.linalg.norm(offset[:2]) * 1000),
        gap_mm=float(offset[2] * 1000),
        envelope_gap_mm=float(distance * 1000),
    )


def check(result):
    # Only simulation has a ground-truth tip. Never infer it from a surface.
    if not (
        result['lateral_mm'] <= 3
        and abs(result['gap_mm'] - ENDPOINT_MM) <= 3
        and result.get('tip_gap_mm', result.get('envelope_gap_mm', 0)) > PADDING * 1000
    ):
        raise ValueError(f'未通过 {ENDPOINT_MM} mm 锁定点到位检查 {result}')


def select_targets(observed, origin, work_T_tcp):
    """Keep image IDs even when a neighbour cannot be approached."""
    queue, skipped = [], {}
    for index, bud in enumerate(observed, 1):
        name = f'P{index}'
        try:
            point = waypoint(name, bud.view, origin, work_T_tcp)
        except ValueError as exc:
            skipped[name] = str(exc)
            continue
        queue.append((bud, point))
    return queue, skipped


def wait_for_targets(c, source, log, q, origin, work_T_tcp, attempt_limit=None, finish=None):
    attempts = 0
    while True:
        c.tick(True)
        aligned(c.current().q, q, c.settings['start_tolerance_rad'])
        attempts += 1
        try:
            observed = capture(source, log, 'O')
            queue, skipped = select_targets(observed, origin, work_T_tcp)
        except Unconfirmed as exc:
            observed, queue, skipped = [], [], {'window': str(exc)}
        c.tick(True)
        aligned(c.current().q, q, c.settings['start_tolerance_rad'])
        log.write(
            'selection.json',
            dict(
                attempts=attempts,
                observed=len(observed),
                queued=[p['name'] for _, p in queue],
                skipped=skipped,
            ),
        )
        if queue and (finish is None or finish()):
            print('本轮访问', [p['name'] for _, p in queue], '跳过', skipped, flush=True)
            return observed, queue
        if attempt_limit is not None or attempts == 1 or attempts % 10 == 0:
            log.event('waiting_for_buds', attempt=attempts, skipped=skipped)
            print('保持观察位，等待有效花苞。Ctrl+C 退出。', skipped, flush=True)
        if attempt_limit is not None and attempts >= attempt_limit:
            raise ValueError('仿真未发现目标')


def visit(args, c, scene, log, live=None, *, confirm_batch=None):
    sim = live is None
    work_model = RobotModel(c.urdf, tip='link6')
    from scripts.task.visual_servo.geometry import tcp_transform

    tool = tcp_transform(d405_front_tcp() if sim else live['tcp_offset'])

    def work(q):
        return work_model.transforms(np.asarray(q))[0] @ tool

    q = c.stable().q if sim else c.observation
    origin = work(q)
    tcp = RobotModel(c.urdf)
    work_T_tcp = np.linalg.solve(origin, tcp.transforms(np.asarray(q))[0])
    replay = args.replay if sim else None
    if replay:
        from .frames import simulated_camera

        settings = json.loads((replay / 'site.json').read_text())
        recorded = json.loads((replay / 'origin.json').read_text())
        if not args.preview or not np.allclose(recorded['base_T_work'], origin, atol=1e-5):
            raise ValueError('模拟起点与记录观察位不一致')
        simulated_camera(c, settings, log)
        source = None
    elif sim:
        from .simulation.fixture import Fixture

        verify_mount(c.urdf, tcp, [0.0] * 6)
        source = Fixture(
            origin,
            lambda: work(c.current().q),
            args.count,
            args.empty_first,
            wide=args.wide,
            dense=args.dense,
        )
        from .frames import simulated_camera

        simulated_camera(
            c,
            dict(
                tcp_offset=d405_front_tcp(),
                tcp_camera=source.optics.work_T_color,
                snapshot=dict(color_T_depth=source.optics.color_T_depth),
                limits=dict(camera_frame=source.optics.frame),
            ),
            log,
        )
    else:
        from .live import Live

        source = Live(c, live, work, log)
    log.write('origin.json', dict(q=q, base_T_work=origin.tolist(), work_T_tcp=work_T_tcp.tolist()))
    with nullcontext() if replay else memory_worker() as channel:
        if replay:
            rows = json.loads((replay / 'O.json').read_text())
            observed = [
                Bud(Surface(i, np.array(row['surface']), row['track']), np.asarray(row['pixel']))
                for i, row in enumerate(rows)
            ]
            if not observed or any(
                b.view.surface.shape != (3,) or not np.isfinite(b.view.surface).all() for b in observed
            ):
                raise ValueError('缺少有效表面位置')
            queue, _ = select_targets(observed, origin, work_T_tcp)
            log.write('O.json', rows)
        else:
            source.channel = channel
            observed, queue = wait_for_targets(
                c,
                source,
                log,
                q,
                origin,
                work_T_tcp,
                None if not sim else 6,
                None if sim else source.finish_search,
            )
            if sim and len(queue) != args.count:
                raise ValueError(f'仿真场景 {args.count} 颗，实际确认 {len(queue)} 颗')

    if any(obj['id'].startswith('bud_') for obj in scene['objects']):
        raise ValueError('bud_ 前缀保留给自动定位目标')
    scene['objects'].extend(envelope(i, b.view, origin) for i, b in enumerate(observed, 1))
    c.scene.prefix = 'jasmine_multi_point/'
    execute = not args.preview if sim else args.execute
    search = Approaches(c, log, observed, origin, work_T_tcp, q, tcp)
    log.write('policy.json', dict(soft_buds=args.soft_buds, count=len(observed)))
    with contact_policy(c, log, scene, len(observed), args.soft_buds, sim) as baseline:
        if not execute:
            from .preview import preview

            preview(c, log, scene, observed, queue, q, origin, sim, search=search, baseline=baseline)
            return
        run_locked(
            c,
            log,
            scene,
            queue,
            q,
            work,
            source,
            sim,
            observed=observed,
            confirm_batch=confirm_batch,
            search=search,
            baseline=baseline,
        )


def run_locked(
    c, log, scene, queue, q, work, source, sim, *, observed, confirm_batch=None, search=None, baseline=None
):
    """Plan the complete batch at O, authorize once, execute only its stored pairs."""
    from .preview import markers

    if any(len(set(b.exposures)) < MIN_OBSERVATIONS for b, _ in queue):
        raise RuntimeError('执行需要本轮多帧融合，禁止单帧或回放坐标直接授权运动')
    if not sim and not callable(confirm_batch):
        raise RuntimeError('缺少整批授权入口')

    def at_origin():
        c.tick(True)
        aligned(c.current().q, q, c.settings['start_tolerance_rad'])

    at_origin()
    origin = work(q)
    plans, skipped = [], {}
    if baseline is None:
        baseline = c.scene_fingerprint(c.scene.apply(scene))
    for bud, point in queue:
        name = point['name']
        back = joint('O' + name[1:], q)
        at_origin()
        if c.scene_fingerprint(c.scene.get()) != baseline:
            raise RuntimeError('规划场景发生变化，整批作废')
        try:

            def trial(goal):
                at_origin()
                if c.scene_fingerprint(c.scene.get()) != baseline:
                    raise RuntimeError('姿态筛选期间场景发生变化')
                return plan_pair(c, log, scene, goal, back, at_origin)

            reviewed = choose_pair(search, bud, point, trial)
        except UnplannedPair as exc:
            if sim:
                raise
            skipped[name] = str(exc)
            log.event('skipped_at_origin', point=name, reason=str(exc))
            continue
        if any(seg['scene'] != baseline for seg in reviewed['segments']):
            raise RuntimeError('往返规划期间场景变化，整批作废')
        aligned(reviewed['initial'], q, c.settings['start_tolerance_rad'])
        aligned(reviewed['segments'][1]['endpoint'], q, c.settings['start_tolerance_rad'])
        plans.append((bud, name, back['name'], reviewed))

    names = [name for _, name, _, _ in plans]
    candidates = [p['name'] for _, p in queue]
    excluded = [f'P{i}' for i in range(1, len(observed) + 1) if f'P{i}' not in candidates]
    log.write(
        'batch.json',
        dict(
            planned=names,
            skipped=skipped,
            excluded=excluded,
            endpoint_mm=ENDPOINT_MM,
            hold_seconds=HOLD_SECONDS,
            segments=2 * len(plans),
        ),
    )
    print('整批往返', names, '初筛排除', excluded, '规划跳过', skipped, flush=True)
    if not plans:
        raise RuntimeError('没有可往返的点位，机械臂未出发，请检查规划日志')
    trajectories = [leg['trajectory'] for *_, plan in plans for leg in plan['segments']]
    points = [p for *_, plan in plans for p in plan['points']]
    log.write('targets.yaml', config(points))
    c.target_message = markers(
        observed, origin, names, set(skipped).union(excluded), search.chosen if search else {}
    )
    c.targets.publish(c.target_message)
    c.publish_plan(q, trajectories)
    log.write('batch_trajectory.json', message_to_ordereddict(c.preview_message))
    at_origin()
    if c.scene_fingerprint(c.scene.get()) != baseline:
        raise RuntimeError('审核前规划场景发生变化，整批作废')
    if not sim:
        confirm_batch(tuple(names))
        at_origin()
        log.event('batch_confirmed', planned=names, segments=len(trajectories))

    results = []
    for bud, name, back_name, reviewed in plans:
        result = dict(name=name, reference='locked_O_fk', hold_seconds=HOLD_SECONDS, returned=False)

        def before_return():
            c.tick(True)
            actual = work(c.current().q)
            result['measured'] = errors(bud.view, actual, origin)
            if sim:
                result['truth'] = source.score(actual, bud.view)
            log.event('arrival', **result)
            check(result['measured'])
            if sim:
                check(result['truth'])

        at_origin()
        execute_pair(c, log, scene, reviewed, at_origin, before_return)
        if 'measured' not in result:
            raise RuntimeError('缺少回程前到位检查')
        c.stable(q)
        at_origin()
        result['returned'] = True
        results.append(result)
        log.event('returned', point=back_name, q=c.current().q)
    if sim and len({r['truth']['truth_id'] for r in results}) != len(plans):
        raise ValueError('重复访问')
    log.write(
        'summary.json',
        dict(
            mode='sim' if sim else 'real',
            results=results,
            skipped=skipped,
            success=bool(results) and not skipped,
            endpoint_mm=ENDPOINT_MM,
            hold_seconds=HOLD_SECONDS,
            localization='initial_only',
        ),
    )
