"""Plan independent out-and-back pairs without calling the execution interface."""

from pathlib import Path
import numpy as np
import yaml
from geometry_msgs.msg import Point
from moveit_msgs.msg import MoveItErrorCodes as Codes
from visualization_msgs.msg import Marker, MarkerArray
from rosidl_runtime_py.convert import message_to_ordereddict
from scripts.task.common.moveit_client import PlanningError
from .motion import config, joint, SKIPPABLE, UnplannedPair
from .approach import choose_pair
from .startup import aligned
from .targets import mouth, ENDPOINT_MM, GAP, HOLD_SECONDS

GREEN = (0.15, 0.95, 0.44)
RED = (1.0, 0.27, 0.16)
AMBER = (1.0, 0.76, 0.13)
BLUE = (0.12, 0.78, 1.0)


def configure_display(display):
    # Keep MoveIt and the display plugins active while collapsing the manual controls.
    layout = Path(__file__).with_name('config') / 'left_dock.yaml'
    display.setdefault('Window Geometry', {}).update(yaml.safe_load(layout.read_text()))
    manager = display['Visualization Manager']
    for item in manager['Displays'][0]['Displays']:
        if item['Class'] == 'moveit_rviz_plugin/MotionPlanning':
            item.setdefault('Scene Geometry', {})['Scene Alpha'] = 0.20
            item['Planning Request'].update({'Query Goal State': False, 'Query Start State': False})
        if item['Class'] == 'rviz_default_plugins/MarkerArray':
            item['Name'] = 'Jasmine | buds, sleeve and standoff poses'
    manager['Views']['Current'].update({'Distance': 1.15, 'Focal Point': {'X': 0.21, 'Y': 0.21, 'Z': 0.32}})


def markers(observed, origin, accepted, skipped, chosen=None):
    array = MarkerArray()
    array.markers.append(Marker(action=Marker.DELETEALL))

    def point(p):
        return Point(x=float(p[0]), y=float(p[1]), z=float(p[2]))

    def add(ns, idx, kind, xyz, color, scale):
        m = Marker(ns=ns, id=idx, type=kind, action=Marker.ADD)
        m.header.frame_id = 'base_link'
        m.pose.orientation.w = 1.0
        m.pose.position = point(xyz)
        m.scale.x, m.scale.y, m.scale.z = scale
        m.color.r, m.color.g, m.color.b = color
        m.color.a = 1.0
        array.markers.append(m)
        return m

    def arrow(ns, i, p, delta, color, width=0.002):
        m = add(ns, i, Marker.ARROW, p, color, (width, width * 2.3, width * 3.5))
        m.points = [point([0, 0, 0]), point(delta)]

    def label(i, p, text, color):
        m = add('jasmine/labels', i, Marker.TEXT_VIEW_FACING, p, color, (0.0, 0.0, 0.012))
        m.text = text

    z = origin[:3, 2]
    o = origin[:3, 3]
    arrow('jasmine/sleeve', 0, o, z * GAP, BLUE, 0.0015)
    label(0, o + [0, 0, 0.018], 'O  +Z', BLUE)
    for i, bud in enumerate(observed, 1):
        name = f'P{i}'
        color = GREEN if name in accepted else RED if name in skipped else AMBER
        surface = bud.view.surface
        orientation = (chosen or {}).get(name, origin)
        target = mouth(bud.view, orientation)
        add('jasmine/buds', i, Marker.SPHERE, surface, color, (0.008,) * 3)
        label(i, surface + [0, 0, 0.030 + 0.012 * (i % 2)], name + (' x' if name in skipped else ''), color)
        add('jasmine/mouth', i, Marker.SPHERE, target, color, (0.007,) * 3)
        arrow('jasmine/aim', i, target, orientation[:3, 2] * GAP, color, 0.0012)
        for k, ink in enumerate(((1.0, 0.16, 0.16), (0.18, 1.0, 0.2), (0.15, 0.4, 1.0))):
            arrow('jasmine/axes', i * 3 + k, target, orientation[:3, k] * 0.021, ink, 0.0018)
    return array


def preview(c, log, scene, observed, queue, q, origin, sim, *, search=None, baseline=None):
    if getattr(c, 'allow_execution', False):
        raise RuntimeError('禁止在执行通道使用扩大范围预览')
    chosen = search.chosen if search else {}
    attempts = []
    skipped = {}
    accepted = []
    trajectories = []
    targets = []
    c.scene.prefix = 'jasmine_multi_point/'

    def draw():
        c.target_message = markers(observed, origin, accepted, skipped, chosen)
        c.targets.publish(c.target_message)

    draw()
    if baseline is None:
        baseline = c.scene_fingerprint(c.scene.apply(scene))

    def check():
        c.tick(True)
        aligned(c.current().q, q, c.settings['start_tolerance_rad'])
        if c.scene_fingerprint(c.scene.get()) != baseline:
            raise RuntimeError('规划场景发生变化，预览作废')

    check()
    c.check_state(q)
    for bud, goal in queue:
        name = goal['name']
        back = joint('O' + name[1:], q)
        attempt = dict(
            name=name,
            work_mm=((origin[:3, :3].T @ (bud.view.surface - origin[:3, 3])) * 1000).tolist(),
            mouth_travel_mm=float(np.linalg.norm(mouth(bud.view, origin) - origin[:3, 3]) * 1000),
            hold_seconds=HOLD_SECONDS,
            segments=[],
        )
        attempts.append(attempt)

        def trial(candidate):
            pair = config([candidate, back])['points']
            start = q
            legs = []
            attempt['segments'] = []
            for point in pair:
                check()
                try:
                    trajectory, end, seconds = c.plan(point, start, publish=False)
                except PlanningError as exc:
                    if exc.details['code'] not in SKIPPABLE:
                        raise
                    if exc.details['code'] == Codes.FAILURE:
                        check()
                        c.check_state(start)
                    attempt['failure'] = dict(point=point['name'], **exc.details)
                    raise UnplannedPair(f"{point['name']}: {exc}") from exc
                c.check_state(end)
                legs.append(trajectory)
                attempt['segments'].append(dict(point=point['name'], start=start, end=end, seconds=seconds))
                start = end
            aligned(start, q, c.settings['joint_tolerance_rad'])
            return legs, pair

        try:
            legs, pair = choose_pair(search, bud, goal, trial)
        except UnplannedPair as exc:
            skipped[name] = str(exc)
            attempt.setdefault('failure', dict(message=str(exc)))
        else:
            attempt.pop('failure', None)
            attempt['mouth_travel_mm'] = float(
                np.linalg.norm(mouth(bud.view, chosen.get(name, origin)) - origin[:3, 3]) * 1000
            )
            accepted.append(name)
            trajectories.extend(legs)
            targets.extend(pair)
        draw()
        print('预览', name, skipped.get(name, '往返规划通过'), flush=True)
    check()
    if trajectories:
        log.write('targets.yaml', config(targets))
        c.publish_plan(q, trajectories)
        log.write('preview_trajectory.json', message_to_ordereddict(c.preview_message))
    log.write(
        'preview_selection.json',
        dict(candidates=[goal['name'] for _, goal in queue], planned=accepted, skipped=skipped),
    )
    log.write('markers.json', message_to_ordereddict(c.target_message))
    log.write('preview_plans.json', attempts)
    log.write(
        'summary.json',
        dict(
            mode='preview',
            motion=False,
            endpoint_mm=ENDPOINT_MM,
            hold_seconds=HOLD_SECONDS,
            success=bool(accepted),
            count=len(accepted),
            observed=len(observed),
            accepted=accepted,
            skipped=skipped,
            segments=len(trajectories),
        ),
    )
    print('规划通过', accepted, '跳过', skipped, flush=True)
    if not sim:
        input('仅预览，绿=往返通过，红=跳过，蓝=筒口轴线。回车关闭。')
    elif not accepted:
        raise RuntimeError('仿真没有可预览的往返轨迹')
