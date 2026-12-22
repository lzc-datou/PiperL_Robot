"""Isolated integration probe: replay a stale exposure inside P4's arrival check."""

import json
import os
import time
from types import SimpleNamespace
from unittest.mock import Mock, patch

from scripts.task.jasmine_multi_point import live, run
from scripts.task.jasmine_multi_point.motion import MockClient


def main():
    run.transport('sim')
    log = run.RunLog(run.ROOT / 'outputs/tasks/jasmine_multi_point')
    print(log.directory, flush=True)
    os.environ['ROS_LOG_DIR'] = str(log.directory / 'ros')
    args = SimpleNamespace(
        count=4,
        dense=True,
        wide=False,
        soft_buds=True,
        empty_first=False,
        replay=None,
        preview=False,
        baseline=False,
        rviz=False,
    )
    stable_pose = MockClient.stable_pose

    def probe(client, point, endpoint):
        if point['name'] != 'P4':
            return stable_pose(client, point, endpoint)
        # Only synthesize the camera callbacks and their clock. Keep MoveIt,
        # mock feedback, FK, arrival, dwell and return on the normal path.
        stub = Mock(batch_authorized=True, hold_origin=False, task_gate_closed=False)
        stub.node.get_publishers_info_by_topic.return_value = [
            SimpleNamespace(node_namespace='/', node_name='agx_arm_ctrl_single_node', endpoint_gid=b'sim')
        ]
        settings = dict(limits=dict(max_age_s=0.23), snapshot={})
        with patch.object(live, 'Source', return_value=SimpleNamespace(blocked=False)):
            camera = live.Live(stub, settings, None, log)
        camera.searching = False
        tick = client.tick
        ages = iter([0.2434, 0.2736])

        def monitored_tick(health=False):
            tick(health)
            if health:
                age = next(ages, 0.035)
                frame = SimpleNamespace(exposure_s=100.0 - age, serial=4 if age > 0.23 else 5)
                camera.arrived(None, None, (frame, frame), None)
                camera.monitor()

        log.event('sim_inject_age', point='P4', age_ms=243.4)
        with patch.object(client, 'tick', monitored_tick), patch.object(
            live, 'time', SimpleNamespace(time=lambda: 100.0, monotonic=time.monotonic)
        ):
            return stable_pose(client, point, endpoint)

    with patch.object(MockClient, 'stable_pose', probe):
        run.simulate(args, log)
    result = json.loads((log.directory / 'summary.json').read_text())
    warnings = [e['age_ms'] for e in log.events if e['state'] == 'rgbd_age_warning']
    recovery = [e['age_ms'] for e in log.events if e['state'] == 'rgbd_age_recovered']
    if warnings != [243.4] or recovery != [35.0]:
        raise AssertionError((warnings, recovery))
    if not result['success'] or [r['name'] for r in result['results'] if r['returned']] != [
        'P1',
        'P2',
        'P3',
        'P4',
    ]:
        raise AssertionError(result)
    log.event('sim_locked_age_passed', returned=4)


if __name__ == '__main__':
    main()
