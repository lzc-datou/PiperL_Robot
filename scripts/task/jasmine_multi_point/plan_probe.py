"""Offline launch regression. Isolated ROS graph, no driver, no ExecuteTrajectory goals."""

import os
import signal
import time
from pathlib import Path

from sensor_msgs.msg import JointState

from scripts.task.common.moveit_client import MoveItClient
from scripts.task.common.run_logger import RunLog
from scripts.task.common.runtime import Runtime
from scripts.task.common.schema import JOINTS

from .camera.configuration import transport
from .motion import config, joint, segment
from .paths import ROOT
from .startup import aligned, require_idle_graph, wait_ready


def probe(execute):
    transport('sim')
    q = [0.075, 1.3, -1.5, 0.1, 0.8, -0.07]
    log = RunLog(ROOT / 'outputs/tasks/jasmine_multi_point')
    log.write('observation.yaml', dict(initial_positions=dict(zip(JOINTS, q))))
    client = MoveItClient(config([joint('O', q)])['settings'])
    rt = Runtime(client, ROOT, log.directory)
    outputs = []
    proc = None
    try:
        rt.acquire()
        time.sleep(1)
        require_idle_graph(rt)
        pub = client.node.create_publisher(JointState, '/feedback/joint_states', 10)

        def feedback():
            msg = JointState(name=JOINTS, position=q)
            msg.header.stamp = client.node.get_clock().now().to_msg()
            pub.publish(msg)

        client.node.create_timer(0.01, feedback)
        client.node.create_subscription(
            JointState,
            '/control/joint_states',
            lambda m: outputs.append([m.position[m.name.index(j)] for j in JOINTS]),
            20,
        )
        mode = 'execute' if execute else 'preview'
        proc = rt.spawn(
            'planning',
            [
                'env',
                'PYTHONPATH=' + str(ROOT) + os.pathsep + os.environ.get('PYTHONPATH', ''),
                'JASMINE_OBSERVATION_FILE=' + str(log.directory / 'observation.yaml'),
                'JASMINE_PLANNING_MODE=' + mode,
                'ros2',
                'launch',
                str(Path(__file__).with_name('feedback.launch.py')),
            ],
        )
        wait_ready(
            client, proc, lambda: client.planning.service_is_ready() and (not execute or len(outputs) > 20)
        )
        client.connect_model()
        segment(client, log, dict(enabled=False, objects=[]), joint('test', [0.1, *q[1:]]), False)
        for row in outputs:
            aligned(row, q, 1e-8)
        assert bool(outputs) == execute
        if execute:
            aligned(client.command_feedback.get(0.5).q, q, 1e-8)
        print(
            mode,
            len(outputs),
            outputs[:1],
            [p.node_name for p in client.node.get_publishers_info_by_topic('/control/joint_states')],
            flush=True,
        )
        log.write('probe.json', dict(mode=mode, count=len(outputs), first=outputs[:1], q=q))
    finally:
        if proc and proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            proc.wait(timeout=10)
        rt.close()
        client.close()


if __name__ == '__main__':
    probe(True)
    probe(False)
