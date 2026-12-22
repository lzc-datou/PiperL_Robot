"""Isolated RViz integration check, only on the driver-free marker simulator."""
import argparse
import json
from datetime import datetime
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from scripts.task.servo_tracking.ideal_marker import run
from scripts.task.servo_tracking.marker_view import MarkerView, Feedback, pose_message
from scripts.task.common.servo.task_priority import normal_error


class Trial(MarkerView):
    large_drag = False

    def configure(self):
        super().configure()
        self.publisher = self.node.create_publisher(Feedback, 'target/feedback', 8)
        self.start_pose = self.pose.copy()
        self.index = 0
        self.changes = []

    def wait(self, t):
        if self.paused:
            raise AssertionError(self.detail)
        super().wait(t)
        if t > 4.:
            raise InterruptedError
        if t < .35+.04*self.index:
            return
        i = self.index
        self.index += 1
        if i not in range(14) and i not in range(39, 53):
            return
        tilt = i >= 39
        k = i-39 if tilt else i
        msg = Feedback()
        msg.marker_name = 'tcp_target'
        msg.client_id = 'isolated_marker_trial'
        msg.header.frame_id = 'base_link'
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.event_type = Feedback.MOUSE_DOWN if k == 0 else Feedback.MOUSE_UP if k == 13 else Feedback.POSE_UPDATE
        msg.control_name = 'rotate_x' if tilt else 'move_y'
        pose = self.start_pose.copy()
        pose[1] += .080*min(1, k) if self.large_drag else .001*min(12, k)
        if tilt:
            pose[3:] = (Rotation.from_quat(pose[3:])*Rotation.from_rotvec([.005*min(k, 12), 0., 0.])).as_quat()
        msg.pose = pose_message(pose)
        self.publisher.publish(msg)

    def update(self, frame):
        super().update(frame)
        self.changes.append(frame[1])

    def verify(self):
        expected = self.start_pose.copy()
        expected[1] += .080 if self.large_drag else .012
        expected[3:] = (Rotation.from_quat(expected[3:])*Rotation.from_rotvec([.06, 0., 0.])).as_quat()
        actual = self.fk(self.latest[1])
        error = np.linalg.norm(expected[:3]-actual[:3])*1000.
        normal = np.rad2deg(np.linalg.norm(normal_error(expected, actual)))
        result = dict(large_drag=self.large_drag, frames=self.shown, solved=self.solved, final_mm=error, final_deg=normal,
                      stationary=bool(np.ptp(self.changes[-40:], axis=0).max() == 0.))
        print(self.output, result, flush=True)
        (self.output/'result.json').write_text(json.dumps(result, indent=2))
        np.testing.assert_allclose(self.latest[2], expected, atol=1e-8)
        assert result['stationary'] and error < 1. and normal < 2. and self.solved >= 10


def main():
    out = Path('outputs/tasks/servo_tracking/ideal_200hz')/datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    out.mkdir(parents=True)
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--large-drag', action='store_true', help='首个拖动样本沿 Y 移动 80 mm，验证自由滚转')
    view = Trial()
    view.large_drag = parser.parse_args().large_drag
    try:
        run(out, view)
    except InterruptedError:
        view.verify()
    finally:
        view.close()


if __name__ == '__main__':
    main()
