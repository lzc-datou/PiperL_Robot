"""Official MultiPointTask with a reviewed out-and-back pair for each bud."""

from copy import deepcopy

from moveit_msgs.msg import MoveItErrorCodes as Codes
from sensor_msgs.msg import JointState

from scripts.task.common.moveit_client import MoveItClient, PlanningError
from scripts.task.common.planning_scene import fingerprint
from scripts.task.common.run_logger import RunLog
from scripts.task.common.schema import validate_config
from scripts.task.multi_point.task import MultiPointTask

from .camera.configuration import transport
from .targets import HOLD_SECONDS

SKIPPABLE = {
    Codes.FAILURE,  # OMPL may report this when it cannot sample a valid goal.
    Codes.PLANNING_FAILED,
    Codes.TIMED_OUT,
    Codes.GOAL_IN_COLLISION,
    Codes.GOAL_VIOLATES_PATH_CONSTRAINTS,
    Codes.GOAL_CONSTRAINTS_VIOLATED,
    Codes.GOAL_STATE_INVALID,
    Codes.NO_IK_SOLUTION,
}


class UnplannedPair(RuntimeError):
    """An outbound or return goal failed while the arm was still at O."""


def settings_for_arm():
    from scripts.task.common.schema import DEFAULTS

    return dict(
        DEFAULTS,
        effector_type='d405_connector',
        position_tolerance_m=0.0015,
        orientation_tolerance_rad=0.008,
        joint_tolerance_rad=0.003,
        start_tolerance_rad=0.003,
        hold_seconds=0.25,
        planning_attempts=2,
    )


def config(points):
    return validate_config(dict(version=1, settings=settings_for_arm(), points=points))


def joint(name, q):
    return dict(type='joint', name=name, joints_rad=list(map(float, q)))


class VisitClient(MoveItClient):
    return_guard = None
    scene_fingerprint = staticmethod(fingerprint)

    def publish_plan(self, start, trajectories):
        # RViz only. Never modify the reviewed trajectories sent to MoveIt.
        if trajectories and len(trajectories) % 2 == 0:
            trajectories = [deepcopy(path) for path in trajectories]
            for outgoing in trajectories[::2]:
                points = outgoing.joint_trajectory.points
                pause = deepcopy(points[-1])
                pause.time_from_start.sec += int(HOLD_SECONDS)
                points.append(pause)
        super().publish_plan(start, trajectories)

    def hold(self, target, seconds, point=None):
        super().hold(target, seconds, point)
        if self.return_guard is not None:
            if point is None or point['type'] != 'pose' or seconds != HOLD_SECONDS:
                raise RuntimeError('往返顺序或保持时间异常')
            self.before_send, self.return_guard = self.return_guard, None


class MockClient(VisitClient):
    def __init__(self, settings):
        transport('sim')
        super().__init__(settings)
        self.node.create_subscription(JointState, '/joint_states', self.feedback.joint_callback, 20)

    def tick(self, health=False):
        super().tick(False)
        if health:
            self.current()
            if (
                self.node.count_publishers('/feedback/joint_states')
                or self.node.count_publishers('/joint_states') != 1
            ):
                raise RuntimeError('isolated mock feedback required')


def segment(client, log, scene, point, execute):
    """Single-segment baseline and launch probe only."""
    task_config = config([point])
    client.begin_round()
    task = MultiPointTask(client, task_config, scene, RunLog(log.directory / 'preview'))
    task.run()
    if execute:
        run = MultiPointTask(client, task_config, scene, RunLog(log.directory / 'execution'), execute=True)
        run.run(task.reviewed_plan)


def plan_pair(client, log, scene, point, back, outbound_guard):
    """Review both paths at O. Failure to plan the return prevents departure."""
    task_config = config([point, back])
    client.begin_round()
    plan = MultiPointTask(
        client,
        task_config,
        scene,
        RunLog(log.directory / 'preview'),
        scene_fingerprint=client.scene_fingerprint,
    )
    plan.publish_preview = False
    try:
        plan.run()
    except RuntimeError as exc:
        # Only skip a goal before either leg was authorized. Execution, service,
        # scene, feedback and start-state faults always stop the visit.
        failure = exc.__cause__
        if not isinstance(failure, PlanningError) or failure.details['code'] not in SKIPPABLE:
            raise
        outbound_guard()
        client.check_state(client.current().q)
        raise UnplannedPair(str(exc)) from exc
    return plan.reviewed_plan


def execute_pair(client, log, scene, reviewed, outbound_guard, return_guard):
    """Only replay the two pre-approved trajectories. Never plan after approval."""
    client.begin_round()
    task_config = reviewed['config']

    def guarded(guard, segment):
        def verify():
            if client.scene_fingerprint(client.scene.get()) != segment['scene'] or list(client.model()) != [
                client.urdf,
                client.srdf,
            ]:
                raise ValueError('场景或模型变化')
            guard()

        return verify

    outbound, returning = reviewed['segments']
    client.before_send = guarded(outbound_guard, outbound)
    client.return_guard = guarded(return_guard, returning)
    try:
        run = MultiPointTask(
            client,
            task_config,
            scene,
            RunLog(log.directory / 'execution'),
            execute=True,
            scene_fingerprint=client.scene_fingerprint,
        )
        run.run(reviewed)
    finally:
        client.before_send = client.return_guard = None
