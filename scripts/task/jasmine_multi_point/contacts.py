"""Optional, session-local contact policy for flexible experimental buds."""

from contextlib import contextmanager
from copy import deepcopy
from moveit_msgs.msg import AllowedCollisionEntry
from moveit_msgs.srv import ApplyPlanningScene
from scripts.task.common.planning_scene import snapshot_request

CONNECTOR = 'terminal_connector_link'
PREFIX = 'jasmine_multi_point/bud_'


def entries(matrix):
    names = matrix.entry_names
    if (
        len(set(names)) != len(names)
        or len(matrix.entry_values) != len(names)
        or any(len(row.enabled) != len(names) for row in matrix.entry_values)
        or matrix.default_entry_names
        or matrix.default_entry_values
    ):
        raise RuntimeError('实验花苞模式要求标准碰撞矩阵，拒绝改写未知默认规则')
    result = {
        (a, b): bool(value)
        for a, row in zip(names, matrix.entry_values)
        for b, value in zip(names, row.enabled)
    }
    if any(result[b, a] != v for (a, b), v in result.items()):
        raise RuntimeError('碰撞矩阵不对称')
    return result


def allow_buds(original, count):
    entries(original)
    m = deepcopy(original)
    if CONNECTOR not in m.entry_names or count < 1:
        raise RuntimeError('缺少末端连接件或本轮花苞')
    index = m.entry_names.index(CONNECTOR)
    for i in range(1, count + 1):
        name = PREFIX + str(i)
        if name in m.entry_names:
            raise RuntimeError('已有花苞碰撞规则，拒绝复用')
        row = [False] * len(m.entry_names)
        row[index] = True
        for existing, allowed in zip(m.entry_values, row):
            existing.enabled.append(allowed)
        m.entry_names.append(name)
        m.entry_values.append(AllowedCollisionEntry(enabled=[*row, False]))
    return m


@contextmanager
def contact_policy(c, log, config, count, enabled, sim):
    if not enabled:
        yield
        return
    c.tick(True)
    if not sim and (not c.task_gate_closed or c.batch_authorized or not c.hold_origin):
        raise RuntimeError('仅在未授权且控制门关闭的观察位配置花苞接触')
    scene = c.scene.apply(config)
    ids = [PREFIX + str(i + 1) for i in range(count)]
    if sorted(obj.id for obj in scene.world.collision_objects if obj.id.startswith(PREFIX)) != sorted(ids):
        raise RuntimeError('本轮花苞碰撞体不匹配')
    original = scene.allowed_collision_matrix
    modified = allow_buds(original, count)

    def apply(matrix):
        request = ApplyPlanningScene.Request()
        request.scene.is_diff = request.scene.robot_state.is_diff = True
        request.scene.allowed_collision_matrix = matrix
        if not c.call(c.scene.setter, request, timeout=3).success:
            raise RuntimeError('MoveIt 拒绝设置碰撞矩阵')

    def current():
        # A cancelled recognition window must not prevent cleanup of the owned scene.
        return entries(c.call(c.scene.getter, snapshot_request(), timeout=3).scene.allowed_collision_matrix)

    try:
        apply(modified)
        verified = c.scene.get()
        if entries(verified.allowed_collision_matrix) != entries(modified):
            raise RuntimeError('花苞接触规则核验失败')
        log.event('soft_buds', link=CONNECTOR, objects=ids)
        yield c.scene_fingerprint(verified)
    finally:
        # The task owns this move_group. Never write back over an external change.
        if c.node.context.ok():
            active = current()
            if active == entries(modified):
                apply(original)
                if current() != entries(original):
                    raise RuntimeError('恢复原碰撞矩阵失败')
                log.event('soft_buds_restored')
            elif active != entries(original):
                log.event('soft_buds_restore_skipped', reason='external_change')
