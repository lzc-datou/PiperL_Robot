"""Single-owner visit order and prefetched plans. This module never moves the arm."""
from dataclasses import dataclass
from itertools import pairwise, permutations

import numpy as np

from .perception import Board, angle_deg


@dataclass(frozen=True, eq=False)
class PlanRequest:
    handoff: int
    scene: str
    kind: str
    start_q: np.ndarray
    goal_q: np.ndarray | None = None
    board: Board | None = None
    board_revision: int = 0
    ik_seed: np.ndarray | None = None

    @property
    def key(self):
        return self.kind, self.board.id if self.board is not None else None


@dataclass(frozen=True, eq=False)
class Segment:
    request: PlanRequest
    goal_q: np.ndarray
    trajectory: object
    duration: float
    validated_at: float
    approach_pose: np.ndarray | None = None


class VisitOrder:
    """Index one plan per destination at the next known, stopped handoff."""
    def __init__(self, config, record, estimate_joints, travel_time):
        self.config = config
        self.record = record
        self.estimate_joints = estimate_joints
        self.travel_time = travel_time
        self.handoff = 0
        self.scene = ''
        self.anchor_q = None
        self.request = None
        self.observations = {}
        self.sources = {}
        self.candidates = {}
        self.goals = {}
        self.versions = {}
        self.approach_joints = {}
        self.finished = {}
        self.unconfirmed = set()
        self.current = None
        self.ready = {}
        self.unreachable = {}
        self.route = None
        self.last_route = None

    def anchor(self, q, scene):
        self.handoff += 1
        self.scene = scene
        self.anchor_q = q.copy()
        self.request = None
        self.ready.clear()
        self.unreachable.clear()
        self.route = None

    def invalidate(self):
        self.handoff += 1
        self.anchor_q = None
        self.request = None
        self.ready.clear()
        self.unreachable.clear()
        self.route = None

    def observe(self, updates, unconfirmed=(), source='local'):
        self.unconfirmed.update(set(unconfirmed)-self.observations.keys())
        for marker_id, observed in updates.items():
            # A confirmed close-range estimate is authoritative for this fixed board.
            if source == 'global' and self.sources.get(marker_id) == 'local':
                continue
            previous_source = self.sources.get(marker_id)
            self.observations[marker_id] = observed
            self.sources[marker_id] = source
            self.unconfirmed.discard(marker_id)
            if marker_id == self.current or marker_id in self.finished:
                continue
            goal = self.goals.get(marker_id)
            if (goal is not None and np.linalg.norm(observed.center-goal.center) <= .007
                    and angle_deg(observed.normal, goal.normal) <= 4.):
                self.candidates.pop(marker_id, None)
                continue
            if goal is not None and previous_source == source:
                samples = self.candidates.setdefault(marker_id, [])
                if samples and (observed.stamp-samples[0].stamp > self.config['confirm_max_span_s']
                        or np.linalg.norm(observed.center-samples[0].center) > .007
                        or angle_deg(observed.normal, samples[0].normal) > 4.):
                    samples.clear()
                if not samples or observed.stamp > samples[-1].stamp:
                    samples.append(observed)
                if len(samples) < self.config['confirm_min_frames']:
                    continue
            self.candidates.pop(marker_id, None)
            self.update_goal(observed, source, 'updated' if goal is not None else 'queued')

    def update_goal(self, board, source, event):
        marker_id = board.id
        self.goals[marker_id] = board
        self.versions[marker_id] = self.versions.get(marker_id, 0)+1
        self.approach_joints.pop(marker_id, None)
        self.ready.pop(('visit', marker_id), None)
        self.unreachable.pop(('visit', marker_id), None)
        self.route = None
        self.record(event, board_id=marker_id, source=source, exposure_s=board.stamp,
                    revision=self.versions[marker_id])

    def pending(self):
        return [marker_id for marker_id in self.goals
                if marker_id != self.current and marker_id not in self.finished]

    def missing(self):
        return [marker_id for marker_id in self.config['ids']
                if marker_id != self.current and marker_id not in self.finished and marker_id not in self.goals]

    def ranked(self):
        if self.anchor_q is None:
            return ()
        if self.route is None:
            pending = [marker for marker in self.pending() if ('visit', marker) not in self.unreachable]
            poses = {None: self.anchor_q}
            for marker in pending:
                q = self.approach_joints.get(marker)
                poses[marker] = self.estimate_joints(self.anchor_q, self.goals[marker]) if q is None else q
            self.route = min(permutations(pending), key=lambda order: sum(
                self.travel_time(poses[start], poses[goal]) for start, goal in pairwise((None, *order))))
            snapshot = self.handoff, self.route
            if snapshot != self.last_route:
                self.record('route', handoff=self.handoff, board_ids=list(self.route))
                self.last_route = snapshot
        return self.route

    def next_request(self, observation_q, now):
        if self.anchor_q is None or not self.scene or self.request is not None:
            return None
        choices = [(('visit', marker_id), self.goals[marker_id]) for marker_id in self.ranked()]
        if self.missing() and np.max(np.abs(self.anchor_q-observation_q)) > .005:
            choices.append((('return', None), None))
        for key, board in choices:
            if key in self.ready and now-self.ready[key].validated_at > 24.:
                del self.ready[key]
            if key in self.ready or key in self.unreachable:
                continue
            self.request = PlanRequest(self.handoff, self.scene, key[0], self.anchor_q.copy(),
                observation_q.copy() if board is None else None, board, self.versions.get(key[1], 0),
                self.approach_joints.get(key[1]))
            self.record('planning', board_id=key[1], kind=key[0], handoff=self.handoff)
            return self.request
        return None

    def applicable(self, request):
        return (request.handoff == self.handoff and request.scene == self.scene
                and (request.board is None or (
                    request.board.id in self.pending()
                    and self.versions[request.board.id] == request.board_revision)))

    def complete(self, request, segment, reason=''):
        if self.request is not request:
            return
        self.request = None
        if not self.applicable(request):
            self.record('discarded', board_id=request.key[1], kind=request.kind, handoff=request.handoff)
            return
        if segment is not None:
            self.ready[request.key] = segment
            if request.board is not None:
                self.approach_joints[request.board.id] = segment.goal_q.copy()
        else:
            self.unreachable[request.key] = reason
        self.route = None
        self.record('plan_ready' if segment is not None else 'plan_failed',
                    board_id=request.key[1], kind=request.kind, handoff=request.handoff,
                    duration_s=None if segment is None else segment.duration, reason=reason)

    def select(self, actual, scene, now):
        """Read ready results once. A pending Future cannot block this decision."""
        ranked = [('visit', k) for k in self.ranked()]
        for key in ranked + [('return', None)]:
            segment = self.ready.get(key)
            if segment is None:
                continue
            request = segment.request
            if (scene == request.scene and self.applicable(request)
                    and now-segment.validated_at <= 24.
                    and np.max(np.abs(actual-request.start_q)) <= .005):
                return segment
        return None

    def lock(self, segment, scene):
        self.current = segment.request.key[1]
        self.record('selected', board_id=self.current, kind=segment.request.kind, handoff=self.handoff)
        self.anchor(segment.goal_q, scene)

    def finish_board(self, result):
        self.finished[self.current] = result
        self.current = None
        self.route = None

    def retry_board(self, board):
        self.current = None
        self.observations[board.id] = board
        self.sources[board.id] = 'local'
        self.update_goal(board, 'local', 'reapproach')

    def finish_unreachable(self):
        for marker in self.pending():
            reason = self.unreachable.get(('visit', marker))
            if reason is not None:
                self.finished[marker] = dict(status='failed', reason=reason)
        self.route = None
