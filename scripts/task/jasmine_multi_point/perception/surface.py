"""D405 measured surface points. A surface alone never estimates the flower axis."""

from dataclasses import dataclass

import numpy as np

from scripts.tools.jasmine_edge_kit.runtime.run_vision import ious

from .depth import region_points

# The model's mature corolla is at most 22 mm long. Allow box padding,
# but reject large leaf patches even when their depth is stable.
MAX_BOX_SPAN_M = 0.024


@dataclass(frozen=True)
class Surface:
    serial: int
    surface: np.ndarray
    track: int


def measure(box, depth, optics):
    """Reproject native D405 depth into a central ellipse of the colour detection."""
    x, y, right, bottom = box
    w, h = right - x, bottom - y
    if min(x, y, 640 - right, 480 - bottom) < 3:
        raise ValueError('clipped')
    if min(w, h) < 6:
        raise ValueError('small_box')
    center = np.array([(x + right) / 2, (y + bottom) / 2])
    points, uv, _ = region_points(x, y, w, h, depth, optics)
    distance = np.linalg.norm((uv - center) / [w, h], axis=1)
    central = distance <= 0.30
    n = central.sum()
    if n < max(12, 0.55 * np.pi * 0.30**2 * w * h):
        raise ValueError('sparse_depth')
    z = points[:, 2]
    median = np.median(z[central])
    # Reject backgrounds, gaps and two depth layers rather than averaging them.
    if np.mean(np.abs(z[central] - median) > 0.009) > 0.15:
        raise ValueError('mixed_depth')
    central &= np.abs(z - median) <= 0.005
    if central.sum() < 0.70 * n or not np.any(central & (distance <= 0.12)):
        raise ValueError('unstable_depth')
    # At an oblique viewing angle the centre pixel often hits a side wall.
    # Select an actual sample near the median of the front patch in tool Z.
    # An isolated short return cannot define the patch.
    idx = np.flatnonzero(central)
    work = points[idx] @ optics.work_T_color[:3, :3].T
    axial = work[:, 2]
    front = axial <= np.quantile(axial, 0.15) + 0.0003
    if front.sum() < 3:
        raise ValueError('sparse_front')
    center = np.median(work[front], axis=0)
    cost = np.linalg.norm(work - center, axis=1) + 0.0005 * distance[idx]
    best = idx[np.argmin(np.where(front, cost, np.inf))]
    return points[best], uv[best], int(central.sum())


def locate(depth, optics, response, pose=None):
    """Report a result per mature detection, even if tracking is not yet established."""
    if depth.shape != (480, 640) or depth.dtype != np.uint16:
        raise ValueError('rgbd_format')
    tracks = response['tracks']
    boxes = [t['box_xyxy'] for t in tracks]
    detections = [d for d in response['detections'] if d['confidence'] >= 0.25]
    rows = []
    for det in detections:
        if det['class_id'] != 0 or det['class_name'] != 'bud_mature':
            continue
        box = det['box_xyxy']
        row = dict(box=box, confidence=det['confidence'], reason='', track=None)
        rows.append(row)
        try:
            if sum(ious(box, [d['box_xyxy'] for d in detections]) >= 0.42) != 1:
                raise ValueError('overlap')
            hit = np.flatnonzero(ious(box, boxes) >= 0.42)
            if len(hit) > 1:
                raise ValueError('ambiguous_track')
            if len(hit) == 1:
                tr = tracks[hit[0]]
                if tr['class_id'] != 0 or tr['class_name'] != 'bud_mature' or tr['confidence'] < 0.25:
                    raise ValueError('wrong_track')
                row['track'] = tr['track_id']
            point, pixel, n = measure(box, depth, optics)
            work = optics.work_T_color @ np.r_[point, 1.0]
            row.update(pixel=pixel.tolist(), camera_m=point.tolist(), work_m=work[:3].tolist(), support=n)
            if pose is not None:
                row['base_m'] = (pose @ work)[:3].tolist()
            x, y, right, bottom = box
            fx, fy = optics.color.matrix[0, 0], optics.color.matrix[1, 1]
            span = max((right - x) / fx, (bottom - y) / fy) * point[2]
            row['span_mm'] = float(span * 1000)
            if span > MAX_BOX_SPAN_M:
                raise ValueError('oversized_box')
            if row['track'] is None:
                row['reason'] = 'no_track'
        except ValueError as exc:
            row['reason'] = str(exc)
    ids = [r['track'] for r in rows if r['track'] is not None]
    for row in rows:
        if row['track'] is not None and ids.count(row['track']) > 1:
            row['reason'] = 'ambiguous_track'
    return rows


def guide(optics):
    """Sleeve centreline reference, independent of target eligibility."""
    t = optics.color_T_work
    camera = t[:3, 3] + 0.150 * t[:3, 2]
    if camera[2] <= 0:
        return None
    return np.rint(optics.color.project(camera[None, :])[0]).astype(np.int32)
