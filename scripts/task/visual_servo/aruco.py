"""Single-dictionary square observations and identity selection for visual Servo."""
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
from copy import copy
import time

import numpy as np

from scripts.task.common.aruco import Board, aruco_dictionary, corner_detector, refine_square_normal, square_corners
from scripts.task.common.board_depth import fit_native
from .geometry import CameraTarget
from .pnp import SquarePnP, color_search, recover_id

FRAME_TOPIC = '/piper_servo/vision/aruco_frame'
PNP_TOPIC = '/piper_servo/vision/aruco_pnp_frame'
CURRENT_TOPIC = '/piper_servo/sim/current_aruco_frame'
PREVIEW_TOPIC = '/piper_servo/vision/preview'
SIM_DICTIONARY = 'DICT_5X5_1000'
AUTO_ID = -1
CONFIRM_FRAMES = 3
PNP_MIN_SIDE_PX = 36.
_ALONG = np.linspace(.06, .94, 96)
_OFFSETS = np.arange(-3., 3.1, .5)
_MIDPOINTS = .5*(_OFFSETS[1:]+_OFFSETS[:-1])


def frame_topic(cfg):
    return {'rgb_pnp': PNP_TOPIC, 'sim_current': CURRENT_TOPIC}.get(cfg.get('pose_source'), FRAME_TOPIC)


def aruco_settings(config, sim=False):
    options = config.get('aruco', {})
    allowed = {'dictionary', 'marker_size_m', 'marker_sizes_m', 'max_reprojection_px'}
    if not isinstance(options, dict) or options.keys() - allowed:
        raise ValueError('aruco 配置字段无效')
    name = options.get('dictionary')
    if name is None and sim:
        name = SIM_DICTIONARY
    count = len(aruco_dictionary(name).bytesList) if name is not None else 0
    size = options.get('marker_size_m', .060)
    sizes = options.get('marker_sizes_m', {})
    if (not isinstance(sizes, dict) or any(type(i) is not int or i < 0 or (count and i >= count) for i in sizes)
            or any(type(x) not in (int, float) or not np.isfinite(x) or x <= 0.
                   for x in [*sizes.values(), *([] if size is None else [size])])):
        raise ValueError('ArUco 边长或板号无效')
    return name, count, size, sizes


def camera_target(marker, *, pnp=False):
    center = np.asarray(marker.center)
    if pnp:
        points = np.asarray(marker.corners).reshape(4, 3)
        normal = np.asarray(marker.normal)
        if (not 0 <= marker.reprojection_px <= 1. or center.shape != (3,) or normal.shape != (3,)
                or not .07 <= center[2] <= .50 or not np.isfinite(points).all()
                or not normal @ center < -.12*np.linalg.norm(center)
                or abs(np.linalg.norm(normal)-1.) > 1e-5):
            raise ValueError('PnP 残差、深度或法向无效')
        x = (points[1]-points[0])/.060
        y = (points[0]-points[3])/.060
        if (abs(x @ x-1.) > 1e-4 or abs(y @ y-1.) > 1e-4 or abs(x @ y) > 1e-4
                or np.linalg.norm(np.cross(x, y)-normal) > 1e-4
                or np.linalg.norm(points[0]+points[2]-2.*center) > 1e-5
                or np.linalg.norm(points[1]+points[3]-2.*center) > 1e-5):
            raise ValueError('PnP 中心、四角和法向不符合 60 mm 单码')
    if np.all(np.asarray(marker.normal) == 0.):
        corners = np.asarray(marker.corners).reshape(4, 3)
        return CameraTarget(center, corners=corners if np.all(corners[:, 2] > 0.) else None)
    direction = -np.asarray(marker.normal)  # Outward print normal points toward the camera.
    corners = np.asarray(marker.corners).reshape(4, 3)
    if (center[2] <= 0. or np.any(corners[:, 2] <= 0.) or center @ direction <= 0.):
        raise ValueError('ArUco 码位姿方向或深度无效')
    return CameraTarget(center, direction, corners=corners,
                        reprojection_px=marker.reprojection_px if pnp else None)


def refine_border(gray, pixels, *, camera=None, diagnostics=None, adaptive=False, second=False):
    """Fit outer edges. PnP requires a complete fit, depth retains its fallback."""
    import cv2

    orig = np.asarray(pixels, dtype=float).reshape(4, 2)
    edges = np.roll(orig, -1, axis=0)-orig
    lengths = np.linalg.norm(edges, axis=1)
    # The ORIGINAL dictionary has five bits and a black cell on either side.
    # At 36 px the projected cell pitch is about 5 px, enough for a 3 px
    # inward sample. Do not switch to biased raw corners as the board recedes.
    rejected = pixels if camera is None else None
    if diagnostics is not None:
        diagnostics.update(reason='border_geometry', min_side_px=float(lengths.min()))
    minimum = 60. if camera is None else PNP_MIN_SIDE_PX
    if (lengths.min() < minimum or gray.ndim != 2 or np.min(orig) < 4. or
            np.min(np.array(gray.shape[::-1])-orig) < 5.):
        return rejected
    # ArUco returns clockwise corners in image coordinates. Sample contrast
    # from the white background into the printed border, excluding corners.
    inward = np.column_stack((-edges[:, 1], edges[:, 0]))/lengths[:, None]
    along, offsets = _ALONG, _OFFSETS
    base = orig[:, None, :]+edges[:, None, :]*along[None, :, None]
    strips = base[:, :, None, :]+inward[:, None, None, :]*offsets[None, None, :, None]
    samples = cv2.remap(gray, strips.reshape(-1, len(offsets), 2).astype(np.float32),
                        None, cv2.INTER_LINEAR).reshape(4, -1, len(offsets)).astype(float)
    contrast = samples[:, :, 0]-samples[:, :, -1]
    weight = np.maximum(0., -np.diff(samples, axis=2))
    shift = (weight @ _MIDPOINTS)/np.maximum(1., weight.sum(axis=2))
    min_side = lengths.min()
    broad = np.zeros(4, dtype=bool)
    if adaptive and min_side >= 72.:
        # A long exposure clips the gradient centroid in a ±3 px strip. Only
        # expand broad edges, staying inside the first black module.
        broad = np.median(weight.max(axis=2)/np.maximum(contrast, 1.), axis=1) < .15
        broad |= np.median(contrast, axis=1) < 65.
        half = min(16, int(.095*min_side))
        if broad.any() and np.min(orig) > half and np.min(np.array(gray.shape[::-1])-orig) > half+1:
            wide = np.arange(-half, half+.1, .5)
            strips = (base[broad, :, None, :]+
                      inward[broad, None, None, :]*wide[None, None, :, None])
            profile = cv2.remap(gray, strips.reshape(-1, len(wide), 2).astype(np.float32),
                                None, cv2.INTER_LINEAR).reshape(-1, len(along), len(wide)).astype(float)
            # A symmetric motion kernel preserves the half-intensity crossing.
            white = profile[:, :, :3].mean(axis=2)
            black = profile[:, :, -3:].mean(axis=2)
            contrast[broad] = white-black
            level = .5*(white+black)
            above = profile[:, :, :-1]-level[:, :, None]
            below = level[:, :, None]-profile[:, :, 1:]
            crossing = (above >= 0.) & (below > 0.)
            loc = wide[:-1]+.5*above/np.maximum(1., above+below)
            shift[broad] = np.where(crossing, loc, 0.).sum(axis=2)
            contrast[broad] *= crossing.sum(axis=2) == 1
            if diagnostics is not None:
                diagnostics['wide_edges'] = np.flatnonzero(broad).tolist()
    median = np.median(shift, axis=1)
    good = (contrast > 60.) & (abs(shift-median[:, None]) < .95)
    if adaptive and broad.any():
        # A moving corner can skew the initial line. Score support around a
        # robust sloped line instead of assuming an identical offset throughout.
        run = len(along)//2
        slope = np.median(shift[:, run:]-shift[:, :run], axis=1)/(along[run]-along[0])
        fit = median[:, None]+slope[:, None]*(along-.5)
        improved = (contrast > 60.) & (abs(shift-fit) < .95)
        use = (abs(slope) < 8.) & (improved.sum(axis=1) > good.sum(axis=1))
        good[use] = improved[use]
    support = good.sum(axis=1)
    if diagnostics is not None:
        diagnostics.update(reason='border_support', support=(support/len(along)).tolist(),
                           contrast=np.median(contrast, axis=1).tolist())
    if support.min() < .80*len(along):
        return rejected
    if diagnostics is not None:
        diagnostics['reason'] = 'border_fit'
    w = good/support[:, None]
    center = w @ along
    dx = along-center[:, None]
    undistort = camera is not None and np.any(camera.distortion)
    if undistort:
        # A straight print edge curves on the sensor. Only undistort the
        # measured contrast samples, then fit and intersect lines in ray space.
        edge_pixels = base+inward[:, None, :]*shift[:, :, None]
        rays = camera.rays(edge_pixels)[:, :2].reshape(edge_pixels.shape)
        start = (w[:, :, None]*rays).sum(axis=1)
        line = ((w*dx)[:, :, None]*rays).sum(axis=1)
        lengths = np.linalg.norm(line, axis=1)
        if not np.isfinite(rays).all() or np.min(lengths) < 1e-9:
            return rejected
    else:
        slope = (w*dx*shift).sum(axis=1)/(w*dx**2).sum(axis=1)
        start = orig+inward*((w*shift).sum(axis=1)-slope*center)[:, None]
        line = edges+inward*slope[:, None]
    normals = np.column_stack((-line[:, 1], line[:, 0]))/lengths[:, None]
    rhs = (normals*start).sum(axis=1)
    # Four independent 2x2 intersections, with the same conditioning gate.
    a, b = normals.T
    c, d, prev = np.roll(a, 1), np.roll(b, 1), np.roll(rhs, 1)
    det = a*d-b*c
    if np.min(abs(det)) < .25:
        return rejected
    fitted = np.column_stack(((rhs*d-b*prev)/det, (a*prev-c*rhs)/det))
    if undistort:
        # solvePnP and its residual check both take raw, distorted pixels.
        fitted = camera.project(np.c_[fitted, np.ones(4)])
    correction = np.linalg.norm(fitted-orig, axis=1)
    if diagnostics is not None:
        diagnostics['correction_px'] = correction.tolist()
    if np.all(correction < 2.):
        return fitted
    if (adaptive and not second and broad.any() and np.max(correction) < min(8., .075*min_side)
            and np.median(contrast, axis=1).min() >= 85.):
        # Re-centre the sampling strips, then require a converged second
        # fit on the same exposure rather than accepting large shifts.
        check = {}
        stable = refine_border(gray, fitted, camera=camera, diagnostics=check, adaptive=True, second=True)
        if diagnostics is not None:
            diagnostics['refit'] = check
        if stable is not None and np.linalg.norm(stable-fitted, axis=1).max() < 1.:
            return stable
    return rejected


def short_exposure(exposure_us):
    # Longer integration smears moving edges. Avoid paying for a speculative
    # second pass when integrating for more than half a 30 Hz frame.
    return type(exposure_us) in (int, float) and 0 < exposure_us <= 1.e6/60.


class SquareDetector:
    def __init__(self, options, *, refine_normal=False, fit_edges=False, pnp_solver=None, max_rms_px=1.,
                 frontend='full', verify_clutter=False, predict_roi=False):
        self.fit_edges = fit_edges
        self.verify_clutter = verify_clutter
        self.pnp = SquarePnP(pnp_solver, max_rms_px) if pnp_solver else None
        if refine_normal:
            raise ValueError("纯深度任务要求 aruco_refine_normal 为 false")
        name, _, self.size, self.sizes = options
        self.frontend = frontend
        self.diagnostics = {}
        self.last_image = None
        legacy = self.pnp and frontend == 'legacy'
        dictionary = aruco_dictionary(name)
        self.read = (color_search if legacy else corner_detector)(dictionary)
        self.retry = color_search(dictionary, fallback=False) if self.pnp and frontend == 'full' else None
        self.older_pixels = None
        self.roi_read = corner_detector(dictionary) if predict_roi and self.retry and fit_edges else None
        self.pool = ThreadPoolExecutor(1, thread_name_prefix='aruco-full') if self.roi_read else None

    def close(self):
        if self.pool is not None:
            self.pool.shutdown()

    def reset(self):
        self.older_pixels = self.last_image = None
        self.pnp.reset()

    def _roi(self, image, camera, stamp, locked):
        if self.pool is None or locked is None or self.last_image is None:
            return None
        last, lens, gray, key, uv = self.last_image
        dt = stamp-last
        if key != locked or lens is not camera or gray.shape != image.shape or not 0 < dt <= .10:
            return None
        span = np.ptp(uv, axis=0).max()
        predicted = uv
        if self.older_pixels is not None:
            t, old = self.older_pixels
            if 0 < last-t <= .10 and .5 <= dt/(last-t) <= 1.5:
                predicted = uv+np.clip((uv-old)*(dt/(last-t)), -.5*span, .5*span)
        pad = max(20., .30*span)
        lo = np.maximum(0, np.floor(predicted.min(0)-pad).astype(int))
        hi = np.minimum(image.shape[::-1], np.ceil(predicted.max(0)+pad).astype(int))
        if (hi <= lo).any() or np.prod(hi-lo) > .45*image.size:
            return None
        return (*lo.tolist(), *hi.tolist())

    def _native(self, image, screen=False):
        import cv2
        start = time.perf_counter_ns()
        hits = self.read(cv2.GaussianBlur(image, (5, 5), 1.1) if screen else image)
        return hits, (time.perf_counter_ns()-start)*1e-6

    def _predict(self, image, locked, roi, diag):
        # Speculate only on the current exposure. The independent full-resolution
        # decoder still decides uniqueness, including duplicates outside the ROI.
        x, y, right, bottom = roi
        start = time.perf_counter_ns()
        hits = self.roi_read(image[y:bottom, x:right])
        diag['roi'] = roi
        diag['stages_ms']['roi'] = (time.perf_counter_ns()-start)*1e-6
        if len(hits) != 1 or hits[0][0] != locked:
            return None
        return hits[0][1]+np.float32([x, y])

    def _locked_candidate(self, image, camera, stamp, locked, large, diag):
        """Only suppress disjoint non-target quads that fail the print border check."""
        import cv2

        prior = self.pnp.previous
        if (not self.verify_clutter or not self.fit_edges or locked is None or
                not 2 <= len(large) <= 3 or diag['raw_ids'].count(locked) != 1 or
                prior is None or self.pnp.camera is not camera or prior.id != locked or
                not 0. < stamp-prior.stamp <= .10):
            return None
        target = next((uv for key, uv in large if key == locked), None)
        if target is None:
            return None
        rejected = []
        for key, uv in large:
            if key == locked:
                continue
            overlap, _ = cv2.intersectConvexConvex(target.astype('float32'), uv.astype('float32'))
            if overlap != 0.:
                diag['clutter_conflict'] = dict(id=key, reason='overlap')
                return None
            check = {}
            if refine_border(image, uv, camera=camera, diagnostics=check, adaptive=True) is not None:
                diag['clutter_conflict'] = dict(id=key, reason='second_border')
                return None
            rejected.append(dict(id=key, reason=check['reason']))
        diag['rejected_clutter'] = rejected
        return locked, target

    def detect(self, image, camera, stamp, depth=None, depth_camera=None, extrinsic=None, *, locked=None, allow_roi=True):
        import cv2

        start = time.perf_counter_ns()
        stages = {}
        diag = self.diagnostics = dict(reason='no_id', search='native' if self.frontend != 'legacy' else 'half',
                                       stages_ms=stages)
        last = self.last_image
        roi = self._roi(image, camera, stamp, locked) if allow_roi else None
        if roi is not None:
            try:
                pixels = self._predict(image, locked, roi, diag)
            except cv2.error:
                pixels = None
            if pixels is not None:
                # OpenCV serializes nested parallel loops. Finish the small crop
                # before the full-image pass and overlap only fitting and IPPE.
                future = self.pool.submit(self._native, image, True)
                trial = copy(self)
                trial.pnp = copy(self.pnp)
                trial.diagnostics = dict(reason='no_id', search='roi', stages_ms={})
                try:
                    result = trial._measure(image, camera, stamp, [(locked, pixels)], None, None, None, None)
                except cv2.error:
                    result = None
                finally:
                    quads, stages['screen'] = future.result()
                stages['parallel'] = (time.perf_counter_ns()-start)*1e-6
                if (result and locked in result[1] and len(quads) == 1 and quads[0][0] == locked
                        and np.max(np.abs(quads[0][1]-pixels)) <= 2.):
                    self.pnp, self.last_image = trial.pnp, trial.last_image
                    self.older_pixels = last[0], last[4]
                    stages.update(trial.diagnostics.pop('stages_ms'))
                    diag.update(trial.diagnostics)
                    return result
                for key, value in trial.diagnostics['stages_ms'].items():
                    stages['trial_'+key] = value
            diag['roi_fallback'] = True
        quads, stages['native'] = self._native(image)
        self.older_pixels = None
        original = None
        accepted = {}
        if self.pnp:
            if self.frontend != 'legacy' and len(quads) > 1:
                # A long, narrow false detection can clear the perimeter threshold
                # but cannot pass refine_border. Only disambiguate for a unique lock.
                ids = [k for k, _ in quads]
                sides = []
                for _, uv in quads:
                    points = np.asarray(uv, dtype=float)
                    sides.append(float(np.linalg.norm(np.roll(points, -1, axis=0)-points, axis=1).min()))
                diag.update(raw_ids=ids, raw_min_side_px=sides)
                if not np.isfinite(sides).all():
                    diag.pop('raw_min_side_px')
                    large = []
                elif self.fit_edges and locked in ids:
                    large = [q for q, side in zip(quads, sides) if side >= PNP_MIN_SIDE_PX]
                else:
                    large = [(k, uv) for k, uv in quads
                             if cv2.arcLength(uv.astype('float32'), True) >= 4*PNP_MIN_SIDE_PX]
                if (len(large) == 1 and ids.count(large[0][0]) == 1
                        and (locked not in ids or large[0][0] == locked)):
                    diag['undersized_ids'] = [k for k, _ in quads if k != large[0][0]]
                    quads = large
                elif (selected := self._locked_candidate(image, camera, stamp, locked, large, diag)) is not None:
                    original, quads = quads, [selected]
            last, self.last_image = self.last_image, None
            if not quads and self.frontend == 'full':
                retry_start = time.perf_counter_ns()
                quads = recover_id(image, self.read, last, stamp, camera)
                if quads:
                    diag['search'] = 'flow_decode'
                elif image.shape[1] >= 640:
                    quads = self.retry(image)
                    diag['search'] = 'multiscale_retry'
                stages['retry'] = (time.perf_counter_ns()-retry_start)*1e-6
            if len(quads) != 1:
                if quads:
                    diag['reason'] = 'multiple_ids'
                self.pnp.reset()
                return quads, accepted
        result = self._measure(image, camera, stamp, quads, original, depth, depth_camera, extrinsic)
        if (last is not None and self.last_image is not None and last[1] is camera
                and last[3] == locked == self.last_image[3] and 0 < stamp-last[0] <= .10):
            self.older_pixels = last[0], last[4]
        return result

    def _measure(self, image, camera, stamp, quads, original, depth, depth_camera, extrinsic):
        import cv2
        diag = self.diagnostics
        accepted = {}
        fallback = False
        if self.fit_edges and self.pnp:
            key, corners = quads[0]
            start = time.perf_counter_ns()
            fitted = refine_border(image, corners, camera=camera, diagnostics=diag,
                                   adaptive=self.frontend == 'full')
            diag['stages_ms']['border'] = (time.perf_counter_ns()-start)*1e-6
            if fitted is None:
                # Never replace an out-of-view, tiny or geometrically invalid quad.
                prior = self.pnp.previous
                fallback = (self.frontend in ('full', 'subpixel', 'temporal')
                            and diag['reason'] == 'border_support' and diag['min_side_px'] >= 48.
                            and min(diag['support']) >= .60 and min(diag['contrast']) >= 60.
                            and prior is not None and self.pnp.camera is camera and key == prior.id
                            and 0 < stamp-prior.stamp <= .10)
                if not fallback or original is not None:
                    self.pnp.reset()
                    return (original if original is not None else quads), accepted
            else:
                quads = [(key, fitted)]
            diag['corners'] = 'subpixel' if fallback else 'edges'
        elif self.fit_edges:
            quads = [(key, refine_border(image, corners)) for key, corners in quads]
        counts = Counter(i for i, _ in quads)
        for marker_id, pixels in quads:
            area = abs(cv2.contourArea(pixels.astype('float32')))
            if counts[marker_id] != 1 or area < 64.:
                if self.pnp:
                    diag['reason'] = 'geometry'
                    self.pnp.reset()
                continue
            try:
                if self.pnp:
                    size = self.sizes.get(marker_id, self.size)
                    if not size:
                        diag['reason'] = 'missing_size'
                        self.pnp.reset()
                        continue
                    if self.frontend not in ('full', 'temporal'):
                        self.pnp.older = None
                    prior = self.pnp.previous
                    start = time.perf_counter_ns()
                    try:
                        board = self.pnp.measure(marker_id, stamp, pixels, camera, size, diagnostics=diag)
                    finally:
                        diag['stages_ms']['pnp'] = (time.perf_counter_ns()-start)*1e-6
                    diag.pop('pose_rejections', None)
                    if (fallback or original is not None) and (
                            board.reprojection_px > .35 or np.linalg.norm(board.center-prior.center) > .015 or
                            board.normal @ prior.normal < np.cos(np.deg2rad(4.))):
                        self.pnp.reset()
                        diag['reason'] = 'subpixel_continuity' if fallback else 'locked_continuity'
                        continue
                    if self.frontend == 'full':
                        self.last_image = stamp, camera, image.copy(), marker_id, pixels.copy()
                    diag.update(reason='ok', rms_px=board.reprojection_px)
                else:
                    board = fit_native(marker_id, stamp, pixels, camera, depth, depth_camera, extrinsic)
            except (ValueError, cv2.error) as exc:
                if self.pnp:
                    diag.update(reason='ambiguous' if '双解' in str(exc) else 'pnp_failed', detail=str(exc))
                    self.pnp.reset()
                continue
            distance = np.linalg.norm(pixels.mean(axis=0)-[camera.width/2, camera.height/2])
            accepted[marker_id] = (board, area, float(distance))
        return (original if original is not None and not accepted else quads), accepted


class ArucoSelection:
    """One lock per tracking session, with confirmation on distinct exposures."""
    def __init__(self, max_gap):
        self.max_gap = max_gap
        self.requested = AUTO_ID
        self.reset()

    def reset(self):
        self.locked = None
        self.counts = {}
        self.previous_stamp = 0.

    def choose(self, markers, stamp):
        if self.locked is not None:
            return markers.get(self.locked)
        candidates = [m for m in markers.values() if self.requested in (AUTO_ID, m.id)]
        previous = self.counts if 0 < stamp-self.previous_stamp <= self.max_gap else {}
        self.previous_stamp = stamp
        self.counts = {m.id: previous.get(m.id, 0)+1 for m in candidates}
        ready = [m for m in candidates if self.counts[m.id] >= CONFIRM_FRAMES]
        if not ready:
            return None
        target = min(ready, key=lambda m: (-m.area_px, m.center_distance_px, m.id))
        self.locked = target.id
        return target
