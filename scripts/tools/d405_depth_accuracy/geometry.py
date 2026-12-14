"""Corner estimators and coordinate transforms. All 3D calculations use metres."""

from dataclasses import dataclass, field

import numpy as np


CORNERS = ('TL', 'TR', 'BR', 'BL')
METHODS = ('depth', 'pnp')


@dataclass
class Estimate:
    status: str
    points_m: np.ndarray | None = None
    metrics: dict = field(default_factory=dict)
    cells: list = field(default_factory=list)
    corner_status: list = field(default_factory=list)
    camera_points_m: np.ndarray | None = None

    def valid(self, index):
        return self.points_m is not None and np.isfinite(self.points_m[index]).all()

    def valid_camera(self, index):
        return self.camera_points_m is not None and np.isfinite(self.camera_points_m[index]).all()


@dataclass
class Frame:
    rgb_stamp_ns: int
    depth_stamp_ns: int | None
    estimates: dict[str, Estimate]
    pixels: np.ndarray | None = None
    pose_gap_ms: float | None = None
    pose_valid: bool = False
    feedback_pose: np.ndarray | None = None
    camera_reference_mm: np.ndarray | None = None


def transform_points(transform, points):
    return points @ transform[:3, :3].T + transform[:3, 3]


def marker_corners(side_m):
    return 0.5 * side_m * np.array([[-1, 1, 0], [1, 1, 0], [1, -1, 0], [-1, -1, 0]])


class Detector:
    def __init__(self, cv, dictionary_name, marker_id):
        self.marker_id = marker_id
        aruco = cv.aruco
        dictionary = aruco.getPredefinedDictionary(getattr(aruco, dictionary_name))
        if not 0 <= marker_id < len(dictionary.bytesList):
            raise ValueError(f'ID {marker_id} 不在 {dictionary_name} 字典中')
        if hasattr(aruco, 'ArucoDetector'):
            parameters = aruco.DetectorParameters()
            parameters.cornerRefinementMethod = aruco.CORNER_REFINE_SUBPIX
            self.detect = aruco.ArucoDetector(dictionary, parameters).detectMarkers
        else:
            parameters = aruco.DetectorParameters_create()
            parameters.cornerRefinementMethod = aruco.CORNER_REFINE_SUBPIX
            self.detect = lambda image: aruco.detectMarkers(image, dictionary, parameters=parameters)

    def corners(self, image):
        corners, ids, _ = self.detect(image)
        matches = [] if ids is None else np.flatnonzero(ids.ravel() == self.marker_id)
        if len(matches) != 1:
            return None, 'tag_missing' if len(matches) == 0 else 'duplicate_tag'
        return np.asarray(corners[matches[0]], dtype=float).reshape(4, 2), 'ok'


def pnp_estimate(cv, pixels, camera, model_corners, max_rms_px):
    count, rotations, translations, _ = cv.solvePnPGeneric(
        model_corners, pixels, camera.k, camera.d, flags=cv.SOLVEPNP_IPPE_SQUARE)
    candidates = []
    for rotation, translation in zip(rotations, translations):
        if not np.isfinite(rotation).all() or not np.isfinite(translation).all():
            continue
        matrix, _ = cv.Rodrigues(rotation)
        points = model_corners @ matrix.T + translation.ravel()
        if np.any(points[:, 2] <= 0):
            continue
        projected, _ = cv.projectPoints(model_corners, rotation, translation, camera.k, camera.d)
        rms = float(np.sqrt(np.mean(np.sum((projected.reshape(4, 2) - pixels) ** 2, axis=1))))
        if np.isfinite(rms):
            candidates.append((rms, points))
    candidates.sort(key=lambda candidate: candidate[0])
    metrics = {'pnp_candidates': int(count)}
    if not candidates:
        return Estimate('pnp_no_solution', metrics=metrics)
    rms, points = candidates[0]
    metrics['pnp_reprojection_rms_px'] = rms
    if len(candidates) > 1:
        metrics['pnp_second_rms_px'] = candidates[1][0]
    if rms > max_rms_px:
        return Estimate('pnp_reprojection', metrics=metrics)
    return Estimate('ok', points, metrics)


def unit_rays(cv, pixels, camera):
    xy = cv.undistortPoints(np.asarray(pixels, dtype=float).reshape(-1, 1, 2), camera.k, camera.d)
    return np.column_stack((xy.reshape(-1, 2), np.ones(len(xy))))


def depth_grid_rays(cv, camera, stride):
    rows, cols = np.mgrid[:camera.height:stride, :camera.width:stride]
    return unit_rays(cv, np.column_stack((cols.ravel(), rows.ravel())), camera)


def inside_quad(xy, polygon):
    edges = np.roll(polygon, -1, axis=0) - polygon
    delta = xy[:, None, :] - polygon
    cross = edges[:, 0] * delta[:, :, 1] - edges[:, 1] * delta[:, :, 0]
    return np.all(cross >= 0, axis=1) | np.all(cross <= 0, axis=1)


def ransac_plane(points, threshold_m, rng):
    """Fit a dominant plane, then refine with orthogonal least squares."""
    examples = points[::max(1, (len(points) + 1023) // 1024)]
    triples = examples[rng.integers(0, len(examples), size=(64, 3))]
    normals = np.cross(triples[:, 1] - triples[:, 0], triples[:, 2] - triples[:, 0])
    norms = np.linalg.norm(normals, axis=1)
    valid = norms > 1e-10
    if not np.any(valid):
        return None
    normals = normals[valid] / norms[valid, None]
    offsets = np.einsum('ij,ij->i', normals, triples[valid, 0])
    distances = np.abs(np.einsum('ij,kj->ik', examples, normals) - offsets)
    counts = np.sum(distances <= threshold_m, axis=0)
    best = int(np.argmax(counts))
    inliers = np.abs(points @ normals[best] - offsets[best]) <= threshold_m
    for _ in range(2):
        if np.count_nonzero(inliers) < 3:
            return None
        support = points[inliers]
        centre = np.mean(support, axis=0)
        _, spread, axes = np.linalg.svd(support - centre, full_matrices=False)
        if spread[1] <= 1e-8:
            return None
        normal, offset = axes[-1], float(axes[-1] @ centre)
        residual = points @ normal - offset
        inliers = np.abs(residual) <= threshold_m
    return normal, offset, inliers, residual


def depth_estimate(cv, corner_rays, depth_m, depth_rays, color_from_depth, settings, rng, *, blocks=False):
    polygon = corner_rays[:, :2].copy()
    polygon += settings['inset_fraction'] * (polygon.mean(axis=0) - polygon)
    min_m, max_m = settings['min_mm'] / 1000, settings['max_mm'] / 1000
    valid = np.isfinite(depth_m) & (depth_m >= min_m) & (depth_m <= max_m)
    points = transform_points(color_from_depth, depth_rays[valid] * depth_m[valid, None])
    points = points[points[:, 2] > 0]
    xy = points[:, :2] / points[:, 2, None]
    box = np.all((xy >= polygon.min(axis=0)) & (xy <= polygon.max(axis=0)), axis=1)
    points, xy = points[box], xy[box]
    inside = inside_quad(xy, polygon)
    points, xy = points[inside], xy[inside]
    metrics = {'depth_points': len(points)}
    if blocks and len(points):
        return block_plane(cv, polygon, xy, points, corner_rays, settings, rng, metrics)
    if len(points) < settings['min_inliers']:
        return Estimate('depth_few_points', metrics=metrics)
    fit = ransac_plane(points, settings['inlier_threshold_mm'] / 1000, rng)
    if fit is None:
        return Estimate('depth_plane', metrics=metrics)
    normal, offset, inliers, residual = fit
    count = int(np.count_nonzero(inliers))
    ratio = count / len(points)
    metrics.update(depth_inliers=count, depth_inlier_ratio=ratio)
    if count < settings['min_inliers'] or ratio < settings['min_inlier_ratio']:
        return Estimate('depth_few_inliers', metrics=metrics)
    metrics['depth_plane_rms_mm'] = float(1000 * np.sqrt(np.mean(residual[inliers] ** 2)))
    rectangle = np.array([[0, 0], [1, 0], [1, 1], [0, 1]], dtype=np.float32)
    homography = cv.getPerspectiveTransform(polygon.astype(np.float32), rectangle)
    support_uv = cv.perspectiveTransform(xy[inliers].reshape(-1, 1, 2), homography).reshape(-1, 2)
    span = float(np.min(np.ptp(support_uv, axis=0)))
    metrics['depth_span_fraction'] = span
    if not np.isfinite(span) or span < settings['min_span_fraction']:
        return Estimate('depth_coverage', metrics=metrics)
    return intersect(corner_rays, normal, offset, metrics)


def intersect(corner_rays, normal, offset, metrics):
    cos_scale = corner_rays @ normal
    if np.any(np.abs(cos_scale) < 1e-6):
        return Estimate('depth_intersection', metrics=metrics)
    corner_z = offset / cos_scale
    if not np.isfinite(corner_z).all() or np.any(corner_z <= 0):
        return Estimate('depth_intersection', metrics=metrics)
    return Estimate('ok', corner_rays * corner_z[:, None], metrics)


def block_plane(cv, polygon, xy, points, rays, cfg, rng, metrics):
    square = np.float32([[0, 0], [1, 0], [1, 1], [0, 1]])
    transform = cv.getPerspectiveTransform(polygon.astype(np.float32), square)
    uv = cv.perspectiveTransform(xy[:, None, :], transform)[:, 0]
    ij = np.clip((uv * 5).astype(int), 0, 4)
    ids = ij[:, 1] * 5 + ij[:, 0]
    centres = np.array([[(i % 5 + .5) / 5, (i // 5 + .5) / 5] for i in range(25)])
    centres_xy = cv.perspectiveTransform(centres[:, None, :], np.linalg.inv(transform))[:, 0]
    cells = [[pos, 'missing'] for pos in centres_xy]
    representatives, used, noise = [], [], []
    for i in range(25):
        patch = points[ids == i]
        if len(patch) < 5:
            continue
        z = patch[:, 2]
        median = np.median(z)
        deviation = abs(z - median)
        mad_mm = 1000 * np.median(deviation)
        cells[i][1] = 'rejected'
        if mad_mm > cfg['block_max_mad_mm']:
            continue
        # Use a measured point, preserving its own lateral position on a tilted plane.
        representatives.append(patch[np.argmin(deviation)])
        used.append(i)
        noise.append(mad_mm)
        if i == 12:
            metrics['depth_center_z_mm'] = 1000 * median
    metrics['depth_blocks'] = len(used)
    if len(used) < 9:
        return Estimate('depth_few_blocks', metrics=metrics, cells=cells)
    tolerance = min(cfg['block_max_threshold_mm'],
                    max(cfg['inlier_threshold_mm'], 1.4826 * np.median(noise)))
    metrics['depth_threshold_mm'] = tolerance
    fit = ransac_plane(np.asarray(representatives), tolerance / 1000, rng)
    if fit is None:
        return Estimate('depth_plane', metrics=metrics, cells=cells)
    normal, offset, mask, residual = fit
    good = np.asarray(used)[mask]
    for i in good:
        cells[i][1] = 'inlier'
    ratio = len(good) / len(used)
    metrics.update(depth_inlier_blocks=len(good), depth_block_inlier_ratio=ratio)
    if len(good) < 9 or ratio < cfg['min_inlier_ratio']:
        return Estimate('depth_few_inliers', metrics=metrics, cells=cells)
    metrics['depth_plane_rms_mm'] = 1000 * np.sqrt(np.mean(residual[mask] ** 2))
    support = centres[good]
    metrics['depth_span_fraction'] = np.min(np.ptp(support, axis=0))
    # Require support in each corner region. A diagonal stripe cannot support four corners.
    quadrants = {(x < .5, y < .5) for x, y in support if x != .5 and y != .5}
    if len(quadrants) < 4 or metrics['depth_span_fraction'] < cfg['min_span_fraction']:
        return Estimate('depth_coverage', metrics=metrics, cells=cells)
    result = intersect(rays, normal, offset, metrics)
    result.cells = cells
    return result


class DepthHistory:
    """Keep small depth crops from a stationary camera and marker."""
    def __init__(self):
        self.frames = []

    def update(self, stamp, pose, pixels, crop, origin, limit):
        if pose is None or not self.frames or stamp <= self.frames[-1][0]:
            self.frames.clear()
        if pose is None:
            return []
        # Compare every retained observation to the current one to bound cumulative drift.
        for i in range(len(self.frames) - 1, -1, -1):
            prior, old_pose, old_pixels, _, _ = self.frames[i]
            angle_cos = (np.trace(old_pose[:3, :3].T @ pose[:3, :3]) - 1) / 2
            if (stamp - prior > 160_000_000 or angle_cos < np.cos(np.deg2rad(.12))
                    or np.linalg.norm(old_pose[:3, 3] - pose[:3, 3]) > .0005
                    or np.max(np.linalg.norm(pixels - old_pixels, axis=1)) > 1.0):
                del self.frames[:i + 1]
                break
        self.frames.append((stamp, pose, pixels, crop, origin))
        self.frames = self.frames[-limit:]
        return self.frames

    def combine(self, current, origin, valid, lo, hi):
        layers = [current]
        x, y = origin
        h, w = current.shape
        for _, _, _, old, (ox, oy) in reversed(self.frames[:-1]):
            left, top = max(x, ox), max(y, oy)
            right, bottom = min(x + w, ox + old.shape[1]), min(y + h, oy + old.shape[0])
            if left >= right or top >= bottom:
                continue
            aligned = np.full_like(current, np.nan)
            aligned[top-y:bottom-y, left-x:right-x] = old[top-oy:bottom-oy, left-ox:right-ox]
            overlap = valid & (aligned >= lo) & (aligned <= hi)
            # Current-frame evidence must agree before older pixels can fill holes.
            if overlap.sum() < 20 or np.median(abs(aligned[overlap] - current[overlap])) > .006:
                continue
            layers.append(aligned)
        if len(layers) == 1:
            return None, 1
        stack = np.stack(layers)
        mask = ~np.isfinite(stack) | (stack < lo) | (stack > hi)
        return np.ma.median(np.ma.array(stack, mask=mask), axis=0).filled(np.nan), len(layers)


def local_median(z, distances, max_iqr_mm):
    """Use aligned target-mask samples within a 7x7, then 11x11 pixel neighbourhood."""
    for radius in (3.5, 5.5):
        sample = z[distances <= radius]
        if len(sample) < 5:
            continue
        q1, q3 = np.percentile(sample, [25, 75])
        spread = q3 - q1
        if spread * 1000 > max_iqr_mm:
            return None, 'local_depth_spread'
        kept = sample[(sample >= q1 - 1.5 * spread) & (sample <= q3 + 1.5 * spread)]
        if len(kept) >= 5:
            return float(np.median(kept)), 'ok'
    return None, 'local_depth_missing'


def local_plane_z(uv_rel, z, max_iqr_mm, min_m, max_m):
    """Fit a robust local plane z(du, dv) = z0 + a*du + b*dv around the corner (0, 0)."""
    failure = 'local_depth_missing'
    for radius in (5.5, 8.5):
        mask = np.max(np.abs(uv_rel), axis=1) <= radius
        if np.count_nonzero(mask) < 5:
            continue
        sub_uv = uv_rel[mask]
        sub_z = z[mask]
        q1, q3 = np.percentile(sub_z, [25, 75])
        spread = q3 - q1
        if spread * 1000 > max_iqr_mm and len(sub_z) < 8:
            failure = 'local_depth_spread'
            continue
        med = float(np.median(sub_z))
        kept = (sub_z >= q1 - 1.5 * spread) & (sub_z <= q3 + 1.5 * spread)
        if np.count_nonzero(kept) < 5:
            continue
        kuv = sub_uv[kept]
        kz = sub_z[kept]
        if len(kz) >= 8:
            design = np.column_stack((np.ones(len(kz)), kuv[:, 0], kuv[:, 1]))
            svals = np.linalg.svd(design, compute_uv=False)
            if svals[-1] > 1e-3 and svals[0] / svals[-1] < 50.0:
                weights = np.ones(len(kz))
                beta = np.array([med, 0.0, 0.0])
                for _ in range(3):
                    beta, *_ = np.linalg.lstsq(design * weights[:, None], kz * weights, rcond=None)
                    res = np.abs(kz - design @ beta)
                    mad = max(float(np.median(res)) * 1.4826, 0.001)
                    weights = np.minimum(1.0, (1.5 * mad) / np.maximum(res, 1e-6))
                res = np.abs(kz - design @ beta)
                res_iqr_mm = float(np.diff(np.percentile(res, [25, 75]))[0]) * 1000
                z0 = float(beta[0])
                if res_iqr_mm <= max_iqr_mm and min_m <= z0 <= max_m and abs(z0 - med) <= 0.015:
                    return z0, 'ok'
        if spread * 1000 <= max_iqr_mm:
            return float(np.median(kz)), 'ok'
        failure = 'local_depth_spread'
    return None, failure


def local_corners(cv, pixels, rays, color, crop, depth_rays, extrinsic, settings,
                  single_pixel=False, use_plane=False):
    min_m, max_m = settings['min_mm'] / 1000, settings['max_mm'] / 1000
    good = np.isfinite(crop) & (crop >= min_m) & (crop <= max_m)
    points = transform_points(extrinsic, depth_rays[good.ravel()] * crop[good, None])
    points = points[points[:, 2] > 0]
    uv = np.empty((0, 2))
    if len(points):
        uv = cv.projectPoints(points, np.zeros(3), np.zeros(3), color.k, color.d)[0][:, 0]
        if not single_pixel:
            # Inset half a colour pixel to avoid assigning boundary/background samples to the tag.
            edge = np.roll(pixels, -1, axis=0) - pixels
            inside = inside_quad(uv, pixels)
            for start, delta in zip(pixels, edge):
                distance = abs(delta[0] * (uv[:, 1] - start[1]) - delta[1] * (uv[:, 0] - start[0]))
                inside &= distance >= .5 * np.linalg.norm(delta)
            uv, points = uv[inside], points[inside]
    corners = np.full((len(rays), 3), np.nan)
    states, cells = [], []
    max_iqr = settings.get('local_max_iqr_mm', 10.0)
    for i, pixel in enumerate(pixels):
        if single_pixel:
            # Rasterize projected samples into the RGB pixel, keeping the visible surface.
            matches = np.all(np.rint(uv) == np.rint(pixel), axis=1)
            z = points[matches, 2].min() if np.any(matches) else None
            state = 'ok' if z is not None else 'local_depth_missing'
        elif use_plane:
            z, state = local_plane_z(uv - pixel, points[:, 2], max_iqr, min_m, max_m)
        else:
            distances = np.max(abs(uv - pixel), axis=1)
            z, state = local_median(points[:, 2], distances, max_iqr)
        states.append(state)
        if z is not None:
            corners[i] = rays[i] * z
        cells.append((rays[i, :2], 'inlier' if z is not None else 'missing'))
    count = states.count('ok')
    status = 'ok' if count == len(rays) else ('local_partial' if count else 'local_invalid')
    return Estimate(status, corners if count else None, {'depth_valid_corners': count}, cells, states)


def marker_depth_mask(crop, region_rays, extrinsic, rays, lo, hi):
    """Test depth samples against the four sides of the colour-camera marker frustum."""
    z = crop.ravel()
    valid = np.isfinite(z) & (z >= lo) & (z <= hi)
    rotation, translation = extrinsic[:3, :3], extrinsic[:3, 3]
    # A colour-space point is R @ (depth_ray * z) + t. Evaluate the
    # inward half-spaces there without allocating a full projected point cloud.
    normals = np.cross(rays, np.roll(rays, -1, axis=0))
    normals *= np.sign(normals @ rays.mean(axis=0))[:, None]
    with np.errstate(invalid='ignore'):
        for normal in normals:
            slope = np.einsum('ij,j->i', region_rays, normal @ rotation)
            valid &= slope * z + normal @ translation >= 0
        valid &= np.einsum('ij,j->i', region_rays, rotation[2]) * z + translation[2] > 0
    return valid.reshape(crop.shape)


def estimate_image(cv, pixels, color, depth, raw, scale, extrinsic, grid, settings, rng, method,
                   history=None, stamp=0, pose=None):
    rays = unit_rays(cv, pixels, color)
    stride = settings['pixel_stride'] if method == 'legacy' else 1
    # Bound the colour frustum in the depth image at both depth-range endpoints.
    inverse = np.linalg.inv(extrinsic)
    directions = rays @ inverse[:3, :3].T
    ends = []
    for z in (settings['min_mm'] / 1000, settings['max_mm'] / 1000):
        if np.any(directions[:, 2] <= 0):
            break
        ends.extend(directions * ((z - inverse[2, 3]) / directions[:, 2, None]) + inverse[:3, 3])
    if len(ends) == 8:
        uv = cv.projectPoints(np.array(ends), np.zeros(3), np.zeros(3), depth.k, depth.d)[0][:, 0]
        lo = np.maximum(0, np.floor(uv.min(0)).astype(int) - 4)
        hi = np.maximum(0, np.ceil(uv.max(0)).astype(int) + 5)
        x, y = ((lo + stride - 1) // stride) * stride
        roi = np.s_[y:hi[1]:stride, x:hi[0]:stride]
    else:
        x = y = 0
        roi = np.s_[::stride, ::stride]
    if method == 'disparity_spatial':
        from .rs_spatial import spatial_depth
        crop = spatial_depth(raw, scale, depth.k[0, 0], settings)[roi]
    else:
        crop = raw[roi].astype(float) * scale
    region_rays = grid[roi].reshape(-1, 3)
    if method in ('raw_pixel', 'local', 'local_plane', 'disparity_spatial', 'sdk_spatial_input'):
        source_frames = 1
        lo, hi = settings['min_mm'] / 1000, settings['max_mm'] / 1000
        if (method != 'raw_pixel' and history is not None
                and settings.get('temporal_frames', 1) > 1):
            valid = marker_depth_mask(crop, region_rays, extrinsic, rays, lo, hi) if pose is not None else None
            if valid is not None and valid.sum() >= 20:
                masked = np.where(valid, crop, np.nan)
                frames = history.update(stamp, pose, pixels, masked, (x, y), settings['temporal_frames'])
                if len(frames) >= 2:
                    combined, count = history.combine(masked, (x, y), valid, lo, hi)
                    if combined is not None:
                        crop, source_frames = combined, count
            else:
                history.frames.clear()
        result = local_corners(cv, pixels, rays, color, crop, region_rays, extrinsic, settings,
                               single_pixel=method == 'raw_pixel', use_plane=method == 'local_plane')
        result.metrics['depth_source_frames'] = source_frames
        return result

    def fit(image):
        return depth_estimate(cv, rays, image.ravel(), region_rays, extrinsic, settings, rng,
                              blocks=method == 'blocks')
    result = fit(crop)
    if method != 'blocks' or history is None or settings.get('temporal_frames', 1) <= 1:
        return result
    # Restrict temporal agreement to rays inside the marker, excluding the surrounding background.
    lo, hi = settings['min_mm'] / 1000, settings['max_mm'] / 1000
    points = transform_points(extrinsic, region_rays * crop.reshape(-1, 1))
    polygon = rays[:, :2].copy()
    polygon += settings['inset_fraction'] * (polygon.mean(axis=0) - polygon)
    valid = (crop >= lo) & (crop <= hi) & (points[:, 2].reshape(crop.shape) > 0)
    uv = points[:, :2] / np.maximum(points[:, 2:], 1e-12)
    valid &= inside_quad(uv, polygon).reshape(crop.shape)
    if valid.sum() < 20:
        history.frames.clear()
        return result
    masked = np.where(valid, crop, np.nan)
    frames = history.update(stamp, pose, pixels, masked, (x, y), settings['temporal_frames'])
    result.metrics['depth_source_frames'] = 1
    if result.points_m is not None or len(frames) < 2:
        return result
    square = np.float32([[0, 0], [1, 0], [1, 1], [0, 1]])
    mapping = cv.getPerspectiveTransform(polygon.astype(np.float32), square)
    observed_uv = cv.perspectiveTransform(uv[valid.ravel(), None, :], mapping)[:, 0]
    if np.linalg.eigvalsh(np.cov(observed_uv.T))[0] < .12 ** 2:
        return result
    combined, count = history.combine(masked, (x, y), valid, lo, hi)
    if combined is None:
        return result
    fused = fit(combined)
    if fused.points_m is not None:
        # Verify the recovered plane against actual observations in this frame.
        corners = fused.points_m
        normal = np.cross(corners[1] - corners[0], corners[3] - corners[0])
        normal /= np.linalg.norm(normal)
        distances = abs((points[valid.ravel()] - corners[0]) @ normal)
        if np.median(distances) <= settings['block_max_threshold_mm'] / 1000:
            fused.metrics.update(depth_source_frames=count, depth_single_status=result.status)
            return fused
    return result
