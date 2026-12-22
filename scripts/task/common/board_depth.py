"""Depth-only board measurements in the colour optical frame."""
from dataclasses import dataclass, replace

import numpy as np

from .aruco import Board, transform_points


@dataclass(frozen=True)
class CenterObservation:
    id: int
    stamp: float
    center: np.ndarray

    def in_frame(self, transform):
        return replace(self, center=transform_points(transform, self.center))


def fit_board(marker_id, stamp, corners_2d, camera, points, pixels,
              min_points=40, residual_m=.003, inlier_fraction=.60, *, expand=False):
    corners_2d = np.asarray(corners_2d, dtype=float).reshape(4, 2)
    inner = corners_2d.mean(axis=0)+.76*(corners_2d-corners_2d.mean(axis=0))
    edges = np.roll(inner, -1, axis=0)-inner
    bbox = ((pixels >= inner.min(axis=0)) & (pixels <= inner.max(axis=0))).all(axis=1)
    outer_pixels, outer_points = pixels, points
    pixels, points = pixels[bbox], points[bbox]
    delta = pixels[:, None, :]-inner
    side = edges[:, 0]*delta[:, :, 1]-edges[:, 1]*delta[:, :, 0]
    mask = np.all(side >= 0, axis=1) | np.all(side <= 0, axis=1)
    samples, image_xy = points[mask], pixels[mask]
    if len(samples) < min_points:
        raise ValueError('码区域内有效深度不足')
    stride = max(1, len(samples)//900)
    samples, image_xy = samples[::stride], image_xy[::stride]
    residual_m = max(residual_m, .015*float(np.median(samples[:, 2])))
    try:
        seed = fit_plane(marker_id, stamp, corners_2d, camera, samples, image_xy, inner,
                         min_points, residual_m, inlier_fraction)
    except ValueError:
        # Only use the central patch. Reject sparse, one-sided or mixed-depth patches.
        rays = camera.rays(corners_2d)
        ray = np.cross(np.cross(rays[0], rays[2]), np.cross(rays[1], rays[3]))
        if abs(ray[2]) < 1e-10:
            raise
        ray /= ray[2]
        uv = camera.project(ray[None])[0]
        radius = .18 * min(np.linalg.norm(np.roll(inner, -1, axis=0)-inner, axis=1))
        delta = image_xy-uv
        select = np.linalg.norm(delta, axis=1) <= radius
        z = samples[select, 2]
        offsets = delta[select]
        if (len(z) < min_points or np.ptp(np.percentile(z, [10, 90])) > 4*residual_m
                or np.any(offsets.min(axis=0) > -.4*radius)
                or np.any(offsets.max(axis=0) < .4*radius)):
            raise
        return CenterObservation(marker_id, stamp, ray*np.median(z))

    if not expand:
        return seed
    # Grow from the centre-supported plane in image space. Disconnected
    # surfaces and depth edges outside the plane residual cannot enlarge it.
    import cv2
    uv = camera.project(seed.center[None])[0]
    span = np.maximum(np.ptp(corners_2d, axis=0), 1.)
    core = np.all(np.abs((outer_pixels-uv)/span) < .08, axis=1)
    if core.sum() < 5 or abs(np.median(outer_points[core, 2])-seed.center[2]) > 2*residual_m:
        return seed
    grid = np.floor((outer_pixels-uv)/span*20+14).astype(int)
    inside = ((grid >= 0) & (grid < 29)).all(axis=1)
    distance = np.abs(np.einsum('ij,j->i', outer_points-seed.center, seed.normal))
    use = inside & (distance <= min(residual_m, .003))
    if np.count_nonzero(use) < min_points:
        return seed
    xy = grid[use]
    occupancy = np.zeros((29,29), np.uint8)
    occupancy[xy[:,1], xy[:,0]] = 1
    _, labels = cv2.connectedComponents(occupancy, connectivity=4)
    central = labels[12:17,12:17].ravel()
    central = central[central>0]
    if len(central) < 5:
        return seed
    connected = labels[xy[:,1],xy[:,0]] == np.bincount(central).argmax()
    cloud, uv_cloud = outer_points[use][connected], outer_pixels[use][connected]
    if len(cloud)<min_points or not np.all(np.ptp(uv_cloud,axis=0) > .8*span):
        return seed
    stride = max(1,len(cloud)//900)
    try:
        grown = fit_plane(marker_id, stamp, corners_2d, camera, cloud[::stride], uv_cloud[::stride],
                          inner, min_points, residual_m, inlier_fraction)
    except ValueError:
        return seed
    return grown if (grown.normal @ seed.normal > .98 and
                     np.linalg.norm(grown.center-seed.center) <= residual_m) else seed


def fit_plane(marker_id, stamp, corners_2d, camera, samples, image_xy, inner,
              min_points, residual_m, inlier_fraction):
    triples = samples[np.random.default_rng(0).integers(len(samples), size=(72, 3))]
    normals = np.cross(triples[:, 1]-triples[:, 0], triples[:, 2]-triples[:, 0])
    lengths = np.linalg.norm(normals, axis=1)
    good = lengths > 1e-9
    if not np.any(good):
        raise ValueError('板面深度点近似共线')
    normals = normals[good]/lengths[good, None]
    origins = triples[good, 0]
    # A full-consensus hypothesis already fixes the exact support of the SVD.
    # Keep the original candidate order and full search for mixed surfaces.
    offsets = np.sum(normals*origins, axis=1)
    use = np.abs(np.einsum('ij,j->i', samples, normals[0])-offsets[0]) <= residual_m
    if not use.all() or len(samples) < min_points or inlier_fraction > 1.:
        errors = np.abs(np.einsum('ij,kj->ik', samples, normals) - offsets)
        counts = np.sum(errors <= residual_m, axis=0)
        use = errors[:, int(np.argmax(counts))] <= residual_m
    if int(np.sum(use)) < max(min_points, inlier_fraction*len(samples)):
        # Dense stereo pixels in a small patch share noise. Count spatially
        # distributed patch estimates and still require raw inlier support.
        if np.count_nonzero(use) < min_points:
            raise ValueError('板面内点比例不足')
        extent = np.maximum(np.ptp(inner, axis=0), 1.)
        cells = np.clip(((image_xy-inner.min(axis=0))*8/extent).astype(int), 0, 7)
        labels = cells[:, 0]+8*cells[:, 1]
        cloud, locations = [], []
        for label, count in zip(*np.unique(labels, return_counts=True)):
            if count < 5:
                continue
            group = labels == label
            cloud.append(np.median(samples[group], axis=0))
            locations.append(np.median(image_xy[group], axis=0))
        if len(cloud) < 16:
            raise ValueError('板面内点比例不足')
        cloud = np.asarray(cloud)
        patch_errors = np.abs(np.einsum('ij,kj->ik', cloud, normals) - np.sum(normals*origins, axis=1))
        best = int(np.argmax(np.sum(patch_errors <= residual_m, axis=0)))
        patch_use = patch_errors[:, best] <= residual_m
        if (np.count_nonzero(patch_use) < max(12, inlier_fraction*len(cloud))
                or np.count_nonzero(errors[:, best] <= residual_m) < min_points):
            raise ValueError('板面内点比例不足')
        samples, image_xy, use = cloud, np.asarray(locations), patch_use
    if np.any(np.ptp(image_xy[use], axis=0) < .45*np.ptp(inner, axis=0)):
        raise ValueError('板面深度覆盖不足')
    cloud = samples[use]
    origin = np.mean(cloud, axis=0)
    _, singular, vh = np.linalg.svd(cloud-origin, full_matrices=False)
    if singular[1] < .08*singular[0]:
        raise ValueError('板面内点集中在窄条')
    normal = vh[-1]
    if normal @ origin > 0:
        normal = -normal
    rays = camera.rays(corners_2d)
    a, b = np.cross(rays[0], rays[2]), np.cross(rays[1], rays[3])
    intersection = np.cross(a, b)
    if abs(intersection[2]) < 1e-10:
        raise ValueError('码中心射线无效')
    rays = np.vstack((intersection/intersection[2], rays))
    cosine = rays @ normal
    if np.any(cosine > -.12):
        raise ValueError('板面视角过斜')
    ranges = (normal @ origin)/cosine
    xyz = rays*ranges[:, None]
    rms = float(np.sqrt(np.mean(np.square((cloud-origin) @ normal))))
    if np.any(ranges <= 0) or rms > residual_m:
        raise ValueError('板面拟合残差或中心深度无效')
    return Board(marker_id, stamp, xyz[0], normal, xyz[1:], len(cloud), rms)


def fit_native(marker_id, stamp, corners, color, depth, depth_camera, depth_to_color,
               low=.07, high=.50, min_points=40, residual=.003, fraction=.60):
    # Back-project the colour boundary at both native depth limits.
    # Intersect each ray with planes Z_depth = low/high (optical metres).
    t = np.linspace(0., 1., 9)[:, None, None]
    outer = corners.mean(axis=0) + 1.4*(corners-corners.mean(axis=0))
    boundary = outer + t * (np.roll(outer, -1, axis=0) - outer)
    directions = color.rays(boundary.reshape(-1, 2)) @ depth_to_color[:3, :3]
    origin = -depth_to_color[:3, 3] @ depth_to_color[:3, :3]
    height, width = depth.shape
    x0, y0, x1, y1 = 0, 0, width, height
    if np.all(directions[:, 2] > 1e-6):
        rays = directions / directions[:, 2, None]
        bounds = depth_camera.project(np.vstack([origin + rays * (z-origin[2]) for z in (low, high)]))
        if np.isfinite(bounds).all():
            # Padding covers rounding and curvature between boundary samples.
            x0, y0 = np.clip(np.floor(bounds.min(axis=0))-3, 0, [width, height]).astype(int)
            x1, y1 = np.clip(np.ceil(bounds.max(axis=0))+4, 0, [width, height]).astype(int)
    region = depth[y0:y1, x0:x1]
    y, x = np.nonzero(np.isfinite(region) & (region >= low) & (region <= high))
    if len(x) < min_points:
        raise ValueError('码区域内有效深度不足')
    stride = max(1, len(x)//5000)
    x, y = x[::stride], y[::stride]
    # The local RGB-D simulator uses one undistorted optical grid. Preserve
    # the exact ROI, sample order and plane validation, without undistorting
    # then reprojecting thousands of pixels to their original coordinates.
    if (color is depth_camera and not np.any(color.distortion)
            and not color.matrix[0, 1] and not color.matrix[1, 0]
            and np.array_equal(depth_to_color, np.eye(4)) and low > 0.):
        k = color.matrix
        pixels = np.column_stack((x+x0, y+y0)).astype(float)
        points = np.empty((len(x), 3))
        points[:, 2] = region[y, x]
        points[:, 0] = (pixels[:, 0]-k[0, 2])*(points[:, 2]/k[0, 0])
        points[:, 1] = (pixels[:, 1]-k[1, 2])*(points[:, 2]/k[1, 1])
        return fit_board(marker_id, stamp, corners, color, points, pixels,
                         min_points, residual, fraction, expand=True)
    xyz = depth_camera.rays(np.c_[x+x0, y+y0]) * region[y, x, None]
    points = transform_points(depth_to_color, xyz)
    points = points[points[:, 2] > 0.]
    projected = color.project(points) if len(points) else np.empty((0, 2))
    return fit_board(marker_id, stamp, corners, color, points, projected, min_points, residual, fraction, expand=True)
