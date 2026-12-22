"""Simulation only. Render the printed black border through the D405 colour lens."""
import cv2
import numpy as np

from scripts.task.common.aruco import Camera


def d405(hd=False):
    if hd:
        # Archived 20261206_210625_540379/samples.json, first colour CameraInfo.
        return Camera(1280, 720, np.array([[652.0355224609375, 0., 634.9517822265625],
                                           [0., 650.4122314453125, 347.835205078125],
                                           [0., 0., 1.]]), d405().distortion.copy())
    # 640x480 colour CameraInfo in 20261205_104416_837773_id400/run.yaml.
    return Camera(640, 480, np.array([[392.2401123046875, 0., 316.96319580078125],
                                       [0., 391.2635803222656, 232.68211364746094],
                                       [0., 0., 1.]]),
                  np.array([-.05265325307846069, .05638236552476883, -1.2428402442310471e-5,
                            .0004881253116764128, -.018550096079707146]))


class ColorRenderer:
    def __init__(self, camera, samples=4):
        self.camera, self.samples = camera, samples
        # Precompute undistorted sub-pixel rays in strips to bound peak memory.
        self.rays = np.empty((camera.height*samples, camera.width*samples, 2), np.float32)
        x = (np.arange(camera.width*samples, dtype=np.float32)+.5)/samples-.5
        for i in range(0, self.rays.shape[0], 64):
            strip = self.rays[i:i+64]
            y = (np.arange(i, i+len(strip), dtype=np.float32)+.5)/samples-.5
            uv = np.stack(np.meshgrid(x, y), axis=-1)
            strip[:] = cv2.undistortPoints(uv.reshape(-1, 1, 2), camera.matrix,
                                           camera.distortion).reshape(strip.shape)

    def render(self, markers, textures):
        image = np.full((self.camera.height, self.camera.width), 255, np.uint8)
        s = self.samples
        for key, _, pixels, corners, _ in markers:
            lo, hi = np.floor(pixels.min(0))-8, np.ceil(pixels.max(0))+9
            x0, y0 = np.clip(lo, 0, image.shape[::-1]).astype(int)
            x1, y1 = np.clip(hi, 0, image.shape[::-1]).astype(int)
            if x1 <= x0 or y1 <= y0:
                continue
            rays = self.rays[s*y0:s*y1, s*x0:s*x1]
            texture = textures[key]
            # Object dimensions refer to *outer* edges, not first/last pixel centres.
            border = np.array([[0, 0], [1, 0], [1, 1], [0, 1]], np.float32)*texture.shape[0]-.5
            points = (corners[:, :2]/corners[:, 2, None]).astype(np.float32)
            uv = cv2.perspectiveTransform(rays, cv2.getPerspectiveTransform(points, border))
            ink = cv2.remap(texture, uv, None, cv2.INTER_NEAREST, borderValue=255)
            mono = cv2.resize(ink, (x1-x0, y1-y0), interpolation=cv2.INTER_AREA)
            region = image[y0:y1, x0:x1]
            np.minimum(region, cv2.GaussianBlur(mono, (5, 5), .75), out=region)
        return cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)


class SimulatedSquare:
    """An opaque 60 mm ArUco print. Only the raster image goes to the detector."""

    def __init__(self, camera, marker_id=100):
        from scripts.task.common.aruco import aruco_dictionary
        self.camera = camera
        self.marker_id = marker_id
        self.renderer = ColorRenderer(camera)
        generate = getattr(cv2.aruco, 'generateImageMarker', None) or cv2.aruco.drawMarker
        self.textures = {marker_id: generate(aruco_dictionary('DICT_ARUCO_ORIGINAL'), marker_id, 224)}

    def render(self, optical_corners):
        pixels = self.camera.project(optical_corners)
        marker = self.marker_id, None, pixels, optical_corners, .060
        return self.renderer.render([marker], self.textures)
