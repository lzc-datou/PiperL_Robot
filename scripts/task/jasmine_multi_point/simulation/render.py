"""Two native, moving pinhole cameras with plumb-bob distortion and z buffering.

The fixture and the evaluator are the only consumers of the USD scene. No object
labels, projected boxes, foreground masks or future trajectories reach inference.
"""

import ctypes
from concurrent.futures import ThreadPoolExecutor
from functools import lru_cache

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from ..paths import ASSETS, ROOT

CONNECTOR = ROOT / 'config/terminal_connector/meshes/connector.stl'


def triangles(path=CONNECTOR):
    """Map STEP (x,y,z) to driver-aligned aperture axes (-x,z+60,y-82)."""
    raw = path.read_bytes()
    n = int.from_bytes(raw[80:84], 'little')
    if len(raw) != 84 + n * 50 or not n:
        raise ValueError('末端 STL 非预期二进制格式')
    p = np.frombuffer(raw, dtype=[('n', '<f4', 3), ('p', '<f4', (3, 3)), ('attr', '<u2')], offset=84)[
        'p'
    ].astype(float)
    return (p[:, :, [0, 2, 1]] - [0, -60, 82]) * [-0.001, 0.001, 0.001]


def pose(xyz, r=None):
    t = np.eye(4)
    t[:3, 3] = xyz
    if r is not None:
        t[:3, :3] = r
    return t


def transform(t, p):
    return p @ t[:3, :3].T + t[:3, 3]


class Mesh:
    def __init__(self, xyz, faces, bgr):
        self.p = np.ascontiguousarray(xyz, np.float32)
        self.f = np.ascontiguousarray(faces, np.int32)
        self.bgr = np.array(bgr, np.float32)
        a, b, c = self.p[self.f].transpose(1, 0, 2)
        normals = np.cross(b - a, c - a)
        self.n = np.zeros_like(self.p)
        for k in range(3):
            np.add.at(self.n, self.f[:, k], normals)
        self.n /= np.maximum(np.linalg.norm(self.n, axis=1, keepdims=True), 1e-15)
        if self.f.min() < 0 or self.f.max() >= len(self.p):
            raise ValueError('顶点索引异常')


@lru_cache
def meshes():
    with np.load(ASSETS / 'meshes.npz') as data:
        result = {}
        for key in data.files:
            if key.endswith('_p'):
                name = key[:-2]
                bgr = (
                    [228, 244, 246]
                    if name == 'S04_Closed_corolla'
                    else (
                        [100, 193, 180]
                        if name == 'S02_Closed_corolla'
                        else (
                            [44, 102, 65]
                            if name == 'Leaves'
                            else [37, 75, 83] if name == 'Branches' else [45, 143, 121]
                        )
                    )
                )
                result[name] = Mesh(data[key], data[name + '_f'], bgr)
    f = triangles().reshape(-1, 3)
    result['sleeve'] = Mesh(f, np.arange(len(f)).reshape(-1, 3), [132, 117, 108])
    return result


def stem_mesh(radius, length):
    a = np.arange(12) * np.pi / 6.0
    p = np.column_stack((np.cos(a) * radius, np.sin(a) * radius, np.zeros(12)))
    faces = []
    for i in range(12):
        j = (i + 1) % 12
        faces.extend([(i, j, j + 12), (i, j + 12, i + 12)])
    return Mesh(np.vstack([p, p + [0, 0, -length]]), faces, [51, 105, 78])


def projection(cam):
    return np.array([cam.matrix[0, 0], cam.matrix[1, 1], *cam.matrix[:2, 2], *cam.distortion], np.float32)


class Renderer:
    def __init__(self, optics, seed=0):
        self.optics = optics
        self.seed = seed
        self.raster = ctypes.CDLL(str(ASSETS / 'raster.so')).raster4
        ptr = ctypes.c_void_p
        self.raster.argtypes = [ptr, ptr, ctypes.c_int, ptr, ctypes.c_int, ptr, ptr, ptr, ptr, ptr]
        self.raster.restype = None
        self.k = [projection(optics.color), projection(optics.depth)]
        self.cam_T_tcp = [optics.color_T_work, np.linalg.inv(optics.color_T_depth) @ optics.color_T_work]
        self.still = [self.empty(i) for i in (0, 1)]
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.previous = None

    def draw(self, t, mesh, which, z, im):
        t = np.ascontiguousarray(t, np.float32)
        self.raster(
            mesh.p.ctypes.data,
            mesh.n.ctypes.data,
            len(mesh.p),
            mesh.f.ctypes.data,
            len(mesh.f),
            t.ctypes.data,
            self.k[which].ctypes.data,
            mesh.bgr.ctypes.data,
            z.ctypes.data,
            im.ctypes.data if im is not None else None,
        )

    def empty(self, which):
        z = np.full((480, 640), 1.0, np.float32)
        im = np.empty((480, 640, 4), np.uint8) if which == 0 else None
        if im is not None:
            im[:] = [32, 60, 47, 0]
        self.draw(self.cam_T_tcp[which], meshes()['sleeve'], which, z, im)
        return z, im

    def rasterize(self, base_T_work, instances):
        # Connector is rigid in both optical frames. Remaining instances move relative to it.
        a, b = self.still
        rgb, color_z, depth = a[1].copy(), a[0].copy(), b[0].copy()
        tcp_T_world = np.linalg.inv(base_T_work)

        def render_depth():
            for t, m in instances:
                self.draw(self.cam_T_tcp[1] @ tcp_T_world @ t, m, 1, depth, None)

        job = self.pool.submit(render_depth)
        for t, m in instances:
            self.draw(self.cam_T_tcp[0] @ tcp_T_world @ t, m, 0, color_z, rgb)
        # Mild depth-of-field simulation for the distant canopy. Its full
        # geometry is retained in both z buffers, including foreground occluders.
        # Alpha is an unused SIMD padding byte. All consumers receive BGR8.
        rgb = cv2.cvtColor(rgb, cv2.COLOR_BGRA2BGR)
        distant = color_z > 0.325
        blurred = cv2.GaussianBlur(rgb, (13, 13), 2.1)
        cv2.copyTo(blurred, distant.view(np.uint8), rgb)
        rgb = cv2.GaussianBlur(rgb, (3, 3), 0.65)
        job.result()
        return rgb, depth

    def capture(self, base_T_work, instances, index):
        # Reuse the deterministic raster only for bitwise identical poses AND
        # all the same immutable meshes in the same order. New noise, native
        # depth, frame identity and inference for every exposure, even at rest.
        key = (base_T_work.tobytes(), tuple((t.tobytes(), mesh) for t, mesh in instances))
        self.cached = self.previous == key
        if not self.cached:
            self.rgb, self.z = self.rasterize(base_T_work, instances)
            self.previous = key
        rgb, depth = self.rgb.copy(), self.z.copy()
        rng = np.random.default_rng([self.seed, index])
        # Quantized native depth. Correlated low-amplitude disparity noise, sparse dropouts.
        noise = rng.standard_normal((120, 160), dtype=np.float32)
        valid = (depth >= 0.070) & (depth <= 0.500)
        depth += 0.00020 * cv2.resize(noise, (640, 480))
        depth[~valid | (rng.random(depth.shape, dtype=np.float32) < 0.008)] = 0.0
        return rgb, np.rint(depth / self.optics.scale).astype(np.uint16)


def bud_transform(tip, tilt, spin, size):
    r = (
        Rotation.from_euler('xyz', [*tilt, 0], degrees=True)
        * Rotation.from_euler('x', 180, degrees=True)
        * Rotation.from_euler('z', spin, degrees=True)
    )
    m = r.as_matrix() @ np.diag([size[0], size[0], size[1]])
    return pose(np.asarray(tip) - m[:, 2] * 0.026, m)


@lru_cache
def stalk():
    return stem_mesh(0.0014, 0.15)


def bud_instances(t, stage='S04'):
    m = meshes()
    return [(t, m[stage + '_' + k]) for k in ('Closed_corolla', 'Calyx', 'Pedicel')] + [(t, stalk())]


def foliage(base_T_bench, angle):
    m = meshes()
    r = Rotation.from_euler('zx', [angle, 180], degrees=True).as_matrix()
    behind = base_T_bench @ pose([0.035, 0.0, 0.915], r)
    return [(behind, m['Leaves']), (behind, m['Branches'])]
