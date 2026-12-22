"""Offline recorded D405 views and HD motion-blur sensitivity, no ROS or devices."""
from pathlib import Path
from datetime import datetime

import cv2
import numpy as np
from scipy.spatial.transform import Rotation
import yaml

from scripts.task.common.aruco import aruco_dictionary, square_corners
from scripts.task.visual_servo.pnp_capture import compare
from scripts.task.visual_servo.sim_rgb import ColorRenderer, d405
from tests.visual_pnp_replay import camera


def archive(directory):
    session = yaml.safe_load((directory/'run.yaml').read_text())
    optics = camera(session['camera_streams']['color'])
    for stage, folder in enumerate(sorted((directory/'raw').glob('group_*'))):
        for path in sorted(folder.glob('*.npz')):
            with np.load(path, allow_pickle=False) as item:
                assert str(item['rgb_encoding']) == 'rgb8'
                gray = cv2.cvtColor(item['rgb'].reshape(optics.height, optics.width, 3), cv2.COLOR_RGB2GRAY)
                row = dict(index=int(path.stem), stage=stage, stamp_ns=int(item['rgb_stamp_ns']), metadata={})
                yield row, optics, gray


def synthetic(indices=None):
    lens = d405(hd=True)
    renderer = ColorRenderer(lens, samples=3)
    generate = getattr(cv2.aruco, 'generateImageMarker', None) or cv2.aruco.drawMarker
    textures = {300: generate(aruco_dictionary('DICT_ARUCO_ORIGINAL'), 300, 224)}
    # Constant horizontal speed, symmetric box integration at the exposure midpoint.
    for group, exposure in enumerate([1000, 4000, 12000, 24000]):
        rng = np.random.default_rng(451)
        for i in range(48):
            index = group*48+i
            if indices is not None and index not in indices:
                rng.normal(0, 2, (lens.height, lens.width))
                continue
            z = [.20, .29, .39][i//16]
            angle = [5, 20, 36][i//16]
            center = np.array([.2*(i%16-7.5)/30, .018, z])
            rot = Rotation.from_euler('xyz', [angle, 9, -7], degrees=True).as_matrix() @ np.diag([1., -1., -1.])
            xyz = center+square_corners(.060) @ rot.T
            marker = (300, None, lens.project(xyz), xyz, .060)
            gray = renderer.render([marker], textures)[:, :, 0]
            blur = .2*exposure*1e-6*lens.matrix[0, 0]/z
            radius = int(np.ceil(blur/2))
            widths = np.clip(blur/2+.5-np.abs(np.arange(-radius, radius+1)), 0., 1.)
            gray = cv2.filter2D(gray, -1, (widths/widths.sum())[None, :])
            gray = np.clip(gray*.72+25+rng.normal(0, 2, gray.shape), 0, 255).astype(np.uint8)
            yield dict(index=index, stage=group+2, metadata=dict(actual_exposure=exposure),
                       stamp_ns=int(1e9*(1+index/30+index//16)),
                       truth_mm=1000*(center+.15*rot[:, 2])), lens, gray


if __name__ == '__main__':
    cv2.setNumThreads(1)
    root = Path(__file__).resolve().parents[1]/'outputs'
    out = root/'tasks/visual_servo/pnp_frontend'/datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    print(out, flush=True)
    for name, source, tag in [('static', archive(root/'d405_depth_accuracy/20261205_104416_837773_id400'), 400),
                              ('hd', synthetic(), 300)]:
        results = compare(source, out/name, tag)
        for method, result in results.items():
            print(name, method, result['causes'], result['detection_p95_ms'], result.get('error_mm_p50_p95_max'))
