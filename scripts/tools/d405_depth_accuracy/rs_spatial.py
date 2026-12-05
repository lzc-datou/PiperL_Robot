"""Replayable disparity-domain spatial filter on rectified ROS depth images."""
import ctypes
from functools import lru_cache
import hashlib
import os
from pathlib import Path
import platform
import subprocess
import tempfile

import numpy as np


@lru_cache(maxsize=1)
def kernel():
    source = Path(__file__).with_suffix('.cpp')
    folder = source.parents[3] / 'outputs/d405_depth_accuracy/.build'
    folder.mkdir(parents=True, exist_ok=True)
    digest = hashlib.sha256(source.read_bytes()).hexdigest()[:16]
    target = folder / f'disparity-{platform.machine()}-{digest}.so'
    if not target.exists():
        with tempfile.TemporaryDirectory(dir=folder) as tmp:
            output = Path(tmp) / 'disparity.so'
            proc = subprocess.run(['c++', '-O2', '-shared', '-fPIC', str(source), '-o', output],
                                  capture_output=True, text=True)
            if proc.returncode:
                raise ValueError('编译视差滤波器失败：' + proc.stderr)
            os.replace(output, target)
    smooth = ctypes.CDLL(str(target)).smooth_disparity
    smooth.argtypes = [np.ctypeslib.ndpointer(dtype=np.float32, ndim=2, flags='C_CONTIGUOUS'),
                       ctypes.c_int, ctypes.c_int, ctypes.c_float, ctypes.c_float, ctypes.c_int]
    smooth.restype = None
    return smooth


def spatial_depth(raw, scale, fx, settings):
    z = np.asarray(raw, dtype=np.float32) * scale
    valid = np.isfinite(z) & (z >= settings['min_mm']/1000) & (z <= settings['max_mm']/1000)
    numerator = 32 * fx * settings.get('stereo_baseline_mm', 18.) / 1000
    disparity = np.zeros(z.shape, dtype=np.float32)
    np.divide(numerator, z, out=disparity, where=valid)
    kernel()(disparity, z.shape[1], z.shape[0], settings.get('spatial_alpha', .6),
             settings.get('spatial_delta', 8), settings.get('spatial_iterations', 2))
    np.divide(numerator, disparity, out=disparity, where=valid)
    return disparity
