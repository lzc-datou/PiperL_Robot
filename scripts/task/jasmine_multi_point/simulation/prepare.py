"""Extract the real USD meshes once. This process needs usd-core, ROS does not."""

import argparse
import hashlib
import json
import subprocess
from pathlib import Path

import numpy as np
from pxr import Usd, UsdGeom

from ..paths import ASSETS


def extract(mesh):
    p = np.array(mesh.GetPointsAttr().Get())
    indices = np.array(mesh.GetFaceVertexIndicesAttr().Get())
    spans = np.array(mesh.GetFaceVertexCountsAttr().Get())
    faces = []
    i = 0
    for count in spans:
        for j in range(i + 1, i + count - 1):
            faces.append([indices[i], indices[j], indices[j + 1]])
        i += count
    f = np.asarray(faces, dtype=np.int32)
    return p, f


def build(root):
    ASSETS.mkdir(parents=True, exist_ok=True)
    data, files = {}, {}
    for stage in ('S04', 'S02'):
        path = root / 'jasmine_v1/usd' / f'jasmine_{stage}.usdc'
        files[str(path)] = hashlib.sha256(path.read_bytes()).hexdigest()
        scene = Usd.Stage.Open(str(path))
        if UsdGeom.GetStageMetersPerUnit(scene) != 1.0 or UsdGeom.GetStageUpAxis(scene) != 'Z':
            raise ValueError('花苞单位或轴向不符')
        for prim in scene.Traverse():
            if not prim.IsA(UsdGeom.Mesh):
                continue
            m = UsdGeom.Mesh(prim)
            name = str(prim.GetName())
            part = next(k for k in ('Closed_corolla', 'Calyx', 'Pedicel') if name.startswith(k))
            p, f = extract(m)
            t = np.array(m.ComputeLocalToWorldTransform(Usd.TimeCode.Default())).T
            data[f'{stage}_{part}_p'] = p @ t[:3, :3].T + t[:3, 3]
            data[f'{stage}_{part}_f'] = f
    path = root / 'jasmine_field_v01/茉莉花高垄农田_v01.usdc'
    files[str(path)] = hashlib.sha256(path.read_bytes()).hexdigest()
    scene = Usd.Stage.Open(str(path))
    if UsdGeom.GetStageMetersPerUnit(scene) != 1.0:
        raise ValueError('农田单位不符')
    for prim in scene.Traverse():
        name = str(prim.GetPath())
        if 'Ridge_05_Plant_011/' not in name or not prim.IsA(UsdGeom.Mesh):
            continue
        for k in ('Leaves', 'Branches'):
            if '_' + k + '/' in name:
                data[k + '_p'], data[k + '_f'] = extract(UsdGeom.Mesh(prim))
    for k in ('S04_Closed_corolla', 'S04_Calyx', 'S04_Pedicel', 'Leaves', 'Branches'):
        print(k, data[k + '_p'].shape, data[k + '_f'].shape)
    np.savez(ASSETS / 'meshes.npz', **data)
    (ASSETS / 'assets.json').write_text(json.dumps(files, ensure_ascii=False, indent=2))
    subprocess.run(
        [
            'g++',
            '-std=c++17',
            '-O3',
            '-ffp-contract=off',
            '-shared',
            '-fPIC',
            str(Path(__file__).with_name('raster.cpp')),
            '-o',
            str(ASSETS / 'raster.so'),
        ],
        check=True,
    )


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--root', type=Path, default=Path.home() / 'Jasmine_models')
    build(parser.parse_args().root)
