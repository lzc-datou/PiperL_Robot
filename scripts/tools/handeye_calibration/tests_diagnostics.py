"""Run with python3 tests_diagnostics.py from this tool directory."""
import sys
from pathlib import Path
from xml.etree import ElementTree
from types import SimpleNamespace
import numpy as np
from scipy.spatial.transform import Rotation
from diagnostics import MDH, flange, nearest_joint, diagnose, diagnostic_lines
from verify import spread, duplicate_pairs

ROOT = Path(__file__).resolve().parents[3]


def check_model():
    sys.path.insert(0, str(ROOT / 'external/pyAgxArm'))
    from pyAgxArm.utiles.mdh_kinematics import fk_from_mdh, get_mdh
    sdk = get_mdh('piper_l')
    reference = np.asarray(MDH, dtype=float)
    reference[:, :2] /= 1000
    reference[:, 2:] = np.radians(reference[:, 2:])
    np.testing.assert_allclose(sdk, reference, rtol=0, atol=1e-14)
    model = ElementTree.parse(ROOT / 'piperl_ws/src/agx_arm_ros/src/agx_arm_description/agx_arm_urdf/piper_l/urdf/piper_l_description.urdf')
    links = []
    for i in range(1, 7):
        joint = model.find(f"joint[@name='joint{i}']")
        origin = joint.find('origin')
        link = np.eye(4)
        link[:3, 3] = np.fromstring(origin.get('xyz'), sep=' ')
        link[:3, :3] = Rotation.from_euler('xyz', np.fromstring(origin.get('rpy'), sep=' ')).as_matrix()
        links.append((link, np.fromstring(joint.find('axis').get('xyz'), sep=' ')))
    errors = []
    for q in np.vstack([np.zeros(6), np.random.default_rng(12).uniform(-2, 2, (1000, 6))]):
        expected = flange(q)
        pose = fk_from_mdh(sdk, q)
        urdf = np.eye(4)
        for angle, (origin, axis) in zip(q, links):
            urdf = urdf @ origin
            urdf[:3, :3] = urdf[:3, :3] @ Rotation.from_rotvec(angle*axis).as_matrix()
        row = []
        for pos, rot in [(pose[:3], Rotation.from_euler('xyz', pose[3:]).as_matrix()),
                         (urdf[:3, 3], urdf[:3, :3])]:
            row.extend([1000*np.linalg.norm(pos-expected[:3, 3]),
                        np.degrees(Rotation.from_matrix(rot.T @ expected[:3, :3]).magnitude())])
        errors.append(row)
    maximum = np.max(errors, axis=0)
    print('1001 poses, max SDK mm/deg, URDF mm/deg:', maximum)
    assert np.all(maximum < [1e-8, 1e-8, .001, .0001])


def check_report():
    msg = SimpleNamespace(name=[f'joint{i}' for i in range(6, 0, -1)], position=[.6,.5,.4,.3,.2,.1])
    assert nearest_joint({1: msg}, 21000001, 'j') is None
    joint = nearest_joint({1: msg}, 1, 'j')
    assert joint['radians'][0] == .1
    poses = np.tile(np.eye(4), (6, 1, 1))
    poses[:, 2, 3] = np.arange(6)*.001
    samples = []
    for i in range(6):
        q = [0.,0.,0.,0.,0.,i*.1]
        offset = np.eye(4)
        offset[1, 3] = .12
        samples.append(dict(base_T_end=flange(q)@offset, joint_feedback=dict(joint,radians=q),
                            repeat_group='A', id=str(i)))
    data = diagnose(samples, poses, spread)
    assert data['implied_flange_T_tcp']['position_rms_mm'] < 1e-9
    assert abs(data['correlations_xyz']['J6'][2]-1) < 1e-9
    assert data['repeats']['A']['samples'] == 6
    assert duplicate_pairs({'samples': samples[:1]}, {'samples': samples[:1]}) == [1]
    assert diagnostic_lines(data)
    assert diagnose([dict(base_T_end=np.eye(4))]*6, poses, spread)['joint_count'] == 0


if __name__ == '__main__':
    check_model()
    check_report()
