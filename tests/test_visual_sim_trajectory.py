"""Check custom trajectories independently of ROS and the physical robot."""
import numpy as np
import pytest
from scipy.spatial.transform import Rotation
import yaml

from scripts.task.visual_servo import sim_trajectory as sim


def test_custom_selection_and_legacy_override(tmp_path, monkeypatch):
    data = yaml.safe_load(sim.CONFIG.read_text())
    data['active'] = 'ellipse'
    data['profiles']['ellipse'] = dict(sine={'x': [30, .25], 'y': [15, .25, 90, -15],
                                             'rx': [5, .25]})
    path = tmp_path/'sim_trajectory.yaml'
    path.write_text(yaml.safe_dump(data))
    config = sim.load(path)
    monkeypatch.setattr(sim, 'load', lambda: config)
    assert sim.scenario_name({}) == 'legacy'
    assert sim.scenario_name(dict(sim_dynamic_board=True)) == 'ellipse'
    assert sim.scenario_name(dict(sim_dynamic_board=True, sim_scenario='still')) == 'still'
    with pytest.raises(ValueError, match='未定义'):
        sim.scenario_name(dict(sim_scenario='typo'))
    np.testing.assert_allclose(sim.demo_offset(0, dynamic=True), np.eye(4), atol=1e-12)
    pose = sim.demo_offset(1, dynamic=True)
    np.testing.assert_allclose(pose[:3, 3], [.03, -.015, 0])
    np.testing.assert_allclose(pose[:3, :3], Rotation.from_euler('x', 5, degrees=True).as_matrix())


def test_keyframes_hold_and_loop():
    profile = dict(loop=False, keyframes=[[0]*7, [2, 10, -4, 2, 0, 0, 90]])
    sim.validate_profile(profile)
    pose = sim.offset_at(1, profile)
    np.testing.assert_allclose(pose[:3, 3], [.005, -.002, .001])
    np.testing.assert_allclose(pose[:3, :3], Rotation.from_euler('z', 45, degrees=True).as_matrix())
    np.testing.assert_allclose(sim.offset_at(20, profile), sim.offset_at(2, profile))
    profile.update(loop=True)
    profile['keyframes'].append([4, 0, 0, 0, 0, 0, 0])
    sim.validate_profile(profile)
    np.testing.assert_allclose(sim.offset_at(7, profile), pose)


@pytest.mark.parametrize('profile', [
    dict(sine={'x': [10, -1]}), dict(sine={'yaw': [2, 1]}), dict(sine={'y': [np.nan, 1]}),
    dict(sine={}, ramp_s=-1), dict(loop=True, keyframes=[[0]*7, [1]*7]),
    dict(loop=False, keyframes=[[0]*7, [0]*7]), dict(sine={}, keyframes=[]),
])
def test_reject_malformed_profiles(profile):
    with pytest.raises(ValueError):
        sim.validate_profile(profile)
