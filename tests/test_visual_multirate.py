"""Offline causal observations. No hardware or ROS nodes."""
from dataclasses import replace
from types import SimpleNamespace

import numpy as np
import pytest

from scripts.task.visual_servo.frame_motion import FrameMotion
from tests.visual_movej_ideal import run
from tests.visual_multirate import metrics


def estimator(method='polynomial', *, noisy=False):
    visual = dict(max_age_s=.22, distance_m=.15, stationary_position_m=.004,
                  linear_speed_mps=.30, angular_speed_deg_s=86., stationary_angle_deg=1.2, normal_goal_rate_deg_s=48.)
    return FrameMotion(visual, 1./30., method, noisy=noisy)


def observation(x, theta=0.):
    n = np.array([0., -np.sin(theta), np.cos(theta)])
    center = np.array([x, 0., .3])
    return SimpleNamespace(center=center, normal=n, viewing_cos=1.,
                           pose=np.r_[center-.15*n, np.sin(theta/2), 0., 0., np.cos(theta/2)],
                           corners=np.tile(center, (4, 1)))


def test_exposures_are_not_extended_by_forecasts():
    fit = estimator()
    fit.accept(observation(0.), 1., 1.004)
    initial, _ = fit.predict(1.005)
    for now in (1.010, 1.015, 1.020, 1.025, 1.030, 1.045):
        target, _ = fit.predict(now)
        assert target.revision == initial.revision and target.observed_at == 1.
        assert target.stamp == now and target.valid_until == initial.valid_until
        target.check(now, initial)
    assert len(fit.history) == 1
    with pytest.raises(ValueError):
        replace(target, valid_until=1.10).check(now, initial)
    with pytest.raises(ValueError):
        fit.predict(1.051)
    with pytest.raises(ValueError):
        fit.accept(observation(0.), 1.067, 1.069)
    fit.clear()
    with pytest.raises(ValueError):
        fit.predict(1.07)
    fit.accept(observation(.1), 1.1, 1.1)
    assert not fit.predict(1.1)[0].velocity.any()


def test_bad_samples_cannot_renew_the_fit():
    fit = estimator()
    fit.accept(observation(0.), 1., 1.)
    for stamp, now, frame in [(1., 1., observation(0.)), (.99, 1., observation(0.)),
            (1.033, 1.03, observation(0.)), (1.033, 1.1, observation(0.)),
            (1.033, 1.035, observation(.1)), (1.033, 1.035, observation(.001, .6))]:
        with pytest.raises(ValueError):
            fit.accept(frame, stamp, now)
    assert len(fit.history) == fit.revision == 1


def test_angular_prediction_and_workpoint_use_same_time():
    fit = estimator()
    for i in range(6):
        t = i/30.
        fit.accept(observation(.06*t*t, .2*t), 1.+t, 1.+t)
    t += .024
    target, corners = fit.predict(1.+t)
    expected = observation(.06*t*t, .2*t)
    np.testing.assert_allclose(target.normal, expected.normal, atol=1.e-8)
    np.testing.assert_allclose(target.position, expected.pose[:3], atol=1.e-8)
    np.testing.assert_allclose(corners, expected.corners, atol=1.e-8)
    np.testing.assert_allclose(target.angular[0], [.2, 0., 0.], atol=1.e-6)
    np.testing.assert_allclose(target.velocity[0], .12*t, atol=1.e-9)


@pytest.mark.parametrize('method', ['linear', 'hold'])
def test_baselines_have_no_acceleration_prediction(method):
    fit = estimator(method)
    for i in range(3):
        fit.accept(observation(i*.001), 1.+i/30., 1.+i/30.)
    target, _ = fit.predict(1.08)
    np.testing.assert_allclose(target.velocity, [.03 if method == 'linear' else 0., 0., 0.])
    assert not target.acceleration.any()


def test_combined_sampled_has_independent_clock_and_no_future_samples(tmp_path):
    import json
    result = run(tmp_path, source='sampled', cycles=1)
    assert result['meets_goal'] and result['age_max_ms'] < 1000/30
    with np.load(tmp_path/'trace.npz') as data:
        t = data['times_s']
        np.testing.assert_allclose(data['exposure_s'], np.arange(result['frame_count'])/30., atol=1e-12)
        np.testing.assert_allclose(data['observed_at_s'], np.floor(t*30.+1e-10)/30., atol=1e-12)
        assert set(np.diff(np.flatnonzero(np.diff(data['observed_at_s']) > 0))) == {6, 7}
        assert data['predicted_pose'].shape == (len(t), 7)
    row = metrics(tmp_path, result)
    assert row['tick_coverage'] == 1. and row['turns'] > 0
    json.dumps(row, allow_nan=False)


@pytest.mark.parametrize('key', ['center', 'normal', 'viewing_cos', 'pose', 'corners'])
def test_bad_geometry_does_not_change_estimate(key):
    fit = estimator()
    frame = observation(.01)
    setattr(frame, key, getattr(frame, key)*np.nan)
    with pytest.raises(ValueError):
        fit.accept(frame, 1., 1.)
    assert not fit.history and fit.revision == 0


def test_duplicate_exposure_cannot_be_renewed_by_revision():
    fit = estimator()
    fit.accept(observation(0.), 1., 1.)
    previous, _ = fit.predict(1.005)
    with pytest.raises(ValueError):
        replace(previous, revision=2, valid_until=1.1).check(1.01, previous)


def test_view_motion_is_causal_and_freezes_at_rest():
    fit = estimator(noisy=True)
    for i in range(18):
        stamp = 1.+i/30
        frame = observation(.001*i)
        fit.accept(frame, stamp, stamp)
    target, corners = fit.predict(stamp+.01)
    mid, end = fit.view_forecast(target, corners, .2)
    np.testing.assert_allclose(mid, corners+[.003, 0., 0.], atol=1e-10)
    np.testing.assert_allclose(end, corners+[.006, 0., 0.], atol=1e-10)
    # A sudden stop is only observable after the next exposure.
    for i in range(18, 34):
        stamp = 1.+i/30
        fit.accept(frame, stamp, stamp)
    target, corners = fit.predict(stamp+.01)
    np.testing.assert_allclose(target.velocity, 0., atol=1e-12)
    np.testing.assert_allclose(fit.view_forecast(target, corners, .2)[1], corners)


def test_rgb_rejects_wrong_id_or_blank_before_fit():
    from tests.visual_movej_ideal import RenderedObservation, d405, CORNERS
    import cv2
    from scripts.task.common.aruco import aruco_dictionary
    sensor = RenderedObservation(d405())
    corners = CORNERS+[0., 0., .20]
    valid = sensor.measure(corners, 1.)
    np.testing.assert_allclose(valid.center, [0., 0., .20], atol=.001)
    generate = getattr(cv2.aruco, 'generateImageMarker', None) or cv2.aruco.drawMarker
    for texture in (generate(aruco_dictionary('DICT_ARUCO_ORIGINAL'), 200, 224),
                    np.full((224, 224), 255, np.uint8)):
        sensor.square.textures[100] = texture
        with pytest.raises(ValueError, match='识别失败'):
            sensor.measure(corners, 1.04)
    assert len(sensor.observations) == 1
