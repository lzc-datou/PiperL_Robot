"""No ROS graph. Verify velocity shaping even across reversals and missed cycles."""
import numpy as np
import pytest
from scripts.task.servo_tracking.joint_velocity import (
    JointVelocityFilter, BoundedVelocityFilter, MIT_EXPIRY_S, MitBrake, coordinated_bounds)


@pytest.mark.parametrize('limit,jerk', [(3.,45.), (3.,90.), (1.5,45.)])
def test_bounded_irregular_reversals(limit,jerk):
    rng = np.random.default_rng(474)
    f = BoundedVelocityFilter(limit,jerk)
    t = np.cumsum(rng.uniform(.004,.020,2400))
    t[500:] += .075
    caps = np.array([.002,.025,.05,.3,1.,2.])
    targets = np.sign(np.sin(t[:,None]*np.arange(1,7)))*caps
    v = np.array([f.update(s,x,.10) for s,x in zip(t,targets)])
    dt = np.diff(t)
    a = np.diff(v,axis=0)/dt[:,None]
    j = 2*np.diff(a,axis=0)/(dt[1:]+dt[:-1])[:,None]
    assert np.all(abs(v)<=caps+1e-9)
    assert abs(a).max() <= limit+1e-8
    assert abs(j).max() <= jerk+1e-7
    for invalid in (t[-1],t[-1]-.01,t[-1]+.11,np.nan):
        with pytest.raises(ValueError):
            f.update(invalid,caps,.1)
    f.reset()
    np.testing.assert_array_equal(f.update(t[-1]+.2,caps,.1),np.zeros(6))


def test_phase_and_steady_velocity():
    times = np.arange(0.,6.,.01)
    signal = .1*np.sin(2*np.pi*times)
    delays = []
    for cls in (JointVelocityFilter,BoundedVelocityFilter):
        f = cls(3.,45.)
        v = np.array([f.update(t,np.full(6,s),.1)[0] for t,s in zip(times,signal)])
        delays.append(np.argmax(np.correlate(v[100:],signal[100:],'full'))-499)
        for i in range(200):
            out = f.update(6.+i*.01,np.full(6,.1),.1)
        np.testing.assert_allclose(out,.1,atol=1e-10)
    assert 0 < delays[1] < delays[0]


def test_filtered_velocity_stays_within_existing_braking_reserve():
    a, jerk, dt = 3.,45.,.01
    filt = BoundedVelocityFilter(a,jerk)
    q, prior, speed = np.zeros((3,6))
    limits = np.array([2.,2.,2.,1.75,.19,2.9])
    for i in range(600):
        lo,hi = coordinated_bounds(q+limits-.015,limits-q-.015,prior,np.full(6,2.4),a,jerk,dt)
        requested = np.array([0.,0.,0.,2.4,.6,-2.4])*(1 if i<300 else -1)
        prior = np.clip(prior+np.clip(requested-prior,-a*dt,a*dt),lo,hi)
        v = filt.update(i*dt,prior,MIT_EXPIRY_S)
        q += .5*dt*(v+speed)
        speed = v
        brake = MitBrake(q,v,a,jerk)
        stopped,_ = brake.sample(brake.duration)
        assert np.all(abs(stopped+MIT_EXPIRY_S*v)<limits)
    assert q[3]<-1. and q[4]<-.1 and q[5]>1.


def test_depth_ray_cache_matches_native_camera_and_refreshes_on_calibration_change():
    from types import SimpleNamespace
    from scripts.task.common.aruco import Camera
    from scripts.task.visual_servo.aruco_detector import camera_from_info
    info = SimpleNamespace(width=64,height=48,k=[54.,0.,32.,0.,54.,24.,0.,0.,1.],
                           d=[.01,-.02,.001,0.,.003],distortion_model='plumb_bob')
    cache = {}
    dc = camera_from_info(info,cache,'depth')
    assert dc is camera_from_info(info,cache,'depth')
    native = Camera(64,48,dc.matrix,dc.distortion)
    for pixels in (np.array([[0,0],[63,47],[30,32]]), np.array([[.1,2.1]]), np.array([[-2,1]])):
        np.testing.assert_allclose(dc.rays(pixels),native.rays(pixels),atol=1e-14)
    info.k[0] += 1.
    assert camera_from_info(info,cache,'depth') is not dc
    info.d[0] = np.nan
    with pytest.raises(ValueError):
        camera_from_info(info,cache,'depth')


def test_endpoint_delay_ignores_inactive_intervals(tmp_path):
    import json
    from scripts.task.visual_servo.response_report import endpoint_delay
    t = np.arange(0.,4.,.01)
    v = np.sin(t[:,None]*np.arange(1.,7.)*2.)
    q = np.cumsum(v,axis=0)*.01
    records = [dict(stamp=s,positions=p.tolist(),velocities=x.tolist(),
                    topic='control/mit_reference',generation=i//10) for i,(s,p,x) in enumerate(zip(t,q,v))]
    path = tmp_path/'execution_endpoint.jsonl'
    path.write_text(''.join(json.dumps(r)+'\n' for r in records))
    result = endpoint_delay(tmp_path,t,q,t,v,np.zeros(len(t)))
    assert all(x is None for x in result['jog_to_mit'].values())
    for r in records:
        r['generation'] = 1
    path.write_text(''.join(json.dumps(r)+'\n' for r in records))
    result = endpoint_delay(tmp_path,t,q,t,v,np.zeros(len(t)))
    assert all(x['delay_ms']<=10 for x in result['jog_to_mit'].values())
