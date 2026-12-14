"""Causal offline comparison on fixed-normal simulation exposures. No actuator I/O."""
import argparse
import json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from scripts.task.visual_servo.observation import WorkpointMotion


class KalmanCandidate:
    """Three independent constant-acceleration filters with common innovation weighting."""

    def __init__(self, cfg):
        self.cfg = cfg
        self.last = None

    def update(self, now, p):
        if self.last is None or not 0. < now-self.last <= self.cfg['max_age_s']:
            self.last = now
            self.x = np.vstack((p, np.zeros((2, 3))))
            self.cov = np.diag([.00025, .01, .1])**2
            return self.x
        dt = now-self.last
        self.last = now
        f = np.array([[1., dt, .5*dt**2], [0., 1., dt], [0., 0., 1.]])
        g = np.array([dt**3/6., dt**2/2., dt])
        self.x = f @ self.x
        self.cov = f @ self.cov @ f.T + .25**2*np.outer(g, g)
        delta = p-self.x[0]
        var = max(.00025**2, float(delta @ delta)/16.-self.cov[0, 0])
        k = self.cov[:, 0]/(self.cov[0, 0]+var)
        self.x += k[:, None]*delta
        self.cov -= np.outer(k, self.cov[0])
        return self.x


def compare(directory):
    metadata = json.loads((directory/'combined.json').read_text())
    if metadata['tilt_amplitude_deg'] != 0.:
        raise ValueError('需要固定法向的横移试验')
    cfg = json.loads((directory/'configuration.json').read_text())['visual']
    cfg['feedforward_gain'] = cfg.get('mit_feedforward_gain', 1.)
    motion = WorkpointMotion(cfg)
    kalman = KalmanCandidate(cfg)
    reference = np.loadtxt(directory/'combined_reference.csv', delimiter=',', skiprows=1)
    initial = next(x['feedback_tcp_pose'] for line in (directory/'control_ticks.jsonl').open()
                   if (x := json.loads(line)).get('feedback_tcp_pose'))
    axis = Rotation.from_quat(initial[3:]).as_matrix()[:, 1]
    start, end = reference[[0, -1], 0]
    errors = {'polynomial': [], 'kalman': [], 'hold': []}
    for line in (directory/'tracking.jsonl').open():
        row = json.loads(line)
        if row.get('event') != 'tracking_sample':
            continue
        t = row['stamp']
        p = np.asarray(row['raw_center_m'])
        pos, speed = motion.update(t, p, np.asarray(row['center_m']))
        state = kalman.update(t, p)
        # Future reference is read only for scoring after both estimators have updated.
        dt = .06
        if start <= t < end-dt:
            desired = reference[np.searchsorted(reference[:,0], t+dt, side='right')-1, 1]
            points = dict(polynomial=pos+dt*speed+.5*dt**2*motion.acceleration,
                          kalman=np.array([1., dt, .5*dt**2]) @ state, hold=p)
            for key, point in points.items():
                errors[key].append(abs((point-initial[:3]) @ axis-desired)*1000)
    return {k: dict(zip(('median_mm','p95_mm','peak_mm'), np.percentile(v, [50,95,100]))) for k,v in errors.items()}


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directories', nargs='+', type=Path)
    print(json.dumps({d.name: compare(d) for d in parser.parse_args().directories}, indent=2))
