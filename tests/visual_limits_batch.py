"""Serial A-H image simulation only, with a separate immutable input per run."""
import argparse
import json
import os
import subprocess
import sys
from datetime import datetime
from pathlib import Path

import numpy as np
import yaml

from tests.visual_s2r import CONFIG, OUTPUT, ROOT, profile, results, meets_three_mm

FACTORS = dict(A=(1,1,1), B=(2,1,1), C=(1,2,1), D=(1,4,1),
               E=(1,1,2), F=(1,2,2), G=(1,4,4), H=(2,4,4))
CASES = ('combined', 'translate', 'reversal', 'tilt', 'stress', 'micro', 'still')


def prepare(folder, group, case):
    speed, tcp, joint = FACTORS[group]
    visual = profile(case, 'combined' if case in ('combined', 'stress') else case)
    visual['joint_filter'] = 'boxcar'  # Reproduce the original A-H velocity filter.
    servo = yaml.safe_load(Path(visual['servo_config']).read_text())
    control = yaml.safe_load((CONFIG/'control_velocity.yaml').read_text())
    shared = yaml.safe_load((CONFIG/'control_common.yaml').read_text())
    for key, factor in [('linear_speed_mps', speed), ('angular_speed_deg_s', speed),
                        ('linear_acceleration_mps2', tcp), ('angular_acceleration_deg_s2', tcp)]:
        visual[key] = shared[key]*factor
    control.update(linear_speed=.30*speed, angular_speed=1.50*speed)
    # Reproduce the original A-H matrix independently of current task defaults.
    servo.update(joint_speed=2.4, joint_acceleration=1.5*joint)
    visual.update(servo_config=str(folder/'servo.yaml'), sim_velocity_config=str(folder/'velocity.yaml'))
    for name, data in [('servo',servo), ('velocity',control), ('visual',visual)]:
        (folder/(name+'.yaml')).write_text(yaml.safe_dump(data))
    return folder/'visual.yaml'


def run(folder, group, case):
    folder.mkdir()
    path = prepare(folder, group, case)
    with (folder/'run.log').open('w') as log:
        proc = subprocess.run([sys.executable, '-m', 'tests.visual_demo', '--input', 'image',
                               '--config', str(path), '--cycles', '1', '--speed-scale', '0.5'],
                              cwd=ROOT, stdout=log, stderr=subprocess.STDOUT)
    found = [m.parent for m in OUTPUT.glob('*_sim_d94_*/demo_reference.json')
             if json.loads(m.read_text()).get('config') == str(path)]
    if len(found) != 1:
        return dict(error='missing unique session')
    session = found[0]
    if proc.returncode:
        return dict(error='demo failed', session=session.name)
    saved = json.loads((session/'configuration.json').read_text())
    a,b,c = FACTORS[group]
    expected = [.3*a,1.5*a,.55*b,np.deg2rad(65)*b]
    actual = [saved['control'][key] for key in ('linear_speed','angular_speed',
                                                'linear_acceleration','angular_acceleration')]
    if not np.allclose(actual, expected) or saved['mode'] != 'sim' or saved['speed_scale'] != .5:
        raise RuntimeError((actual,expected,saved['mode'],saved['speed_scale']))
    row = dict(session=session.name, **results(session))
    row['pass_3mm'] = meets_three_mm(row)
    return row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cases', choices=CASES, nargs='+', default=CASES)
    parser.add_argument('--groups', choices=FACTORS, nargs='+', default=list(FACTORS))
    parser.add_argument('--fill', type=Path, nargs='+', help='仅补跑所列批次中缺失或未生成成绩的组')
    args = parser.parse_args()
    if os.getenv('ROS_DOMAIN_ID') != '94':
        parser.error('仅允许独立仿真域 94')
    root = OUTPUT/'limits'/datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    root.mkdir(parents=True)
    print(root, flush=True)
    rows = {}
    done = {k for batch in args.fill or ()
            for k,v in json.loads((batch/'summary.json').read_text()).items() if 'error' not in v}
    for i,case in enumerate(args.cases):
        order = args.groups[i:]+args.groups[:i]
        for group in order:
            key = group+'_'+case
            if key in done:
                continue
            row = run(root/key,group,case)
            rows[key] = row
            (root/'summary.json').write_text(json.dumps(rows,indent=2,allow_nan=False))
            print(key,row.get('position_max_mm'),row.get('error'),flush=True)
            if len(rows) >= 3 and all('error' in r for r in list(rows.values())[-3:]):
                raise RuntimeError('three consecutive launch failures')
    return int(any('error' in row for row in rows.values()))


if __name__ == '__main__':
    sys.exit(main())
