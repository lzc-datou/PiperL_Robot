"""Select a CPU renderer only when hardware acceleration is unavailable."""
import os
import subprocess


def software_renderer():
    """Honor overrides. Only choose a software fallback for a confirmed Mesa CPU renderer."""
    if 'LIBGL_ALWAYS_SOFTWARE' in os.environ:
        return os.environ['LIBGL_ALWAYS_SOFTWARE'].lower() in ('1', 'true')
    try:
        info = subprocess.run(['glxinfo', '-B'], capture_output=True, timeout=2., check=True)
    except (OSError, subprocess.SubprocessError):
        return False
    return any(line.startswith(b'OpenGL renderer string:') and
               (b'llvmpipe' in line or b'softpipe' in line) for line in info.stdout.splitlines())


def paired_robots(display):
    """Render target and feedback from one sample using the servo RViz plugin."""
    items = display['Visualization Manager']['Displays'][0]['Displays']
    items[:] = [d for d in items if not d['Class'].endswith(('/RobotModel', '/TargetGhostDisplay'))]
    items.append({'Class': 'piper_servo_tracking/SimTrackingDisplay',
                  'Name': '仿真目标与同刻反馈', 'Enabled': True, 'Value': True})


def tracking_camera(display):
    display['Visualization Manager']['Views']['Current'].update(
        {'Distance': 1.1, 'Focal Point': {'X': .235, 'Y': 0., 'Z': .27}, 'Pitch': .22, 'Yaw': 1.32})
