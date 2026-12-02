"""Translate baseline settings into official launch arguments; no custom control."""
import os
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from scripts.piperl.deployment import load_driver_config
from scripts.piperl.robot_model import driver_effector_type


def launch_arguments(mode, settings, extra):
    arguments = {key: str(value).lower() if isinstance(value, bool) else str(value)
                 for key, value in settings.items()}
    if mode == 'moveit':
        arguments.update(follow='true', auto_control_gate='false')
    else:
        arguments['control_enabled'] = 'true'
    options = []
    for value in extra:
        key, separator, parameter = value.partition(':=')
        if separator:
            arguments[key] = parameter
        else:
            options.append(value)
    effector = arguments['effector_type']
    arguments['effector_type'] = driver_effector_type(arguments['arm_type'], effector)
    if mode == 'moveit':
        # The official parent accepts only hardware types. Its MoveIt child
        # reads the project selection from this private launch configuration.
        arguments['piperl_real_effector_type'] = effector
    return [*(f'{key}:={value}' for key, value in arguments.items()), *options]


def main():
    mode = sys.argv[1]
    if mode not in ('driver', 'moveit'):
        raise SystemExit('Expected driver or moveit')
    try:
        arguments = launch_arguments(mode, load_driver_config(), sys.argv[2:])
    except ValueError as exc:
        raise SystemExit(str(exc)) from exc
    name = 'start_single_agx_arm_moveit.launch.py' if mode == 'moveit' else 'start_single_agx_arm.launch.py'
    command = [sys.executable, '/opt/ros/jazzy/bin/ros2', 'launch', 'agx_arm_ctrl', name, *arguments]
    print('Official launch:', ' '.join(command[2:]), flush=True)
    os.execv(sys.executable, command)


if __name__ == '__main__':
    main()
