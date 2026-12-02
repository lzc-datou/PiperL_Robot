"""Expose the PiPER-L tool description through the official MoveIt launch files."""

import errno
import hashlib
import os
from pathlib import Path
import tempfile

from ament_index_python.packages import get_package_prefix


PACKAGE = 'agx_arm_moveit'
DESCRIPTION_FILES = ('agx_arm.urdf.xacro', 'agx_arm.srdf.xacro')
UPSTREAM_CONFIG_PREFIX = 'upstream_'
MOVEIT_BUILDER = '_moveit_config_builder.py'


def prepare_overlay(root: Path) -> Path:
    upstream = Path(get_package_prefix(PACKAGE))
    upstream_share = upstream / 'share' / PACKAGE
    upstream_config = upstream_share / 'config'
    tool_config = root / 'config/terminal_connector'
    for name in DESCRIPTION_FILES:
        if not (tool_config / name).is_file() or not (upstream_config / name).is_file():
            raise FileNotFoundError(f'Missing tool or AGX MoveIt description: {name}')

    upstream_files = sorted(upstream_share.iterdir())
    upstream_configs = sorted(upstream_config.iterdir())
    upstream_launch = upstream_share / 'launch'
    launch_files = sorted(p for p in upstream_launch.rglob('*') if p.is_file() and p.suffix != '.pyc')
    inputs = ['3', str(upstream), str(tool_config), *(p.name for p in upstream_files + upstream_configs),
              *(str(p.relative_to(upstream_share)) for p in launch_files)]
    fingerprint = hashlib.sha256('\0'.join(inputs).encode()).hexdigest()[:16]
    cache = root / 'outputs/terminal_connector/moveit_overlay'
    cache.mkdir(parents=True, exist_ok=True)
    overlay = cache / fingerprint
    if overlay.is_dir():
        return overlay

    with tempfile.TemporaryDirectory(dir=cache) as directory:
        staging = Path(directory) / 'prefix'
        share = staging / 'share' / PACKAGE
        config = share / 'config'
        config.mkdir(parents=True)
        for path in upstream_files:
            if path not in (upstream_config, upstream_launch):
                (share / path.name).symlink_to(path)
        # ros2 launch searches directories without following directory symlinks.
        for path in launch_files:
            target = share / path.relative_to(upstream_share)
            target.parent.mkdir(parents=True, exist_ok=True)
            if path == upstream_launch / MOVEIT_BUILDER:
                target.with_name('_upstream_moveit_config_builder.py').symlink_to(path)
                target.symlink_to(root / 'scripts/piperl/moveit_config_builder.py')
            else:
                target.symlink_to(path)
        for path in upstream_configs:
            name = UPSTREAM_CONFIG_PREFIX + path.name if path.name in DESCRIPTION_FILES else path.name
            (config / name).symlink_to(path)
        for name in DESCRIPTION_FILES:
            (config / name).symlink_to(tool_config / name)
        (config / 'terminal_connector').symlink_to(tool_config)
        (staging / 'lib').symlink_to(upstream / 'lib')
        package_index = Path('share/ament_index/resource_index/packages')
        (staging / package_index).mkdir(parents=True)
        (staging / package_index / PACKAGE).symlink_to(upstream / package_index / PACKAGE)
        try:
            staging.rename(overlay)
        except OSError as exc:
            if exc.errno not in (errno.EEXIST, errno.ENOTEMPTY) or not overlay.is_dir():
                raise
    return overlay


if __name__ == '__main__':
    print(prepare_overlay(Path(__file__).resolve().parents[2]))
