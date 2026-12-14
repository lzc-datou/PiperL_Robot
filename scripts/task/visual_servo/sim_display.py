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
