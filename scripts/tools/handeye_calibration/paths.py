"""Storage shared by the hand-eye tool and its consumers."""
from pathlib import Path


RESULT_ROOT = Path(__file__).resolve().with_name('results')
PREVIEW_ROOT = RESULT_ROOT / 'preview'


def result_directory(value):
    path = Path(value)
    if path.is_absolute() or len(path.parts) != 1 or path.exists():
        return path.resolve()
    # A session name may be used in place of its full directory.
    return (RESULT_ROOT / path).resolve()
