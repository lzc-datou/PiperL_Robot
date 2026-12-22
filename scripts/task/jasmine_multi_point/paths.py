"""Filesystem layout shared by the ROS task and its standalone Python workers."""

from pathlib import Path

TASK = Path(__file__).resolve().parent
ROOT = TASK.parents[2]
CONFIG = TASK / 'config'
OUTPUT = ROOT / 'outputs/tasks' / TASK.name
ASSETS = OUTPUT / 'assets'
