"""Verify upstream pins and the exact project patches, optionally installing them."""
import argparse
import json
from pathlib import Path
import subprocess

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--apply', action='store_true', help='apply missing patches to clean pinned checkouts')
args = parser.parse_args()
root = Path(__file__).resolve().parents[2]
manifest = json.loads((root / 'config/source_versions.json').read_text())
for repo in manifest['repositories']:
    command = ['git', '-C', str(root / repo['path'])]
    actual = subprocess.check_output(command + ['rev-parse', 'HEAD'], text=True).strip()
    if actual != repo['commit']:
        raise SystemExit(f"Commit mismatch: {repo['name']}")
    diff = command + ['diff', '--no-color', '--no-ext-diff', '--no-renames', '--full-index', '--ignore-submodules=dirty', 'HEAD']
    changes = subprocess.check_output(diff)
    patch = root / repo['patch'] if 'patch' in repo else None
    expected = patch.read_bytes() if patch else b''
    if args.apply and patch and not changes:
        subprocess.run(command + ['apply', str(patch)], check=True)
        changes = subprocess.check_output(diff)
    if changes != expected:
        raise SystemExit(f"Source differs from pinned revision and declared patches: {repo['name']}")
    print(f"{repo['name']}: {actual} ({patch.name if patch else 'clean'})")
