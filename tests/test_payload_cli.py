"""End-to-end, no physical CAN. Emulate the complete feedback loop and interruption."""

from contextlib import redirect_stderr, redirect_stdout
from io import StringIO
import json
from pathlib import Path
import struct
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

from scripts.tools.payload_identification.model import current_scales, regressor
from scripts.tools.payload_identification.run import main


def feedback(count, mass=0.215, bias=0.0, start=1.0):
    # Random test vectors for offline CAN encoding only.
    rng = np.random.default_rng(16)
    for i in range(count):
        q = rng.integers([-90, 10, -140, -100, -70, -130], [90, 145, -10, 100, 70, 130])
        bare, Y = regressor(np.deg2rad(q))
        current = (bare + Y @ (mass * np.array([1.0, -0.03, -0.04, 0.05]))) / current_scales() + bias
        for k in range(130):
            t = start + i * 2.0 + k * 0.01
            yield t, 0x2A1, bytes([1, 0, 6, 0, 0, 0, 0, 0])
            for n in range(6):
                yield t, 0x261 + n, bytes.fromhex('0000000000400000')
                yield t, 0x251 + n, struct.pack('>hhi', 0, round(current[n] * 1000), 0)
            for n in range(3):
                yield t, 0x2A5 + n, struct.pack('>ii', *(q[2 * n : 2 * n + 2] * 1000))


class CliTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        forbid = patch('socket.socket', side_effect=AssertionError('physical sockets forbidden'))
        forbid.start()
        self.addCleanup(forbid.stop)

    def call(self, name, *args):
        self.dest = self.root / name
        self.log = StringIO()
        with redirect_stdout(self.log), redirect_stderr(self.log):
            return main([*map(str, args), '--output', str(self.dest)])

    def report(self):
        return json.loads((self.dest / 'report.json').read_text())

    def test_replay_and_refit_are_identical_and_preserve_results(self):
        src = self.root / 'frames.log'
        src.write_text(''.join(f'({t:.6f}) can0 {key:X}#{v.hex()}\n' for t, key, v in feedback(14)))
        self.assertEqual(self.call('a', 'replay', src), 0, self.log.getvalue())
        result = self.report()['mit']
        self.assertEqual(result['poses'], 14)
        self.assertAlmostEqual(result['result']['mass_kg'], 0.215, delta=0.001)
        poses = self.dest / 'poses.json'
        self.assertEqual(self.call('b', 'fit', poses), 0)
        self.assertEqual(result, self.report()['mit'])
        self.assertEqual(self.call('b', 'fit', poses), 1)
        self.assertEqual(result, self.report()['mit'])
        self.assertEqual(self.call('c', 'fit', poses, '--reference', poses), 1)
        self.assertEqual(self.call('c', 'fit', poses, '--down-base', '1', '0', '0'), 1)
        self.assertFalse(self.dest.exists())

    def test_mock_collect_checkpoints_and_ends_on_target(self):
        with patch('scripts.tools.payload_identification.run.live', return_value=feedback(16)):
            self.assertEqual(self.call('a', 'collect', '--poses', 12), 0, self.log.getvalue())
        self.assertEqual(self.report()['mit']['poses'], 12)
        self.assertEqual(len(json.loads((self.dest / 'poses.json').read_text())['rows']), 12)

    def test_interrupt_and_permission_error_are_distinct(self):
        def partial():
            yield from feedback(2)
            self.assertTrue((self.dest / 'poses.json').is_file())
            raise KeyboardInterrupt

        with patch('scripts.tools.payload_identification.run.live', return_value=partial()):
            self.assertEqual(self.call('partial', 'collect'), 2)
        self.assertIsNone(self.report()['mit']['result'])
        self.assertEqual(self.report()['mit']['poses'], 2)
        with patch(
            'scripts.tools.payload_identification.run.live', side_effect=PermissionError('blocked')
        ):
            self.assertEqual(self.call('blocked', 'collect'), 1)
        self.assertFalse(self.dest.exists())

    def test_reference_counts_only_matched_poses(self):
        bias = [0.05, -0.12, 0.15, -0.04, -0.08, 0.03]
        with patch(
            'scripts.tools.payload_identification.run.live',
            return_value=feedback(13, mass=0.0, bias=bias),
        ):
            self.assertEqual(self.call('empty', 'collect', '--poses', 13), 2)
        reference = self.dest / 'poses.json'
        with patch(
            'scripts.tools.payload_identification.run.live',
            return_value=feedback(15, bias=bias, start=500.0),
        ):
            self.assertEqual(
                self.call('loaded', 'collect', '--poses', 15, '--reference', reference),
                0,
                self.log.getvalue(),
            )
        mit = self.report()['mit']
        self.assertEqual(mit['poses'], 13)
        self.assertEqual(mit['unmatched'], 0)
        self.assertIn('配对目标降为 13', self.log.getvalue())
        self.assertAlmostEqual(mit['result']['mass_kg'], 0.215, delta=0.001)

    def test_bad_input_writes_no_result(self):
        bad = self.root / 'bad.log'
        bad.write_text('bad line\n')
        self.assertEqual(self.call('a', 'replay', bad), 1)
        self.assertFalse(self.dest.exists())
        self.assertEqual(self.call('a', 'replay', bad, bad), 1)
        self.assertEqual(self.call('a', 'collect', '--seconds', 'nan'), 1)
        self.assertFalse(self.dest.exists())
