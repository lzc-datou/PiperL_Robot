"""Payload feedback replay and mock SocketCAN. Never open a physical socket."""

import math
from pathlib import Path
import socket
import struct
import tempfile
import unittest
from unittest.mock import patch

from scripts.tools.payload_identification.can_data import candump, frames_to_samples, live


def health(t=1.0, mode=6):
    yield t, 0x2A1, bytes([1, 0, mode, 0, 1, 0, 0, 0])
    for i in range(6):
        yield t, 0x261 + i, bytes.fromhex('00F0002925400000')


def measurements(t=1.0):
    for i in range(3):
        yield t, 0x2A5 + i, struct.pack('>ii', 1000 * i, -90234 - i)
    for i in range(6):
        yield t + 0.001, 0x251 + i, struct.pack('>hhi', -10 * i, 1000 - 300 * i, 123456)


class PayloadFrameTests(unittest.TestCase):
    def test_standard_log_signed_values_and_time_units(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'input.log'
            rows = [*health(), *measurements()]
            path.write_text(
                '(1.000000) can0 151#010632AD00000000\n'
                + ''.join(f'({t:.6f}) can0 {i:03X}#{data.hex()}\n' for t, i, data in rows)
            )
            with patch('socket.socket', side_effect=AssertionError('offline only')):
                frames = list(candump(path))
            self.assertEqual(frames, rows)
            (sample,) = frames_to_samples(frames)
            self.assertTrue(sample['valid'])
            self.assertEqual(sample['t'], 1.001)
            self.assertEqual(sample['mode'], 6)
            self.assertAlmostEqual(sample['q'][1], math.radians(-90.234))
            self.assertAlmostEqual(sample['q'][4], math.radians(2))
            self.assertEqual(sample['current'][-1], -0.5)
            self.assertEqual(sample['speed'][1], -0.01)
            self.assertEqual(sample['reason'], '')

    def test_bad_line_or_mixed_channels_rejected(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'input.log'
            for row in ('(1.1) can0 2A1#1234', '(1.1) can1 251#0000FFBE00000000', 'bad line'):
                path.write_text('(1.0) can0 2A1#0100010000000000\n' + row + '\n')
                with self.assertRaisesRegex(ValueError, ':2'):
                    list(candump(path))

    def test_all_measurements_required_again_even_at_rest(self):
        second = list(measurements(1.010))
        first = [*health(), *measurements()]
        self.assertEqual(len(list(frames_to_samples([*first, *second[:-1]]))), 1)
        self.assertEqual([s['valid'] for s in frames_to_samples([*first, *second])], [True, True])
        missing = [*first, *second[:-1], *list(measurements(1.020))[:-1], *health(1.034)]
        self.assertIn('0x256', list(frames_to_samples(missing))[-1]['reason'])

    def test_bad_time_or_timeout_breaks_and_requires_fresh_health(self):
        for gap in (
            (1.001, 0x251, bytes(8)),
            (float('nan'), 0x251, bytes(8)),
            (1.0005, 0x2A1, bytes(8)),
            (1.002, None, None),
            (1.2, None, None),
        ):
            with self.subTest(gap=gap):
                rows = list(
                    frames_to_samples(
                        [*health(), *measurements(), gap, *health(1.21), *measurements(1.21)]
                    )
                )
                self.assertTrue(rows[0]['valid'] and rows[-1]['valid'])
                self.assertFalse(rows[1]['valid'])
                self.assertEqual(rows[1]['q'], [])
                self.assertTrue(rows[1]['reason'])
                self.assertTrue(math.isfinite(rows[1]['t']))
        batch = [*health(), *measurements()]
        self.assertEqual(sum(s['valid'] for s in frames_to_samples(batch + batch)), 1)

    def test_incomplete_or_skewed_measurements_do_not_count(self):
        frames = list(measurements())
        frames[-1] = (1.013, *frames[-1][1:])
        (sample,) = frames_to_samples([*health(), *frames])
        self.assertFalse(sample['valid'])
        self.assertIn('同步', sample['reason'])
        samples = list(frames_to_samples([*health(), *measurements(), *measurements(1.1)]))
        self.assertFalse(samples[-1]['valid'])

    def test_stale_enable_and_controller_rejected_while_measurements_continue(self):
        for stale in (0x2A1, 0x264):
            rows = [*health(), *measurements()]
            for i in range(1, 24):
                t = 1.0 + i * 0.01
                rows.extend(f for f in health(t) if f[1] != stale)
                rows.extend(measurements(t))
            last = list(frames_to_samples(rows))[-1]
            self.assertFalse(last['valid'])
            self.assertIn(f'{stale:03X}', last['reason'])

    def test_fault_teaching_disabled_and_mode_change_break_windows(self):
        for identifier, data in (
            (0x2A1, '0101060000000000'),
            (0x2A1, '0100060000000040'),
            (0x2A1, '0100060100000000'),
            (0x2A1, '0000060000000000'),
            (0x2A1, '0100FF0000000000'),
            (0x263, '0000000000410000'),
            (0x264, '0000000000000000'),
        ):
            rows = [
                *health(),
                *measurements(),
                (1.005, identifier, bytes.fromhex(data)),
                *measurements(1.010),
                *health(1.02),
                *measurements(1.020),
            ]
            result = list(frames_to_samples(rows))
            self.assertTrue(result[0]['valid'] and result[-1]['valid'])
            self.assertTrue(result[1:-1])
            self.assertTrue(all(not r['valid'] for r in result[1:-1]))
        result = list(
            frames_to_samples([*health(), *measurements(), *health(1.01, mode=1), *measurements(1.01)])
        )
        self.assertEqual([(s['valid'], s['mode']) for s in result], [(True, 6), (False, 1), (True, 1)])


class LiveTests(unittest.TestCase):
    def test_receive_only_filtered_kernel_timestamp_and_timeout(self):
        stamp = [
            (
                socket.SOL_SOCKET,
                getattr(socket, 'SO_TIMESTAMPNS', 35),
                struct.pack('@ll', 20, 25_000_000),
            )
        ]

        def packet(i, size=8):
            return struct.pack('=IB3x8s', i, size, bytes(8)), stamp, 0, None

        with patch('socket.socket') as create, patch('time.time', return_value=20.030):
            rx = create.return_value.__enter__.return_value
            rx.recvmsg.side_effect = [
                packet(0x151),
                packet(0x251 | socket.CAN_EFF_FLAG),
                packet(0x251, 7),
                packet(0x253),
                socket.timeout(),
            ]
            iterator = live('mock0')
            self.assertEqual(next(iterator), (20.025, 0x253, bytes(8)))
            self.assertEqual(next(iterator), (20.030, None, None))
            iterator.close()
            create.assert_called_once_with(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
            rx.bind.assert_called_once_with(('mock0',))
            level, kind, filters = rx.setsockopt.call_args_list[0].args
            self.assertEqual((level, kind), (socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER))
            ids = [0x2A1, 0x2A5, 0x2A6, 0x2A7, *range(0x251, 0x257), *range(0x261, 0x267)]
            self.assertCountEqual(struct.iter_unpack('=II', filters), [(i, 0xC00007FF) for i in ids])
            self.assertTrue(
                all(
                    call[0] in {'setsockopt', 'settimeout', 'bind', 'recvmsg'}
                    for call in rx.method_calls
                )
            )
            create.return_value.__exit__.assert_called_once()

    def test_queued_old_measurements_are_not_retimestamped(self):
        with patch('socket.socket') as create, patch('time.time', return_value=22.0):
            rx = create.return_value.__enter__.return_value
            stamp = [
                (socket.SOL_SOCKET, getattr(socket, 'SO_TIMESTAMPNS', 35), struct.pack('@ll', 20, 0))
            ]
            rx.recvmsg.return_value = struct.pack('=IB3x8s', 0x251, 8, bytes(8)), stamp, 0, None
            iterator = live('mock0')
            self.assertEqual(next(iterator), (22.0, None, None))
            iterator.close()


if __name__ == '__main__':
    unittest.main()
