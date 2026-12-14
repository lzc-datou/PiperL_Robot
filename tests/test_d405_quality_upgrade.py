"""D405 screening, group statistics and bounded archive regressions. No hardware."""
from concurrent.futures import Future
import csv
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

import numpy as np
import yaml

from scripts.tools.d405_depth_accuracy.geometry import CORNERS, METHODS, Estimate, Frame
from scripts.tools.d405_depth_accuracy.quality import frame_quality, reanalyze, reference_geometry
from scripts.tools.d405_depth_accuracy.report import RunReport, probe_statistics, summarize
from scripts.tools.d405_depth_accuracy.run import read_config
from scripts.tools.d405_depth_accuracy.window import LiveWindow


REFERENCE = np.array([[0., 0., 0.], [60., 0., 0.], [60., 60., 0.], [0., 60., 0.]])
CONFIG = Path(__file__).resolve().parents[1] / 'scripts/tools/d405_depth_accuracy/config/experiment.yaml'


def observation(stamp=1):
    estimates = {method: Estimate('ok', (REFERENCE + [1., 2., 3.]) / 1000,
                                  camera_points_m=(REFERENCE + [1., 2., 3.]) / 1000)
                 for method in METHODS}
    return Frame(stamp, stamp, estimates, pose_valid=True, feedback_pose=np.eye(4),
                 camera_reference_mm=REFERENCE.copy())


def raw_image():
    return NS(height=1, width=2, step=2, data=bytes(2), encoding='mono8', is_bigendian=False,
              header=NS(frame_id='camera')), None, np.eye(4)


class QualityTests(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)

    def report(self, count=1):
        report = RunReport(self.root, {'config': {'marker_id': 100}}, REFERENCE.copy(), count, 10.)
        self.addCleanup(report.close)
        report.start()
        return report

    def test_arbitrary_plane_and_geometry_warnings(self):
        tilted = REFERENCE[:, (2, 0, 1)] + [10., -20., 30.]
        self.assertEqual(reference_geometry(tilted, 60)['warnings'], [])
        self.assertIn('边长偏差超过 2%', reference_geometry(tilted, 80)['warnings'])
        tilted[1, 0] += 10.
        self.assertIn('离面偏差超过 1 mm', reference_geometry(tilted, 60)['warnings'])

    def test_config_rejects_inverted_br_bl_and_degenerate_shapes(self):
        data = yaml.safe_load(CONFIG.read_text())
        path = self.root / 'reference.yaml'
        for indices in ([0, 1, 3, 2], [0, 1, 1, 2]):
            coords = REFERENCE[indices].tolist()
            path.write_text(yaml.safe_dump(dict(marker_id=data['marker_id'], units='mm', frame_id='base_link',
                                                 corners=dict(zip(CORNERS, coords)))))
            with self.assertRaises(ValueError):
                read_config(CONFIG, path)
        for wrong in (np.arange(12).reshape(4, 3), [REFERENCE[0], REFERENCE[1], [2, 3, 0], REFERENCE[3]]):
            with self.assertRaises(ValueError):
                reference_geometry(wrong, 60)

    def test_probe_counts_keep_outlier_and_report_physical_line(self):
        probe = self.root / 'probe_samples.csv'
        header = 'corner,sample,x_mm,y_mm,z_mm\n'
        probe.write_text(header)
        self.assertEqual(probe_statistics(probe, REFERENCE), {})
        probe.write_text(header + 'TL,1,0,0,0\nTR,1,1,1,1\nTL,2,0,0,0\nTL,3,0,0,0\nTL,4,9,0,0\n')
        result = probe_statistics(probe, REFERENCE)
        self.assertEqual(result['TL']['suspect_rows'], [6])
        self.assertEqual(result['TL']['samples'], 4)
        self.assertEqual(result['TL']['mean_xyz_mm'][0], 2.25)
        self.assertIsNone(result['TR']['std_xyz_mm'])

    def test_complete_is_not_a_validity_guarantee(self):
        report = self.report()
        frame = Frame(1, None, {key: Estimate('tag_missing') for key in METHODS})
        label = report.record(frame, report.started_at)
        self.assertIn('无可用测量', label)
        self.assertIn('tag_missing', label)
        group = yaml.safe_load((report.directory / 'run.yaml').read_text())['groups'][0]
        self.assertEqual(group['status'], 'complete')
        self.assertEqual(group['quality'], 'no_measurements')
        self.assertEqual(group['counts']['depth_all'], 0)
        with (report.directory / 'summary.csv').open(encoding='utf-8-sig') as stream:
            rows = list(csv.DictReader(stream))
        self.assertEqual(len(rows), 16)
        self.assertTrue(all(row['group_quality'] == 'no_measurements' and row['error_rmse_mm'] == ''
                            for row in rows))

    def test_without_pose_camera_comparison_survives(self):
        frame = Frame(1, 1, {m: Estimate('pose_gap', camera_points_m=REFERENCE / 1000) for m in METHODS})
        quality = frame_quality([frame])
        self.assertEqual(quality['counts']['depth_camera'], 1)
        self.assertEqual(quality['counts']['paired_all'], 0)
        self.assertEqual(quality['counts']['pose_valid'], 0)
        all_row, paired = list(summarize(1, 'complete', [frame], REFERENCE))[:2]
        self.assertEqual(all_row['vs_pnp_frames'], 1)
        self.assertEqual(all_row['camera_valid_frames'], 0)
        self.assertEqual(paired['vs_pnp_frames'], 0)
        self.assertNotIn('camera_rmse_mm', all_row)

    def test_valid_group_motion_and_axis_errors(self):
        report = self.report(2)
        first, second = observation(), observation(2)
        second.feedback_pose[0, 3] += .0007
        self.assertIsNone(report.record(first, report.started_at))
        self.assertIn('组内位姿变化较大', report.record(second, report.started_at))
        group = report.metadata['groups'][0]
        self.assertAlmostEqual(group['pose_drift_mm'], .7)
        self.assertEqual(group['counts']['paired_all'], 2)
        with (report.directory / 'summary.csv').open(encoding='utf-8-sig') as f:
            row = next(csv.DictReader(f))
        self.assertAlmostEqual(float(row['camera_bias_z_mm']), 3)
        self.assertAlmostEqual(float(row['error_rmse_mm']), np.sqrt(14))
        self.assertEqual(row['camera_valid_frames'], '2')

    def test_corner_counts_are_not_a_same_frame_intersection(self):
        report = self.report(2)
        for n in (0, 1):
            frame = observation(n + 1)
            depth = frame.estimates['depth']
            depth.points_m[n::2] = np.nan
            depth.status = 'local_partial'
            report.record(frame, report.started_at)
        group = report.metadata['groups'][0]
        self.assertEqual(group['quality'], 'partial')
        self.assertEqual(group['counts']['paired_all'], 0)
        details = report.directory / 'corners.csv'
        original = details.read_bytes()
        output = self.root / 'reanalysis.csv'
        reanalyze(report.directory, output)
        with output.open(encoding='utf-8-sig') as f:
            paired = [row for row in csv.DictReader(f) if row['population'] == 'paired']
        self.assertEqual(len(paired), 8)
        self.assertTrue(all(row['paired_all'] == '0' and row['valid_frames'] == '1' for row in paired))
        self.assertEqual(original, details.read_bytes())
        with self.assertRaises(FileExistsError):
            reanalyze(report.directory, output)
        details.write_bytes(original + original.splitlines(keepends=True)[1])
        with self.assertRaisesRegex(ValueError, '重复'):
            reanalyze(report.directory, self.root / 'invalid.csv')
        self.assertFalse((self.root / 'invalid.csv').exists())

    def test_expired_group_does_not_accept_late_frame(self):
        report = self.report()
        report.started_at -= report.timeout_s + 1.
        self.assertIn('timeout', report.record(observation(), report.started_at))
        self.assertEqual(report.metadata['groups'][0]['frames'], 0)

    def test_storage_failure_does_not_submit_an_extra_frame(self):
        report = self.report(2)
        failed = Future()
        failed.set_exception(OSError('disk full'))
        with patch.object(report._raw_writer, 'submit', return_value=failed) as submit:
            report.record(observation(), report.started_at, raw_image())
            label = report.record(observation(2), report.started_at, raw_image())
            self.assertEqual(submit.call_count, 1)
        self.assertIn('disk full', label)
        self.assertEqual(report.metadata['groups'][0]['status'], 'storage_error')
        self.assertEqual(report.raw_pending_bytes, 0)

    def test_queue_limit_and_low_disk_then_next_group(self):
        report = self.report()
        with patch('scripts.tools.d405_depth_accuracy.report.shutil.disk_usage', return_value=NS(free=1)):
            self.assertIn('存储空间不足', report.record(observation(), report.started_at, raw_image()))
        report.start()
        with patch('scripts.tools.d405_depth_accuracy.report.MAX_RAW_BYTES', 1):
            self.assertIn('待写原始图像', report.record(observation(), report.started_at, raw_image()))
        report.start()
        self.assertIn('complete', report.record(observation(), report.started_at, raw_image()))
        self.assertEqual([g['raw_saved'] for g in report.metadata['groups']], [0, 0, 1])
        self.assertTrue((report.directory / 'raw/group_003/0001.npz').exists())

    def test_slow_writer_bounded_queue(self):
        report = self.report(10)
        future = Mock()
        future.done.return_value = False
        with patch.object(report._raw_writer, 'submit', return_value=future) as submit:
            for n in range(8):
                self.assertIsNone(report.record(observation(n + 1), report.started_at, raw_image()))
            self.assertIn('8/8', report.storage_status())
            self.assertIn('写入积压', report.record(observation(9), report.started_at, raw_image()))
            self.assertEqual(submit.call_count, 8)
            self.assertEqual(report.metadata['groups'][0]['status'], 'storage_error')

    def test_draw_rejection_does_not_refresh_display_age(self):
        win = object.__new__(LiveWindow)
        win.view, win.picture, win.caption = Mock(), Mock(), Mock()
        win.view.winfo_width.return_value = win.view.winfo_height.return_value = 1
        win.redraw_at, win.image, win.last_caption = 0, None, None
        win.marker_id = 582
        frame = observation()
        report = NS(metadata={'config': {'depth': {'method': 'local_plane'}}}, started_at=None)
        with patch('scripts.tools.d405_depth_accuracy.window.tk.PhotoImage'), patch(
                'scripts.tools.d405_depth_accuracy.window.time.monotonic', return_value=10.) as clock:
            win.draw(raw_image()[0], frame, report)
            clock.return_value = 10.1
            win.draw(NS(encoding='invalid'), observation(2), report)
            win.status(report, frame, '', received_at=10.09)
            self.assertIn('画面已暂停', win.last_caption)
            self.assertIn('画面帧龄 0.10', win.last_caption)
            self.assertIn('接收帧龄 0.01', win.last_caption)
            clock.return_value = 11.
            win.draw(raw_image()[0], frame, report)
            win.status(report, frame, '', received_at=11.)
            self.assertIn('画面帧龄 1.00', win.last_caption)
