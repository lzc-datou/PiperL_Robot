from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from scripts.tools.gamepad_control.teach_points import TeachPoint, degree_fields, load_points, update_point


class TeachPointsTests(unittest.TestCase):
    def test_rename_overwrite_and_delete_reject_stale_edits(self):
        with TemporaryDirectory() as directory:
            path = Path(directory) / 'points.yaml'
            original = TeachPoint('P1', (0.,) * 6, '2026-12-03')
            update_point(path, 'real', None, original)
            with self.assertRaises(ValueError):
                update_point(path, 'real', None, replace(original, name='p1'))
            update_point(path, 'sim', None, original)
            changed = replace(original, name='起点', joints_rad=(.1,) * 6)
            update_point(path, 'real', original, changed)
            with self.assertRaises(ValueError):
                update_point(path, 'real', original, None)
            self.assertEqual(load_points(path, 'real'), [changed])
            update_point(path, 'real', changed, None)
            self.assertEqual(load_points(path, 'real'), [])
            self.assertEqual(load_points(path, 'sim'), [original])

    def test_invalid_measurement_is_rejected(self):
        for angles in ([0.] * 5, [float('nan')] * 6):
            with self.assertRaises(ValueError):
                TeachPoint('起点', angles, '2026-12-03')

    def test_degree_paste_format(self):
        self.assertEqual(degree_fields('[1, 2, 3, 4, 5, 6]'), list('123456'))
        self.assertEqual(degree_fields('1 2 3\n4 5 6'), list('123456'))
        for text in ('1 2 3', '1 2 NaN 4 5 6', '1 2 3 4 5 6 7', '1,,2,3,4,5,6'):
            with self.assertRaises(ValueError):
                degree_fields(text)
