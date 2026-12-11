"""Geometry, source-clock, loss and identity regression tests for hover speeds."""
import unittest
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'artifacts/vision-deps'))
import numpy as np

from hover_speed import RoadProjector, SpeedHistory, fit_velocity
from evaluate_hover_speed import associate


class HoverSpeedTests(unittest.TestCase):
    def projector(self):
        matrix = [[0, 0, 1, 10], [0, 1, 0, 20], [-1, 0, 0, 100], [0, 0, 0, 1]]
        return RoadProjector(1000, 1000, 90, matrix, [.01, -.02, 3])

    def test_project_roundtrip_on_sloped_road(self):
        p = self.projector()
        for xy in ([10, 20], [30, 40], [-20, -10]):
            z = .01*xy[0] - .02*xy[1] + 3
            pixel = p.world_to_pixel([*xy, z])
            np.testing.assert_allclose(p.pixel_to_world(pixel), xy, atol=1e-9)

    def test_source_time_and_both_axes(self):
        p = self.projector()
        h = SpeedHistory(window_s=1, min_span_s=.4, max_gap_s=.3)
        row = None
        for t in [100., 100.1, 100.28, 100.5, 100.7]:
            xy = [10 + 3*(t-100), 20 + 4*(t-100)]
            uv = p.world_to_pixel([*xy, .01*xy[0]-.02*xy[1]+3])
            row = h.update(t, [{'track_id': 1, 'bbox': [uv[0]-5, uv[1]-5, uv[0]+5, uv[1]+5]}], p)[0]
        self.assertEqual(row['status'], 'valid')
        self.assertAlmostEqual(row['speed_m_s'], 5, places=8)
        np.testing.assert_allclose(row['velocity_xy_m_s'], [3, 4], atol=1e-8)

    def test_loss_does_not_emit_zero_or_stale_speed(self):
        h, p = SpeedHistory(), self.projector()
        box = {'track_id': 1, 'bbox': [495, 495, 505, 505]}
        for t in [0, .1, .2, .3, .4]:
            rows = h.update(t, [box], p)
        self.assertEqual(rows[0]['status'], 'valid')
        self.assertEqual(h.update(.5, [], p), [])
        row = h.update(.8, [box], p)[0]
        self.assertIsNone(row['speed_m_s'])
        self.assertEqual(row['status'], 'warming_up')

    def test_duplicate_timestamp_is_rejected(self):
        h, p = SpeedHistory(), self.projector()
        h.update(5, [], p)
        with self.assertRaises(ValueError):
            h.update(5, [], p)

    def test_duplicate_truth_assignment_is_impossible(self):
        tracks = [{'bbox': [0, 0, 10, 10]}, {'bbox': [1, 1, 11, 11]}, {'bbox': [30, 30, 40, 40]}]
        vehicles = [{'image_bbox': [0, 0, 10, 10]}, {'image_bbox': [30, 30, 40, 40]}]
        pairs = associate(tracks, vehicles)
        self.assertEqual(len(pairs), 2)
        self.assertEqual(len({v for _, v in pairs}), 2)
        self.assertEqual(associate([{'bbox': [100, 100, 110, 110]}], vehicles), [])

    def test_camera_pose_change_does_not_move_static_car(self):
        h = SpeedHistory()
        for i in range(7):
            p = self.projector()
            p.matrix[:3, 3] += np.array([i*.1, -i*.05, i*.02])
            p.inverse = np.linalg.inv(p.matrix)
            uv = p.world_to_pixel([10, 20, 2.7])
            rows = h.update(i*.1, [{'track_id': 1, 'bbox': [uv[0]-5, uv[1]-5, uv[0]+5, uv[1]+5]}], p)
        self.assertAlmostEqual(rows[0]['speed_m_s'], 0, places=8)

    def test_invalid_projection_and_degenerate_time(self):
        p = RoadProjector(1000, 1000, 90, np.eye(4), [0, 0, -10])
        self.assertIsNone(p.pixel_to_world([500, 500]))
        with self.assertRaises(ValueError):
            fit_velocity([(1, [0, 0]), (1, [1, 0])])


if __name__ == '__main__':
    unittest.main()
