"""Regression checks for visibility, optical depth and missing observations."""
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from inspect_closure_depth import compare, inspect_missing_boundary, rasterize
from structured_light.geometry import Device


class ClosureDepthTest(unittest.TestCase):
    def test_nearest_face_at_pixel_centres_and_camera_translation(self):
        camera = Device(4, 4, np.eye(3), np.eye(4))
        camera.to_world[:3, 3] = [7, 8, 9]
        near = np.array([[0., 0., 2.], [8., 0., 2.], [0., 8., 2.]])
        triangles = np.stack([near * 2, near]) + camera.to_world[:3, 3]
        depth, owners = rasterize(triangles, np.array([4, 8], dtype=np.uint64), camera)
        self.assertEqual((depth[1, 1], owners[1, 1]), (2., 8))
        self.assertTrue(np.isnan(depth[3, 3]))
        self.assertEqual(owners[3, 3], 0)

    def test_classification_and_unobserved_depth(self):
        measured = np.array([[6., 6., 6., 6., np.nan]])
        predicted = np.array([[6., 3., 9., np.nan, 3.]])
        ids = np.array([[4, 4, 5, 0, 4]], dtype=np.uint32)
        report, _ = compare(measured, np.isfinite(measured), predicted, ids, 1.)
        self.assertEqual([report[k] for k in ("agreement","intrusion","behind","missing")], [1,1,1,1])
        self.assertEqual([c["group"] for c in report["conflicts"]], [4,5])
        self.assertEqual(report["conflicts"][0]["pixel_xy"], [1,0])

    def test_empty_classified_boundary(self):
        camera = Device(2, 2, np.eye(3), np.eye(4))
        depth, ids = rasterize(np.empty((0,3,3)), np.empty(0, dtype=np.uint64), camera)
        self.assertTrue(np.isnan(depth).all())
        self.assertFalse(ids.any())

    def test_unused_interface_can_match_behind_another_unused_face(self):
        cam = Device(2, 2, np.eye(3), np.eye(4))
        front = np.array([[0., 0., 2.], [4., 0., 2.], [0., 4., 2.]])
        mesh = np.stack([front, front * 2]), np.array([11, 12], dtype=np.uint64)
        missing = np.array([[True, False], [False, True]])
        report = inspect_missing_boundary(missing, np.full((2, 2), 4., np.float32), mesh, cam, .1)
        self.assertEqual(report["no_matching_shared_face"], 1)
        self.assertEqual(report["witnesses"], [dict(group=12, pixels=1, pixel_xy=[0, 0])])
