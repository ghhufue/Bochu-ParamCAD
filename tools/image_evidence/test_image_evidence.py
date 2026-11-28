import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np

from tools.image_evidence.contract import (REQUEST, RESPONSE, Evidence, load_request,
                                           save_response, trace_edges, write_png)
from tools.image_evidence.detectors import create_detector
from tools.image_evidence.geometry import reference, reference_edges


class ImageEvidenceTest(unittest.TestCase):
    def setUp(self):
        self.tmp = TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        write_png(self.root / "photo.png", np.zeros((64, 80, 3), dtype=np.uint8))
        self.spec = {"schema": REQUEST, "version": 1, "image": "photo.png",
                     "camera": {"width": 80, "height": 64, "K": [[110, 0, 40], [0, 110, 32], [0, 0, 1]],
                                "camera_to_world": np.eye(4).tolist()}}

    def request(self):
        path = self.root / "request.json"
        path.write_text(json.dumps(self.spec), encoding="utf-8")
        return load_request(path)

    def test_original_pixel_coordinates_and_open_fragment(self):
        mask = np.zeros((64, 80), dtype=bool)
        mask[19, 10:16] = True
        save_response(self.root / "response", "fixture", Evidence({"crease": mask}), mask.shape)
        result = json.loads((self.root / "response/response.json").read_text())
        self.assertEqual(result["schema"], RESPONSE)
        self.assertEqual(len(result["edges"]), 1)
        pixels = result["edges"][0]["pixels"]
        self.assertEqual(pixels[0], [10.5, 19.5])
        self.assertEqual(pixels[-1], [15.5, 19.5])
        self.assertEqual(len(pixels), 6)
        loop = np.zeros((6, 6), dtype=bool)
        loop[1, 1:5] = loop[4, 1:5] = loop[1:5, 1] = loop[1:5, 4] = True
        paths = list(trace_edges(loop))
        self.assertEqual(len(paths), 1)
        self.assertEqual(paths[0][0], paths[0][-1])

    def test_depth_is_optional_with_explicit_units_and_roi(self):
        rgb_request = self.request()
        self.assertFalse(create_detector("opencv-rgb")(rgb_request).edge_maps["unclassified"].any())
        with self.assertRaisesRegex(ValueError, "requires measured depth"):
            create_detector("opencv-rgbd")(rgb_request)
        depth = np.full((64, 80), 140., dtype=np.float32)
        depth[:5] = np.nan
        np.save(self.root / "depth.npy", depth)
        self.spec["depth"] = {"path": "depth.npy", "unit": "mm", "definition": "camera_z"}
        self.spec["roi_xywh"] = [14, 10, 48, 40]
        result = create_detector("opencv-rgbd")(self.request())
        self.assertEqual(len(result.regions), 1)
        region = result.regions[0]
        self.assertGreater(int(region.sum()), .95*48*40)
        self.assertEqual(int(region.sum()), int(region[10:50, 14:62].sum()))
        self.assertTrue(np.all(result.normals[..., 2][region] < -.99))
        self.spec["depth"]["unit"] = "m"
        with self.assertRaisesRegex(ValueError, "millimetres"):
            self.request()

    def test_reference_front_surface_occludes_back(self):
        request = self.request()
        locations = np.array([[-15, -15, 100], [15, -15, 100], [15, 15, 100], [-15, 15, 100],
                              [-10, -10, 70], [10, -10, 70], [10, 10, 70], [-10, 10, 70]])
        triangles = np.array([[0, 1, 2], [0, 2, 3], [4, 5, 6], [4, 6, 7]])
        depth, hits, normals = reference(locations, triangles, np.tile([0, 0, -1], (8, 1)),
                                         request.K, request.camera_to_world, (64, 80))
        self.assertAlmostEqual(float(depth[32, 40]), 70.)
        self.assertGreaterEqual(hits[32, 40], 2)
        silhouette, internal = reference_edges(depth, normals, request.K)
        self.assertTrue(silhouette.any())
        self.assertTrue(internal.any())


if __name__ == "__main__":
    unittest.main()
