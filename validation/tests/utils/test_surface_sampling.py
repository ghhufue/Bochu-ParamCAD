import unittest

import numpy as np

from .planar_sampling import sample_planar_regions
from .surface_sampling import NoiseOptions, SamplingOptions, perturb_positions


def rectangle(width, height):
    return {"type": "polygon", "vertices": [[0, 0], [width, 0], [width, height], [0, height]]}


class SurfaceSamplingTest(unittest.TestCase):
    def test_area_default_increases_point_count_proportionally(self):
        options = SamplingOptions(sampling_seed=11)
        small = sample_planar_regions([{"outer": rectangle(10, 10)}], options)
        large = sample_planar_regions([{"outer": rectangle(20, 10)}], options)
        self.assertEqual(len(small.positions), 400)
        self.assertEqual(len(large.positions), 800)
        self.assertEqual(len(large.positions) / large.area_mm2, len(small.positions) / small.area_mm2)

    def test_holes_exclude_points_and_surface_area(self):
        regions = [{"outer": rectangle(10, 10),
                    "holes": [{"type": "ellipse", "center": [5, 5], "radii": [2, 2]}]}]
        options = SamplingOptions(density_points_per_mm2=2, sampling_seed=25)
        sample = sample_planar_regions(regions, options)
        self.assertAlmostEqual(sample.area_mm2, 100 - 4 * np.pi)
        self.assertEqual(len(sample.positions), options.count_for_area(sample.area_mm2))
        self.assertTrue(np.all(np.sum((sample.positions[:, :2] - 5) ** 2, axis=1) > 4))
        np.testing.assert_array_equal(sample.positions, sample_planar_regions(regions, options).positions)

    def test_noise_seed_and_axes_are_independent_of_sampling(self):
        sample = sample_planar_regions([{"outer": rectangle(10, 10)}], SamplingOptions(count=19, sampling_seed=3))
        clean = sample.positions.copy()
        noise_xy = NoiseOptions(.1, 723, "xy")
        noisy = np.asarray(list(perturb_positions(sample.positions, noise_xy)))
        np.testing.assert_array_equal(noisy, list(perturb_positions(sample.positions, noise_xy)))
        np.testing.assert_array_equal(noisy[:, 2], clean[:, 2])
        np.testing.assert_array_equal(sample.positions, clean)
        self.assertFalse(np.array_equal(noisy[:, :2], clean[:, :2]))
        self.assertFalse(np.array_equal(noisy, list(perturb_positions(sample.positions, NoiseOptions(.1, 724, "xy")))))
        self.assertTrue(np.any(np.asarray(list(perturb_positions(sample.positions, NoiseOptions(.1, 723))))[:, 2]))


if __name__ == "__main__":
    unittest.main()
