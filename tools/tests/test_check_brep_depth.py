import unittest

import numpy as np

from tools.diagnostics.check_brep_depth import compare


class DepthComparisonTest(unittest.TestCase):
    def test_signed_conflicts_unknown_and_missing(self):
        measured = np.array([[10., 10., 10., 10., np.nan, 10., 10.]])
        predicted = np.array([[9., 8., 12., np.nan, 8., 8., 8.]])
        mask = np.array([[1, 1, 1, 1, 1, 0, 1]])
        confidence = np.array([[1., 1., 1., 1., 1., 1., .1]])
        delta, classes = compare(measured, predicted, mask, confidence, 1., .5)
        np.testing.assert_array_equal(classes, [[1, 2, 3, 4, 0, 0, 0]])
        np.testing.assert_allclose(delta, [[1., 2., -2., np.nan, np.nan, np.nan, np.nan]])

    def test_measured_jump_excludes_both_sides(self):
        measured = np.array([[10., 10., 20., 20.]])
        _, classes = compare(measured, measured - 3., np.ones_like(measured),
                             np.ones_like(measured), 1., 0.)
        np.testing.assert_array_equal(classes, [[2, 5, 5, 2]])
