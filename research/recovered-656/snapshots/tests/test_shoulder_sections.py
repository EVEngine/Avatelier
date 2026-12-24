"""Analytic checks for the optional offline section audit."""
import unittest

import numpy as np

try:
    from tools.body.shoulder_sections import section
except ModuleNotFoundError as error:
    if error.name != 'shapely':
        raise
    raise unittest.SkipTest('section audit requires Shapely 2') from error


class Sections(unittest.TestCase):
    def test_tetrahedron(self):
        v = np.array([[0.,0.,0.], [.01,0.,0.], [0.,.01,0.], [0.,0.,.01]])
        f = np.array([[0,1,2], [1,2,3], [2,3,0], [3,0,1]])
        a = section(v, f, 5)
        self.assertAlmostEqual(a.area, 12.5)
        self.assertAlmostEqual(a.distance(section(v+[.007,0.,0.], f, 5)), 2.)
        self.assertAlmostEqual(a.intersection(section(v+[.001,0.,0.], f, 5)).area, 8.)
        self.assertTrue(section(v, f, 11).is_empty)
