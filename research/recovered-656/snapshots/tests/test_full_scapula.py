"""Spatial shoulder controller and seated blade under identical lift schedules."""
from pathlib import Path
import unittest

import numpy as np

from tools.body.scapula_reference import simulate


class ScapulaSweep(unittest.TestCase):
    def test_plane_order_and_rib_proximity(self):
        end = []
        for plane in ('Sagittal','Scapular','Frontal'):
            sweep, speed, gaps = simulate(Path('build/core'), plane, measure_ribs=True)
            self.assertTrue(np.all(np.diff(sweep) > 0))
            self.assertLess(speed, 30.)
            self.assertGreater(gaps[:,0].min(), 2.)
            end.append(sweep[-1])
        self.assertTrue(np.all(np.diff(end) > .05), end)
