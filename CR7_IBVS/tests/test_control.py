import json
from pathlib import Path
import unittest
import numpy as np
from gazebo.lqr_control import KinematicLQR
from gazebo.depth_control import lowpass_depth
from gazebo.sweep import metrics


class ControlTests(unittest.TestCase):
    def setUp(self):
        root = Path(__file__).resolve().parents[1]
        self.settings = json.loads((root/'config/default.json').read_text())['controller']

    def test_lqr_local_stability_and_depth_direction(self):
        c = KinematicLQR(.4, self.settings)
        self.assertLess(np.max(np.linalg.eigvals(-c.b @ c.k).real), 0)
        rotation = np.diag([1., -1., -1.])
        for depth, sign in ((.5, 1), (.3, -1)):
            velocity = c.camera_velocity(np.zeros(8), depth, 0., rotation)
            self.assertGreater(sign*velocity[2], 0)
            self.assertLessEqual(abs(velocity[2]), self.settings['lqr_camera_speed_caps'][2]*self.settings['lqr_far_speed_multiplier']+1e-12)

    def test_depth_filter_resets_after_gap(self):
        self.assertTrue(.4 < lowpass_depth(.4, .5, .03, .15) < .5)
        self.assertEqual(lowpass_depth(.4, .5, .3, .15), .5)

    def test_sweep_rejects_limit_bound_trial(self):
        samples = [dict(t=k*.25, valid=True, state='TRACKING', rms=.4,
                        depth=.4, q=[0.]*6, singular=False, near_limit=False) for k in range(600)]
        self.assertTrue(metrics(samples, 150, .4, 30)['eligible'])
        self.assertFalse(metrics([dict(s, near_limit=True) for s in samples], 150, .4, 30)['eligible'])

    def test_far_speed_boost_preserves_near_response(self):
        from copy import deepcopy
        fast = KinematicLQR(.4, self.settings)
        baseline_settings = deepcopy(self.settings)
        baseline_settings['lqr_far_speed_multiplier'] = 1.
        baseline = KinematicLQR(.4, baseline_settings)
        rotation = np.diag([1., -1., -1.])
        self.assertTrue(np.allclose(fast.k, baseline.k))
        near = np.tile([.001, 0.], 4)
        self.assertTrue(np.allclose(fast.camera_velocity(near, .401, 0., rotation),
                                    baseline.camera_velocity(near, .401, 0., rotation)))
        self.assertAlmostEqual(fast.camera_velocity(np.zeros(8), .7, 0., rotation)[2], .03125)
        self.assertAlmostEqual(baseline.camera_velocity(np.zeros(8), .7, 0., rotation)[2], .025)
