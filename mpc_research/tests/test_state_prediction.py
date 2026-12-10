import math
import unittest
from state_prediction import predict_pose


class PredictionTests(unittest.TestCase):
    def test_straight_with_body_lateral_velocity(self):
        x, y, yaw = predict_pose(1., 2., math.pi / 2, 4., 1., 0., .25)
        self.assertAlmostEqual(x, .75)
        self.assertAlmostEqual(y, 3.)
        self.assertAlmostEqual(yaw, math.pi / 2)

    def test_quarter_circle(self):
        x, y, yaw = predict_pose(0., 0., 0., 2., 0., 1., math.pi / 2)
        self.assertAlmostEqual(x, 2.)
        self.assertAlmostEqual(y, 2.)
        self.assertAlmostEqual(yaw, math.pi / 2)

    def test_zero_age_and_angle_wrap(self):
        self.assertEqual(predict_pose(1., 2., .5, 8., 1., 3., 0.), (1., 2., .5))
        self.assertAlmostEqual(predict_pose(0., 0., 3., 0., 0., 1., 1.)[2], 4 - 2 * math.pi)

    def test_tiny_yaw_rate_continuity(self):
        reference = predict_pose(1., 2., .7, 5., -.3, 0., .2)
        actual = predict_pose(1., 2., .7, 5., -.3, 1e-10, .2)
        for a, b in zip(reference, actual):
            self.assertAlmostEqual(a, b, places=9)

    def test_invalid_state(self):
        for age in [-.1, math.nan, math.inf]:
            with self.assertRaises(ValueError):
                predict_pose(0., 0., 0., 1., 0., 0., age)


if __name__ == '__main__':
    unittest.main()
