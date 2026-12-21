import unittest
import numpy as np
from steel_seating import check_pose


class SeatingTests(unittest.TestCase):
    def setUp(self):
        self.pose = np.eye(4)
        self.pose[:3, 3] = [.72, .38, .1]

    def test_stationary_release(self):
        self.assertEqual(0, check_pose(self.pose, "Release", "destination"))

    def test_correct_centre_but_rotated(self):
        self.pose[:2, :2] = [[0, -1], [1, 0]]
        with self.assertRaisesRegex(ValueError, "Corner"):
            check_pose(self.pose, "Release", "destination")

    def test_contact_during_travel(self):
        with self.assertRaisesRegex(ValueError, "contact"):
            check_pose(self.pose, "Transfer", "arm")

    def test_floating_or_interpenetrating(self):
        for z in (.1001, .0999):
            self.pose[2, 3] = z
            with self.assertRaisesRegex(ValueError, "Unseated"):
                check_pose(self.pose, "Release", "destination")

    def test_clear_above_station(self):
        self.pose[2, 3] += .2
        self.assertEqual(0, check_pose(self.pose, "Transfer", "arm"))


if __name__ == "__main__":
    unittest.main()
