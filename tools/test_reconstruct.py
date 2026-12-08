import math
import unittest
from reconstruct import colmap_pose, rotation


class PoseTests(unittest.TestCase):
    def assertVector(self, got, expected):
        for a, b in zip(got, expected):
            self.assertAlmostEqual(a, b, places=7)

    def test_identity(self):
        q, t = colmap_pose((1, 2, 3), (0, 0, 0, 1))
        self.assertVector(q, (0, 1, 0, 0))
        self.assertVector(t, (-1, 2, 3))
        self.assertVector(rotation(q)[2], (0, 0, -1))

    def test_rotated_camera(self):
        # ARCore camera rotates 90 degrees about +Y. Forward is then -X.
        s = math.sqrt(0.5)
        center = (1, 2, 3)
        q, t = colmap_pose(center, (0, s, 0, s))
        r = rotation(q)
        p = (0, 2, 3)
        self.assertVector(tuple(sum(a*b for a, b in zip(row, p)) + v
                                for row, v in zip(r, t)), (0, 0, 1))

    def test_invalid_quaternion(self):
        with self.assertRaises(ValueError):
            colmap_pose((0, 0, 0), (0, 0, 0, 0))


if __name__ == "__main__":
    unittest.main()
