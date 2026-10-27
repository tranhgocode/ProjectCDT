import unittest
import sys
from pathlib import Path

import numpy as np


PC_CONTROL_PATH = str(Path(__file__).resolve().parents[1])
if PC_CONTROL_PATH not in sys.path:
    sys.path.insert(0, PC_CONTROL_PATH)

from core.camera import Camera  # noqa: E402
from main import _create_workspace_camera  # noqa: E402


class CameraTests(unittest.TestCase):
    def test_look_at_view_survives_per_frame_update(self):
        camera = Camera(angleOfView=50, aspectRatio=1.0, near=0.1, far=100.0)
        camera.setPosition([0.0, 4.0, 12.0])
        target = np.array([0.0, 1.0, 0.0])
        camera.lookAt(target)

        expected_view = camera.viewMatrix.copy()
        camera.updateViewMatrix()
        camera_space_target = camera.viewMatrix @ np.append(target, 1.0)

        np.testing.assert_allclose(camera.viewMatrix, expected_view)
        self.assertAlmostEqual(camera_space_target[0], 0.0, places=8)
        self.assertAlmostEqual(camera_space_target[1], 0.0, places=8)
        self.assertLess(camera_space_target[2], 0.0)

    def test_projection_aspect_changes_with_resized_3d_view(self):
        camera = Camera(angleOfView=50, aspectRatio=1.0, near=0.1, far=100.0)
        original_projection = camera.projectionMatrix.copy()

        camera.updateProjectionMatrix(16 / 9)

        self.assertEqual(camera.aspectRatio, 16 / 9)
        self.assertNotEqual(camera.projectionMatrix[0, 0], original_projection[0, 0])
        self.assertEqual(camera.projectionMatrix[1, 1], original_projection[1, 1])

    def test_workspace_camera_starts_at_a_diagonal_view(self):
        camera = _create_workspace_camera()
        target = np.array([0.0, 1.0, 0.0])

        np.testing.assert_allclose(camera.getPosition(), [6.0, 4.5, 8.0])
        camera_space_target = camera.viewMatrix @ np.append(target, 1.0)
        self.assertAlmostEqual(camera_space_target[0], 0.0, places=8)
        self.assertAlmostEqual(camera_space_target[1], 0.0, places=8)
        self.assertLess(camera_space_target[2], 0.0)


if __name__ == "__main__":
    unittest.main()
