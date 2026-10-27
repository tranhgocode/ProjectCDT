import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
from OpenGL.GL import GL_MODELVIEW


PC_CONTROL_PATH = str(Path(__file__).resolve().parents[1])
if PC_CONTROL_PATH not in sys.path:
    sys.path.insert(0, PC_CONTROL_PATH)

from main import _draw_target_marker  # noqa: E402


class RenderStateTests(unittest.TestCase):
    def test_target_marker_loads_camera_view_before_world_space_draw(self):
        camera = SimpleNamespace(viewMatrix=np.arange(16, dtype=float).reshape((4, 4)))
        calls = []

        with patch("main.glMatrixMode", side_effect=lambda mode: calls.append(("mode", mode))):
            with patch(
                "main.glLoadMatrixf",
                side_effect=lambda matrix: calls.append(("load", np.array(matrix))),
            ):
                with patch(
                    "main.draw_target_point",
                    side_effect=lambda target, size: calls.append(("marker", target, size)),
                ):
                    _draw_target_marker(camera, [1.0, 0.0, -2.0])

        self.assertEqual(calls[0], ("mode", GL_MODELVIEW))
        self.assertEqual(calls[1][0], "load")
        np.testing.assert_array_equal(calls[1][1], camera.viewMatrix.T)
        self.assertEqual(calls[2], ("marker", [1.0, 0.025, -2.0], 12))


if __name__ == "__main__":
    unittest.main()
