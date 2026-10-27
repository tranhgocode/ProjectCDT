from core.object3D import Object3D
from core.matrix import Matrix
from numpy.linalg import inv
import numpy as np

class Camera(Object3D):
    def __init__(self, angleOfView=60, aspectRatio=1, near=0.1, far=1000):
        super().__init__()
        self.angleOfView = angleOfView
        self.aspectRatio = aspectRatio
        self.near = near
        self.far = far
        self._lookAtTarget = None
        self._lookAtUp = np.array([0.0, 1.0, 0.0])
        self.projectionMatrix = Matrix.makePerspective(angleOfView, aspectRatio, near, far)
        self.viewMatrix = Matrix.makeIdentity()

    def updateViewMatrix(self):
        if self._lookAtTarget is None:
            self.viewMatrix = inv(self.getWorldMatrix())
            return

        position = self.getPosition()
        forward = self._lookAtTarget - position
        forward_length = np.linalg.norm(forward)
        if forward_length <= 1e-12:
            return
        forward /= forward_length

        right = np.cross(forward, self._lookAtUp)
        right_length = np.linalg.norm(right)
        if right_length <= 1e-12:
            return
        right /= right_length
        up = np.cross(right, forward)

        self.viewMatrix = np.eye(4)
        self.viewMatrix[0, :3] = right
        self.viewMatrix[1, :3] = up
        self.viewMatrix[2, :3] = -forward
        self.viewMatrix[:3, 3] = -self.viewMatrix[:3, :3] @ position

    def updateProjectionMatrix(self, aspectRatio=None):
        if aspectRatio is not None:
            self.aspectRatio = aspectRatio
        self.projectionMatrix = Matrix.makePerspective(
            self.angleOfView, self.aspectRatio, self.near, self.far
        )
    
    def lookAt(self, target, up=None):
        """Keep a look-at target and rebuild the view from the current position."""
        self._lookAtTarget = np.asarray(target, dtype=float)
        if up is not None:
            self._lookAtUp = np.asarray(up, dtype=float)
        self.updateViewMatrix()
