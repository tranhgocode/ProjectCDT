"""Validate and play a drawing plan as ordered three-axis STM32 commands."""

from collections.abc import Iterator
from dataclasses import dataclass

from comm.encoder import move_angles_centideg
from comm.motion_limits import hardware_test_limit_error, motion_limit_error
from control_state import validate_simulation_pose
from robot.motion_controller import sample_joint_path


@dataclass(frozen=True)
class _Waypoint:
    pose: tuple[float, ...]
    motors: tuple[float, ...]
    command: tuple[int, ...]
    stroke_arc: float | None


def _plan_samples(plan) -> Iterator[tuple[tuple[float, ...], float | None]]:
    start = plan.start_angles
    for leg in plan.approach_route.legs:
        samples = sample_joint_path(start, leg.target_radians, plan.simulation_config,
                                    motor1_then_arm=leg.motor1_then_arm)
        for sample in samples[1:]:
            yield tuple(sample), None
        start = leg.target_radians
    yield from zip(plan.joint_angles, plan.arc_lengths)


class HardwareDrawing:
    """Preflight the whole approach and stroke before exposing any move."""

    def __init__(self, plan, start_command, calibration, motor_angles, sim_pose,
                 *, test_mode=False):
        self._samples = _plan_samples(plan)
        self._batch_size = plan.drawing_config.preflight_batch_size
        self._config = plan.simulation_config
        self._waypoints = []
        self._calibration = calibration
        self._motor_angles = motor_angles
        self._sim_pose = sim_pose
        self._current_command = start_command
        self._index = 0
        self._waiting = False
        self._arc = 0.
        self._length = plan.total_length
        self._test_mode = test_mode
        self.checking = True
        self.error = None

    @property
    def progress(self):
        return self._arc / self._length

    @property
    def finished(self):
        return not self.checking and self.error is None and self._index == len(self._waypoints)

    def check_batch(self, link):
        if link.confirmed_position != self._current_command:
            self.error = 'STM32 start pose changed during drawing checks.'
            return
        for _ in range(self._batch_size):
            sample = next(self._samples, None)
            if sample is None:
                self.checking = False
                return
            pose, arc = sample
            motors = tuple(self._motor_angles(pose))
            if self._test_mode:
                # Model angles are bounded by pi. Scale all axes equally so
                # a complete test stroke stays within half a degree of zero.
                motors = tuple(value / 360. for value in motors)
            command = move_angles_centideg(motors)
            previous = self._waypoints[-1].command if self._waypoints else self._current_command
            error = (hardware_test_limit_error(previous, command) if self._test_mode
                     else motion_limit_error(previous, command, self._calibration))
            # The display gets the exact three angles sent by the encoder.
            # The fourth angle belongs to the model only.
            display_pose = self._sim_pose([angle / 100. for angle in command])
            display_pose[3] = pose[3]
            if self._test_mode:
                # The test sends reduced joint angles while previewing the
                # complete requested path. The status identifies this scale.
                display_pose = pose
            if error is None:
                error = validate_simulation_pose(display_pose, self._config).error
            if error is not None:
                stage = 'approach' if arc is None else 'stroke'
                self.error = f'STM32 drawing {stage}, point {len(self._waypoints) + 1}: {error}'
                return
            self._waypoints.append(_Waypoint(tuple(display_pose), motors, command, arc))

    def advance(self, link):
        """Return one waypoint after the command pose is confirmed."""
        waypoint = self._waypoints[self._index]
        position = link.confirmed_position
        if self._waiting:
            if link.motion_pending:
                return None
            if position != waypoint.command:
                self.error = link.error or 'STM32 did not confirm the drawing waypoint.'
                return None
            self._waiting = False
        else:
            if position != self._current_command:
                self.error = link.error or 'STM32 drawing position is no longer confirmed.'
                return None
            if position != waypoint.command:
                self._waiting = link.queue_drawing_waypoint(waypoint.motors)
                if not self._waiting:
                    self.error = link.error or 'Could not queue the STM32 drawing waypoint.'
                return None

        self._current_command = waypoint.command
        self._index += 1
        if waypoint.stroke_arc is not None:
            self._arc = waypoint.stroke_arc
        return waypoint
