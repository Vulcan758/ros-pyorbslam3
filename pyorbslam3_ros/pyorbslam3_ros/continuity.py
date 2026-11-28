"""Continuous odometry from ORB-SLAM3 map poses that can jump.

ORB-SLAM3 moves its whole map when it learns something new: at IMU initialization
and the inertial refinements, at loop closures and map merges. After tracking loss it
starts a new map with a new origin. Each of these makes the map-frame pose jump.

ContinuousTrack chains the frame-to-frame motion of the map pose instead. A step that
departs from a constant-velocity prediction by more than the jump thresholds is taken
to be a map jump, and the prediction replaces it. So is the first step after a break
(a new map, or frames without a pose). The continuous pose never jumps; like any
odometry, it drifts.
"""

from typing import NamedTuple, Optional, Tuple

import numpy as np

from . import frames

# Physical limits that widen the jump test with the time step. Generous for ground
# robots and hand-held cameras; a real step can only depart from the constant-velocity
# prediction by about 0.5 * limit * dt^2.
MAX_ACCEL = 5.0             # m/s^2
MAX_ANGULAR_ACCEL = 10.0    # rad/s^2
# Bound on motion while no velocity is known (start, or after a long gap).
MAX_SPEED = 3.0             # m/s
MAX_ANGULAR_SPEED = 3.0     # rad/s


class Step(NamedTuple):
    """Result of ContinuousTrack.update."""

    T_cont: np.ndarray              # base pose in the continuous frame
    twist: Optional[Tuple[np.ndarray, np.ndarray]]  # body (v, w); None when not measured
    jump: Optional[Tuple[float, float]]  # removed jump (m, rad); None for a normal step


def step_difference(A: np.ndarray, B: np.ndarray) -> Tuple[float, float]:
    """Return the translation (m) and rotation (rad) of inverse(A) @ B."""
    E = frames.inverse(A) @ B
    return (float(np.linalg.norm(E[:3, 3])),
            float(np.linalg.norm(frames.rotvec_from_R(E[:3, :3]))))


class ContinuousTrack:
    """Chain map-frame poses into a pose that never jumps."""

    def __init__(self, jump_translation: float = 0.1, jump_rotation: float = 0.05,
                 max_bridge_dt: float = 0.5):
        self.jump_translation = jump_translation
        self.jump_rotation = jump_rotation
        self.max_bridge_dt = max_bridge_dt
        self.T_cont: Optional[np.ndarray] = None
        self._T_map_prev: Optional[np.ndarray] = None
        self._t_prev: Optional[float] = None
        self._velocity = None
        self._break = False

    def mark_break(self):
        """Mark the next pose as not continuous with the last (new map, frames without pose)."""
        if self.T_cont is not None:
            self._break = True

    def predict(self, dt: float) -> np.ndarray:
        """Return the constant-velocity step over dt (identity without velocity or over a gap)."""
        if self._velocity is None or dt > self.max_bridge_dt:
            return np.eye(4)
        v, w = self._velocity
        R = frames.R_from_rotvec(w * dt)
        return frames.make_T(R, R @ v * dt)

    def update(self, t: float, T_map: np.ndarray) -> Step:
        """Take the map-frame pose at time t and return the continuous pose."""
        if self.T_cont is None:
            # the continuous frame starts out equal to the map frame
            self.T_cont = T_map.copy()
            self._T_map_prev, self._t_prev = T_map, t
            return Step(self.T_cont.copy(), None, None)
        dt = t - self._t_prev
        if dt <= 0.0:
            if not self._break:     # duplicate stamp: nothing new
                return Step(self.T_cont.copy(), None, None)
            # time went back (~/reset before replaying data again): continue from here
            self._velocity, dt = None, float('inf')
        measured = frames.inverse(self._T_map_prev) @ T_map
        predicted = self.predict(dt)
        d_trans, d_rot = step_difference(predicted, measured)
        if self._velocity is not None and dt <= self.max_bridge_dt:
            tol_trans = self.jump_translation + 0.5 * MAX_ACCEL * dt * dt
            tol_rot = self.jump_rotation + 0.5 * MAX_ANGULAR_ACCEL * dt * dt
        else:
            tol_trans = self.jump_translation + MAX_SPEED * dt
            tol_rot = self.jump_rotation + MAX_ANGULAR_SPEED * dt

        if self._break or d_trans > tol_trans or d_rot > tol_rot:
            step, twist, jump = predicted, None, (d_trans, d_rot)
            # Re-learn the velocity from the next step (checked loosely). Keeping it
            # would lock out every later step if this one was rejected against a wrong
            # velocity, e.g. one seeded by a glitch right after a re-initialization.
            self._velocity = None
        else:
            step, jump = measured, None
            twist = (frames.body_twist(np.eye(4), measured, dt)
                     if dt <= self.max_bridge_dt else None)
            self._velocity = twist
        self.T_cont = self.T_cont @ step
        self._T_map_prev, self._t_prev = T_map, t
        self._break = False
        return Step(self.T_cont.copy(), twist, jump)
