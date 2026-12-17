"""Lift to a target angle, hold, then release torque for free drop.

torque_enable goes False after the lift plus a settling hold — the motor
becomes passive so the arm falls freely under gravity. Captures
inertia/friction from the drop response.
"""
import math
from .base import Trajectory, cubic_interpolate


class LiftAndDrop(Trajectory):
    def __init__(self, angle_deg: float = -90.0, lift_time: float = 2.0,
                 hold_time: float = 2.0, swing_time: float = 6.0):
        self.release_time = lift_time + hold_time
        self.duration = self.release_time + swing_time
        self._keyframes = [[0.0, 0.0, 0.0], [lift_time, math.radians(angle_deg), 0.0]]

    def __call__(self, t: float) -> tuple[float, bool]:
        return cubic_interpolate(self._keyframes, t), t < self.release_time
