"""
Motor mixer for X‑quad layout.
"""
import numpy as np

class Mixer:
    """
    Converts collective thrust (thrust_base) and torque commands (roll, pitch, yaw)
    into individual motor thrusts.
    Mixing matrix based on Skydio X2 layout (from x2.xml):
        motor positions (approx.) and gear yaw signs:
            M1 (rear-right):  (-0.14, -0.18)  gear_yaw = -0.0201 (CW)
            M2 (rear-left):   (-0.14,  0.18)  gear_yaw = +0.0201 (CCW)
            M3 (front-left):  ( 0.14,  0.18)  gear_yaw = -0.0201 (CW)
            M4 (front-right): ( 0.14, -0.18)  gear_yaw = +0.0201 (CCW)
        Standard X mixer:
            M1 = thrust + pitch - roll - yaw
            M2 = thrust + pitch + roll + yaw
            M3 = thrust - pitch + roll - yaw
            M4 = thrust - pitch - roll + yaw
    """
    def __init__(self, num_motors=4, motor_limits=(0.0, 13.0)):
        self.num_motors = num_motors
        self.min_thrust, self.max_thrust = motor_limits

    def mix(self, thrust_base, roll_cmd, pitch_cmd, yaw_cmd):
        """
        Args:
            thrust_base: collective thrust (N) (same for all motors before mixing)
            roll_cmd: desired roll torque (N·m or proportional)
            pitch_cmd: desired pitch torque
            yaw_cmd: desired yaw torque
        Returns:
            motor_thrusts: array of shape (4,) clipped to limits.
        """
        motor = np.array([
            thrust_base + pitch_cmd - roll_cmd - yaw_cmd,
            thrust_base + pitch_cmd + roll_cmd + yaw_cmd,
            thrust_base - pitch_cmd + roll_cmd - yaw_cmd,
            thrust_base - pitch_cmd - roll_cmd + yaw_cmd,
        ])
        return np.clip(motor, self.min_thrust, self.max_thrust)