"""
Attitude controller for roll, pitch, and yaw rate.
"""
import numpy as np
from .pid import PID

class AttitudeController:
    """
    Controls:
        - Roll and pitch angles via PD (angle error + body rate damping)
        - Yaw rate via P (yaw rate error)
    Outputs are torque commands (roll_cmd, pitch_cmd, yaw_cmd) that will be mixed.
    """
    def __init__(self, dt,
                 kp_roll=4.0, kd_roll=2.0,
                 kp_pitch=4.0, kd_pitch=2.0,
                 kp_yaw=2.0, kd_yaw=1.0,
                 max_angle=0.3, max_yaw_rate=1.0):
        self.dt = dt
        self.kp_roll = kp_roll
        self.kd_roll = kd_roll
        self.kp_pitch = kp_pitch
        self.kd_pitch = kd_pitch
        self.kp_yaw = kp_yaw
        self.kd_yaw = kd_yaw   # D on yaw rate? Usually not needed, but we'll keep for symmetry.
        self.max_angle = max_angle
        self.max_yaw_rate = max_yaw_rate

        # No integral terms, so no PID objects needed. Simple PD.
        # We could still use PID with ki=0, but it's overkill.

    def update(self, roll, pitch, yaw, body_rates, 
               roll_desired, pitch_desired, yaw_rate_desired):
        """
        Args:
            roll, pitch, yaw: current angles (rad)
            body_rates: [wx, wy, wz] body angular rates (rad/s)
            roll_desired, pitch_desired: desired angles (rad) (clipped internally to max_angle)
            yaw_rate_desired: desired yaw rate (rad/s) (clipped internally to max_yaw_rate)
        Returns:
            roll_cmd, pitch_cmd, yaw_cmd (torque-like commands to be mixed)
        """
        # Clip desired angles
        roll_desired = np.clip(roll_desired, -self.max_angle, self.max_angle)
        pitch_desired = np.clip(pitch_desired, -self.max_angle, self.max_angle)
        yaw_rate_desired = np.clip(yaw_rate_desired, -self.max_yaw_rate, self.max_yaw_rate)

        # Roll: PD on angle error + rate damping (D is on measured rate, not error derivative)
        error_roll = roll_desired - roll
        roll_cmd = self.kp_roll * error_roll - self.kd_roll * body_rates[0]

        # Pitch
        error_pitch = pitch_desired - pitch
        pitch_cmd = self.kp_pitch * error_pitch - self.kd_pitch * body_rates[1]

        # Yaw rate: P on rate error
        error_yaw_rate = yaw_rate_desired - body_rates[2]
        yaw_cmd = self.kp_yaw * error_yaw_rate   # no D term

        return roll_cmd, pitch_cmd, yaw_cmd