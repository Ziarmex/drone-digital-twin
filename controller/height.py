"""
Altitude hold controller: simple PD on Z position.
Matches the original hover.py logic.
"""
import numpy as np

class HeightController:
    """
    Controls altitude using PD on Z error with feed‑forward hover thrust.
    Output is a base thrust command (same for all motors before mixing).
    """
    def __init__(self, hover_thrust, dt,
                 kp=8.0, kd=4.0,
                 output_limits=(0.0, 10.0)):   # original clip to 10
        self.hover_thrust = hover_thrust
        self.kp = kp
        self.kd = kd
        self.dt = dt
        self.output_limits = output_limits

    def update(self, z, vz, z_target):
        """
        Args:
            z: current altitude (m)
            vz: vertical velocity (m/s, world frame)
            z_target: desired altitude (m)
        Returns:
            thrust_base (N) for each motor (before mixing)
        """
        error = z_target - z
        thrust = self.hover_thrust + self.kp * error - self.kd * vz
        return np.clip(thrust, self.output_limits[0], self.output_limits[1])

    def reset(self):
        pass