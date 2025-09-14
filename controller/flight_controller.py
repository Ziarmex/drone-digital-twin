"""
Flight controller: orchestrates height and attitude controllers, then mixes.
"""
import numpy as np
from .height import HeightController
from .attitude import AttitudeController
from .mixer import Mixer

class FlightController:
    """
    Main flight controller.
    Expects commands:
        - altitude_target (m)
        - roll_desired, pitch_desired (rad)
        - yaw_rate_desired (rad/s)
    Uses state from StateEstimator to compute motor commands.
    """
    def __init__(self, dt, hover_thrust_per_motor, motor_limits=(0.0, 13.0)):
        self.dt = dt
        self.hover_thrust = hover_thrust_per_motor

        # Initialize sub-controllers
        self.height_ctrl = HeightController(hover_thrust_per_motor, dt)
        self.attitude_ctrl = AttitudeController(dt)
        self.mixer = Mixer(4, motor_limits)

        # Command storage (optional, for logging)
        self.last_thrust_base = 0.0
        self.last_roll_cmd = 0.0
        self.last_pitch_cmd = 0.0
        self.last_yaw_cmd = 0.0

    def update(self, state, altitude_target,
               roll_desired, pitch_desired, yaw_rate_desired):
        """
        Args:
            state: DroneState object from state estimator.
            altitude_target: desired Z position (m)
            roll_desired, pitch_desired: desired angles (rad)
            yaw_rate_desired: desired yaw rate (rad/s)
        Returns:
            motor_commands: array of 4 motor thrusts.
        """
        # Altitude control -> collective thrust base
        thrust_base = self.height_ctrl.update(state.pos[2], state.vel[2], altitude_target)

        # Attitude control -> torque commands
        roll_cmd, pitch_cmd, yaw_cmd = self.attitude_ctrl.update(
            state.roll, state.pitch, state.yaw,
            state.body_rates,
            roll_desired, pitch_desired, yaw_rate_desired
        )

        # Mix
        motor_commands = self.mixer.mix(thrust_base, roll_cmd, pitch_cmd, yaw_cmd)

        # Store for debugging
        self.last_thrust_base = thrust_base
        self.last_roll_cmd = roll_cmd
        self.last_pitch_cmd = pitch_cmd
        self.last_yaw_cmd = yaw_cmd

        return motor_commands

    def reset(self):
        self.height_ctrl.reset()
        # attitude_ctrl has no state, so nothing.