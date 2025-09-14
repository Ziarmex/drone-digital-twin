"""
Generic PID controller with anti‑windup and derivative filter.
"""
import numpy as np

class PID:
    """
    PID controller with:
        - Integral anti‑windup (clamping)
        - Derivative on measurement (optional)
        - Low‑pass filter on derivative term
    """
    def __init__(self, kp, ki, kd, dt, output_limits=(None, None),
                 derivative_filter_alpha=0.2, use_derivative_measurement=False):
        """
        Args:
            kp, ki, kd: Gains.
            dt: Time step (s).
            output_limits: Tuple (min, max) for output clamping.
            derivative_filter_alpha: LPF coefficient for derivative term (0..1).
            use_derivative_measurement: If True, D term acts on measured derivative instead of error derivative.
        """
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.dt = dt
        self.output_limits = output_limits
        self.alpha = derivative_filter_alpha
        self.use_derivative_measurement = use_derivative_measurement

        self.integral = 0.0
        self.prev_error = 0.0
        self.prev_derivative = 0.0   # for filtered derivative

    def reset(self):
        self.integral = 0.0
        self.prev_error = 0.0
        self.prev_derivative = 0.0

    def update(self, error, derivative_measurement=None):
        """
        Args:
            error: Current error (setpoint - measurement).
            derivative_measurement: Measured derivative of the process variable (e.g., body rate).
                                   Only used if use_derivative_measurement is True.
        Returns:
            Controller output.
        """
        # Proportional term
        p = self.kp * error

        # Integral term with anti-windup
        self.integral += error * self.dt
        i = self.ki * self.integral

        # Derivative term
        if self.use_derivative_measurement and derivative_measurement is not None:
            # D on measurement (avoids derivative kick)
            derivative = -derivative_measurement   # negative because error = sp - pv, so d error/dt = - d pv/dt
        else:
            # D on error (classic)
            derivative = (error - self.prev_error) / self.dt

        # Low-pass filter
        filtered_derivative = self.alpha * derivative + (1 - self.alpha) * self.prev_derivative
        d = self.kd * filtered_derivative

        # Store for next iteration
        self.prev_error = error
        self.prev_derivative = filtered_derivative

        # Total output
        output = p + i + d

        # Apply limits and clamp integral if output saturates
        if self.output_limits[0] is not None and output < self.output_limits[0]:
            output = self.output_limits[0]
            # prevent integral windup by reversing integration if needed
            self.integral -= error * self.dt
        elif self.output_limits[1] is not None and output > self.output_limits[1]:
            output = self.output_limits[1]
            self.integral -= error * self.dt

        return output