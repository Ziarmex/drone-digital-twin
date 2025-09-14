"""
Main entry point for manual flight.
"""
import numpy as np
import mujoco
from simulation.sim import Simulation
from controller.state import StateEstimator
from controller.flight_controller import FlightController
from input.keyboard_handler import KeyboardHandler

def main():
    # Load simulation
    sim = Simulation('scene.xml')

    # Compute hover thrust per motor
    total_mass = float(np.sum(sim.model.body_mass))
    hover_thrust_per_motor = total_mass * 9.81 / 4.0
    print(f"Hover thrust per motor: {hover_thrust_per_motor:.3f} N")

    # State estimator
    state_est = StateEstimator(sim.model, sim.data, use_gyro=True)

    # Flight controller
    fc = FlightController(sim.dt, hover_thrust_per_motor, motor_limits=(0.0, 13.0))
    # Optional: tune gains by reassigning sub-controllers
    # fc.height_ctrl = HeightController(hover_thrust_per_motor, sim.dt, kp=..., ki=..., kd=...)

    # Keyboard input
    kb = KeyboardHandler(initial_altitude=1.0, altitude_step=0.1,
                         max_angle=0.3, max_yaw_rate=1.0,
                         alt_min=0.5, alt_max=5.0)

    # Run viewer
    try:
        sim.run_viewer(fc, kb, state_est)
    except KeyboardInterrupt:
        pass
    finally:
        kb.stop()
        print("Exited.")

if __name__ == '__main__':
    main()