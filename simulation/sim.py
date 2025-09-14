"""
MuJoCo simulation wrapper.
"""
import mujoco
import mujoco.viewer
import time
import numpy as np

class Simulation:
    """
    Manages MuJoCo model, data, and simulation stepping.
    """
    def __init__(self, xml_path):
        self.model = mujoco.MjModel.from_xml_path(xml_path)
        self.data = mujoco.MjData(self.model)
        self.dt = self.model.opt.timestep

    def step(self):
        """Advance simulation by one step."""
        mujoco.mj_step(self.model, self.data)

    def reset(self):
        """Reset to initial state."""
        mujoco.mj_resetData(self.model, self.data)
        # Optionally set keyframe 'hover' if available
        key_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_KEY, 'hover')
        if key_id != -1:
            mujoco.mj_resetDataKeyframe(self.model, self.data, key_id)

    def get_body_id(self, name):
        return mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, name)

    def run_viewer(self, flight_controller, keyboard_handler, state_estimator):
        """
        Runs the interactive viewer with the given controller and input.
        This function blocks until viewer is closed.
        """
        with mujoco.viewer.launch_passive(self.model, self.data) as viewer:
            viewer.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
            viewer.cam.trackbodyid = self.get_body_id('x2')
            viewer.cam.distance = 4.0
            viewer.cam.elevation = -20

            print("Simulation running. Close viewer to exit.")

            while viewer.is_running():
                step_start = time.time()

                # Get current state
                state = state_estimator.get_state()

                # Get commands from keyboard
                pitch_cmd = keyboard_handler.pitch
                roll_cmd = keyboard_handler.roll
                yaw_rate_cmd = keyboard_handler.yaw_rate
                altitude_target = keyboard_handler.altitude

                # Compute motor commands
                motor_cmds = flight_controller.update(
                    state, altitude_target,
                    roll_cmd, pitch_cmd, yaw_rate_cmd
                )
                self.data.ctrl[:] = motor_cmds

                # Step physics
                self.step()
                viewer.sync()

                # Maintain real-time
                elapsed = time.time() - step_start
                if elapsed < self.dt:
                    time.sleep(self.dt - elapsed)

        # After viewer closes
        keyboard_handler.stop()