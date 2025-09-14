"""
State estimator for drone.
Provides current state: position, velocity, orientation (Euler), body rates.
"""
import numpy as np
import mujoco
from scipy.spatial.transform import Rotation
from dataclasses import dataclass

@dataclass
class DroneState:
    """Full state of the drone."""
    pos: np.ndarray          # [x, y, z] world position (m)
    vel: np.ndarray          # [vx, vy, vz] world velocity (m/s)
    roll: float              # roll angle (rad)
    pitch: float             # pitch angle (rad)
    yaw: float               # yaw angle (rad)
    body_rates: np.ndarray   # [p, q, r] body angular rates (rad/s)

class StateEstimator:
    """
    Extracts state from MuJoCo data.
    Assumes:
        - data.qpos[0:7] = [x, y, z, qw, qx, qy, qz] (world position + quaternion)
        - data.qvel[0:6] = [vx, vy, vz, wx, wy, wz] (world linear + angular velocity)
        - (optional) gyro sensor if available
    """
    def __init__(self, model, data, use_gyro=True):
        self.model = model
        self.data = data
        self.use_gyro = use_gyro
        if use_gyro:
            self.gyro_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SENSOR, 'body_gyro')
            if self.gyro_id == -1:
                print("StateEstimator: 'body_gyro' sensor not found. Falling back to world angular velocity.")
                self.use_gyro = False
            else:
                self.gyro_addr = model.sensor_adr[self.gyro_id]

    def get_state(self) -> DroneState:
        # Position and velocity
        pos = self.data.qpos[0:3].copy()
        vel = self.data.qvel[0:3].copy()

        # Quaternion: MuJoCo uses [w,x,y,z]
        quat_mj = self.data.qpos[3:7]  # [qw, qx, qy, qz]
        # Convert to [x, y, z, w] for scipy
        quat_scipy = np.roll(quat_mj, -1)   # [qx, qy, qz, qw]
        r = Rotation.from_quat(quat_scipy)
        # 'ZYX' gives yaw, pitch, roll
        yaw, pitch, roll = r.as_euler('ZYX', degrees=False)

        # Body rates
        if self.use_gyro:
            body_rates = self.data.sensordata[self.gyro_addr:self.gyro_addr+3].copy()
        else:
            # Convert world angular velocity to body frame using current rotation
            world_rates = self.data.qvel[3:6]
            # Rotate world rates to body: body_rates = R^T * world_rates
            R_mat = r.as_matrix()  # body->world
            body_rates = R_mat.T @ world_rates
        return DroneState(pos=pos, vel=vel, roll=roll, pitch=pitch, yaw=yaw, body_rates=body_rates)