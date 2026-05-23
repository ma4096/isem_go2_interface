import onnxruntime as rt
from pathlib import Path

import numpy as np
#from scipy.spatial.transform import Rotation

#from mujoco_lidar import MjLidarWrapper, scan_gen
from unitree_sdk2py.idl.unitree_go.msg.dds_ import LowCmd_
from unitree_sdk2py.idl.default import unitree_go_msg_dds__LowCmd_

from unitree_sdk2py.utils.crc import CRC

_HERE = Path(__file__).parent
_ONNX_DIR = _HERE / "go2_policy.onnx"

_JOINT_NUM = 12

# the go2_policy.onnx apparently uses the legs in order FL, FR, RL, RR (at least the MuJoCo-LiDAR example has this configuration)
# the unitree-mujoco unitree_sdk2py_bridge.py and go2.xml use the order FR, FL, RR, RL. This should also be used by the real robot
_ACTUATOR_TRANSLATOR = {
    0: 3, 1: 4, 2: 5, # FL -> FR
    3: 0, 4: 1, 5: 2, # FR -> FL
    6: 9, 7: 10, 8: 11, # RL -> RR
    9: 6, 10: 7, 11: 8 # RR -> RL
}
_ACTUATOR_TRANSLATOR_LIST = list(_ACTUATOR_TRANSLATOR.values())


# quaternion helper
def quat_to_rot_matrix(q):
    # q = [w, x, y, z]
    w, x, y, z = q
    mat = np.array([
        [1 - 2*(y*y + z*z),     2*(x*y - z*w),       2*(x*z + y*w)],
        [2*(x*y + z*w),         1 - 2*(x*x + z*z),   2*(y*z - x*w)],
        [2*(x*z - y*w),         2*(y*z + x*w),       1 - 2*(x*x + y*y)]
    ])
    return mat


class OnnxController:
    """ONNX controller for the Go-2 robot.
    
    Mainly copied from https://github.com/discoverse-dev/MuJoCo-LiDAR/blob/main/examples/unitree_go2.py, with heavy adaptations to work with the unitree_mujoco simulation.
    """

    def __init__(
        self,
        policy_path: str,
        output_names,
        default_angles = np.array([0.1, 0.9, -1.8, -0.1, 0.9, -1.8, 0.1, 0.9, -1.8, -0.1, 0.9, -1.8]),
        action_scale: float = 0.45,
        stand: bool = False,
        control_frequency = 500, # Hz, how often a message is send to the robot (for interpolation)
        command_frequency = 50 # Hz, how often to ask the RL policy for a new command
    ):
        self._output_names = [output_names]
        self._policy = rt.InferenceSession(policy_path, providers=["CPUExecutionProvider"])

        self._action_scale = action_scale
        self._default_angles = default_angles
        self._last_action = np.zeros_like(default_angles, dtype=np.float32)
        self._last_transformed_positions = self.transform_raw_pred(self._last_action)

        #self._n_substeps = n_substeps
        self.n_samples = int(control_frequency / command_frequency)
        self.counter = self.n_samples - 1
        self.control_frequency = control_frequency

        #self.integrator = IMUVelocityIntegrator()
        self.crc = CRC()

    def get_lowstate_obs(self, lowstate, sportmodestate, command=[0,0,0]):
        """Creates observation based on a lowstate message and passed movement list"""
        linvel = sportmodestate.velocity#self.integrator.step(lowstate.imu_state.accelerometer, lowstate.imu_state.quaternion, 0.002)
        gyro = lowstate.imu_state.gyroscope # check :)
        #print("GYRO:", gyro)
        imu_xmat = quat_to_rot_matrix(lowstate.imu_state.quaternion)#Rotation.from_quat(lowstate.quaternion)
        gravity = imu_xmat.T @ np.array([0,0,-1]) # check :)
        #print("GRAVITY:", gravity)
        
        joint_angles = np.array([x.q for x in lowstate.motor_state[:12]])[_ACTUATOR_TRANSLATOR_LIST] - self._default_angles
        joint_velocities = np.array([x.dq for x in lowstate.motor_state[:12]])[_ACTUATOR_TRANSLATOR_LIST]

        #print("\n".join([str(len(x)) if isinstance(x, list) else str(x.shape) for x in [linvel, gyro, gravity, joint_angles, joint_velocities, self._last_action, command]]))
        obs = np.hstack(
            [linvel, gyro, gravity, joint_angles, joint_velocities, self._last_action, command]
        )
        return obs.astype(np.float32)

    def transform_raw_pred(self, pred):
        return pred * self._action_scale + self._default_angles

    def get_prediction(self, obs):
        #print(obs)
        onnx_input = {"obs": obs.reshape(1,-1)}
        onnx_pred = self._policy.run(self._output_names, onnx_input)[0][0] 
        self._last_action = onnx_pred.copy()
        pred = self.transform_raw_pred(onnx_pred)

        #print(pred)
        return pred

    def pred_to_cmd(self, pred):
        """Transform a prediction to a new ready-to-send command

        Args:
            pred (np.ndarray): float32 array of length 12 

        Returns:
            LowLevelCommand_: command to send to the robot via DDS (rt/lowcmd) 
        """
        cmd = unitree_go_msg_dds__LowCmd_()
        cmd.head = [0xFE, 0xEF]
        cmd.level_flag = 0xFF
        for i in range(12):
            cmd.motor_cmd[i].mode = 0x01
            cmd.motor_cmd[i].q = float(pred[_ACTUATOR_TRANSLATOR_LIST[i]])
            cmd.motor_cmd[i].dq = 0
            cmd.motor_cmd[i].kp = 60.0
            cmd.motor_cmd[i].kd = 5.0

        # cyclic redundancy check
        cmd.crc = self.crc.Crc(cmd)
        return cmd

    def interpolate_pred(self, pred_start, pred_goal):
        return np.linspace(pred_start, pred_goal, self.n_samples, endpoint=False)

    def get_cmd(self, lowstate, sportmodestate, movement=[0,0,0]):
        """Full pipe from observation to sendable commands"""
        if self.counter != self.n_samples-1:
            self.counter += 1
        else:
            obs = self.get_lowstate_obs(lowstate, sportmodestate, command=movement)
            pred = self.get_prediction(obs)
            self.pred_queue = self.interpolate_pred(self._last_transformed_positions, pred)

            self._last_transformed_positions = pred.copy()
            self.counter = 0
        
        pred = self.pred_queue[self.counter]
        cmd = self.pred_to_cmd(pred)
        #print(self.counter, pred)
        return cmd

    def standup(self, lowstate, t=2):
        """This brings the robot from a sitting position to the "starting position".

        Only call this as the first call to this object.
        """
        current_pos = np.array([x.q for x in lowstate.motor_state[:12]])[_ACTUATOR_TRANSLATOR_LIST]
        interpolation = np.linspace(current_pos, self._default_angles, t*self.control_frequency, endpoint=False)

        return [self.pred_to_cmd(x) for x in interpolation]
