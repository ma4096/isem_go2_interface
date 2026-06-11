from unitree_sdk2py.idl.unitree_go.msg.dds_ import LowCmd_
from unitree_sdk2py.idl.default import unitree_go_msg_dds__LowCmd_

import numpy as np

def get_damping_cmd():
    cmd = unitree_go_msg_dds__LowCmd_()

    for i in range(12):
        cmd.motor_cmd[i].kd = 5 # TODO: copy parameters from real robot by listening to lowcmd topic when calling damp
        cmd.motor_cmd[i].kp = 0

    return cmd

def normalize(b):
    """Decompose a list of vectors into length and direction

    Args:
        b (np.ndarray): Array of size m*n

    Returns:
        np.ndarray, np.ndarray: Length and direction
    """
    if len(b) == 0:
        return [], []
    s = b*b
    lengths = np.sqrt((s).sum(axis=1))
    return lengths, (b.T / lengths).T