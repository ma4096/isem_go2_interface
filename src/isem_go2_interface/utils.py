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

def angle_between_quats(q1, q2):
    """Calculate the angle in degrees between two quaternions as a rotation around the same axis.

    Args:
        q1 (np.ndarray): The first quaternion in (w,x,y,z) order 
        q2 (np.ndarray): The second quaternion in (w,x,y,z) order
    """

    d1 = quat_to_axis(q1)#[1:]
    d2 = quat_to_axis(q2)#[1:]

    
    # the angle from quat_to_axis is half of the real roation
    angle = 2*(d1[0] - d2[0])*180/np.pi#*np.arccos(np.dot(d1[1:],d2[1:]))
    return angle

def quat_to_axis(q):
    """Convert quaternion from (w,x,y,z, interpreted as w+ix+jy+kz) to (alpha, x_hat, y_hat, z_hat, interpreted as cos(alpha) + sin(alpha)*(ix_hat + jy_hat + kz_hat)).

    Be aware that alpha is only half of the real angle that it is rotated around the axis.

    Args:
        q (np.ndarray): Quaternion to convert

    Returns:
        np.ndarray: [alpha, x_hat, y_hat, z_hat]
    """

    alpha = np.arccos(q[0])
    c = np.sqrt(1-q[0]**2)

    return np.array([
        alpha,
        q[1]/c,
        q[2]/c,
        q[3]/c,
    ])