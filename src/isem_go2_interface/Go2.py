from .OnnxController import OnnxController
from .utils import get_damping_cmd

from unitree_sdk2py.core.channel import ChannelPublisher, ChannelSubscriber, ChannelFactoryInitialize
from unitree_sdk2py.utils.thread import RecurrentThread

from unitree_sdk2py.idl.unitree_go.msg.dds_ import SportModeState_
from unitree_sdk2py.idl.unitree_go.msg.dds_ import LowCmd_
from unitree_sdk2py.idl.unitree_go.msg.dds_ import LowState_
from unitree_sdk2py.idl.default import unitree_go_msg_dds__LowCmd_
from unitree_sdk2py.idl.default import unitree_go_msg_dds__LowState_

from time import sleep
import numpy as np
from pathlib import Path

class Go2:
    def __init__(self):
        policy = Path(__file__).parent / "policy.onnx"
        self.controller = OnnxController(policy, "actions")


        self.sportmodestate_subscriber = ChannelSubscriber("rt/sportmodestate", SportModeState_)
        self.sportmodestate_subscriber.Init()

        self.lowcmd_writer = ChannelPublisher("rt/lowcmd", LowCmd_)
        self.lowcmd_writer.Init()

        self.stood_up = False
        self.standup_sequence = None

        self.mode = "blocked"
        self.current_counter = 0 # this tracks the nummber of calls to the current mode/command for some kind of time tracking :)
        # should work well enough with 500Hz control loop
        self.lowstate_subscriber = ChannelSubscriber("rt/lowstate", LowState_)
        self.lowstate_subscriber.Init(self.lowstate_handler, 10)

    def lowstate_handler(self, msg: LowState_):
        #print(dir(self))
        match self.mode:
            case "blocked":
                return
            case "standup":
                if self.standup_sequence is None:
                    self.standup_sequence = self.controller.standup(msg, t=self.standup_duration)
                cmd = self.standup_sequence.pop(0)
                if len(self.standup_sequence) == 0:
                    self.stood_up = True
                    self.mode = "blocked"
            case "damp":
                # emergency stop
                cmd = get_damping_cmd()


            case "move":
                sportmodestate = self.sportmodestate_subscriber.Read()
                cmd = self.controller.get_cmd(msg, sportmodestate, movement=self.command)

        self.current_counter += 1
        self.lowcmd_writer.Write(cmd)

    def standup(self, t=2, sync=True):
        """Standup from a normal laying position.

        Args:
            t (float, optional): Time in seconds to stand up. Defaults to 2.
            sync (bool, optional): Terminate after stand up sequence is complete. Defaults to True.
        """
        assert t >= 2, "Standup duration not long enough"
        self.standup_duration = t
        self.mode = "standup"
        if sync: self.ensure_sync(t)

    def damp(self):
        """Emergency stop

        Releases all motors instantly and lets them resist to fast movements
        """
        self.mode = "damp"
        self.standup = False
        sleep(5)

    def move(self, vx, vy, wz, t, sync=True):
        """Let the robot track a velocity for some time

        Each velocity should be below 1m/s or 1rad/s. The duration should be below 5s.

        Args:
            vx (float): Front/back velocity
            vy (float): Right/left velocity
            wz (float): Rotational speed around the (vertical upwards) z-axis 
            t (float): Duration until it stops moving again. If sync=False, this is ignored
            sync (bool, optional): If true, this function terminates when the duration is over. If false, returns instantly and blocks the movement from being stopped after the passed duration. Be careful! Defaults to True.

        Raises:
            ValueError: If the velocities/durations are outside the given limits
            ValueError: If the robot was not yet stood up (see Go2.standup) or Go2.damp was called. This would cause incorrect behaviour, potentially dangerous (in real).
        """
        if not (abs(vx) <= 1 and abs(vy) <= 1 and abs(wz) <= 1 and t < 5):
            raise ValueError(f"Passed vx={vx}m/s, vy={vy}m/s, wz={wz}rad/s and t={t}s. One of the values is outside the safe range (1m/s, 1rad/s or 5s) and the execution was blocked.")
        if not self.stood_up:
            raise ValueError("The robot is not in a defined standing position. Call Go2.standup() to stand up. If there was a call to damp, please stop the program, reposition the robot and start again.")
        self.command = [vx, vy, wz] # maybe include safety chack here?
        self.mode = "move"

        if sync: 
            self.ensure_sync(t)
            self.command = [0,0,0]

        return

    def ensure_sync(self, wait_time):
        self.current_counter = 0
        while self.current_counter < 500*wait_time: # 500Hz
            sleep(0.02)