from .OnnxController import OnnxController
from .utils import get_damping_cmd, normalize, angle_between_quats

from unitree_sdk2py.core.channel import ChannelPublisher, ChannelSubscriber, ChannelFactoryInitialize
from unitree_sdk2py.utils.thread import RecurrentThread

from unitree_sdk2py.idl.unitree_go.msg.dds_ import SportModeState_, LowCmd_, LowState_, Go2FrontVideoData_
from unitree_sdk2py.idl.sensor_msgs.msg.dds_ import PointCloud2_, PointField_
from unitree_sdk2py.idl.default import unitree_go_msg_dds__LowCmd_, unitree_go_msg_dds__LowState_, unitree_go_msg_dds__SportModeState_, sensor_msgs_msg_dds__PointField_Constants_PointCloud2_

from unitree_sdk2py.comm.motion_switcher.motion_switcher_client import MotionSwitcherClient
from unitree_sdk2py.go2.sport.sport_client import SportClient

from time import sleep
import numpy as np
from pathlib import Path
import pypcd4

import matplotlib
matplotlib.use('TkAgg')
import matplotlib.pyplot as plt

class Go2:
    def __init__(self, lidar_rays=[], rotation_bias=0, show_rangefinder=False):
        self.shows_plt = False
        self.counter = 0

        ## this will not work in sim, only in real
        try:
            self.sc = SportClient()  
            self.sc.SetTimeout(1.0)
            self.sc.Init()

            self.msc = MotionSwitcherClient()
            self.msc.SetTimeout(1.0)
            self.msc.Init()

            status, result = self.msc.CheckMode()
            while result['name']:
                self.sc.StandDown()
                self.msc.ReleaseMode()
                status, result = self.msc.CheckMode()
                time.sleep(1)
        except Exception:
            print("Sim detected as MotionSwitcherClient and SportClient are not available (timed out)")

            
        policy = Path(__file__).parent / "policy.onnx"
        self.controller = OnnxController(policy, "actions")


        self.sportmodestate = unitree_go_msg_dds__SportModeState_()
        self.sportmodestate_subscriber = ChannelSubscriber("rt/sportmodestate", SportModeState_)
        self.sportmodestate_subscriber.Init(self.sportmodestate_handler, 10)


        self.rotation_bias = rotation_bias
        self.lowcmd = unitree_go_msg_dds__LowCmd_()
        self.lowcmd_writer = ChannelPublisher("rt/lowcmd", LowCmd_)
        self.lowcmd_writer.Init()

        self.stood_up = False
        self.standup_sequence = None

        self.mode = "blocked"
        self.current_counter = 0 # this tracks the nummber of calls to the current mode/command for some kind of time tracking :)
        # should work well enough with 500Hz control loop
        self.lowstate_subscriber = ChannelSubscriber("rt/lowstate", LowState_)
        self.lowstate_subscriber.Init(self.lowstate_handler, 10)

        #_, self.lidar_sample_rays = normalize(np.array(lidar_rays))
        #self.lidar_subscriber = ChannelSubscriber("rt/utlidar/cloud", PointCloud2_)
        #self.lidar_subscriber.Init(self.lidar_handler, 10)

        # rangefinder
        self.rangefinder_resolution = (10, 15) # pixels
        self.show_rangefinder = show_rangefinder
        
        self.rangefinder_subscriber = ChannelSubscriber("rt/realsense/depth", Go2FrontVideoData_)
        self.rangefinder_subscriber.Init(self.rangefinder_handler, 10)

        self.resolution_to_angle_map = [np.linspace(-43.5, 43.5, self.rangefinder_resolution[0]), np.linspace(-28, 28, self.rangefinder_resolution[1])]





    ## Handlers
    def sportmodestate_handler(self, msg: SportModeState_):
        #print("SPORTMODESTATE:", msg.position)
        self.sportmodestate = msg

    def lowstate_handler(self, msg: LowState_):
        #print(dir(self))
        self.lowstate = msg
        match self.mode:
            case "blocked":
                pass#return 
            case "standup":
                if self.standup_sequence is None:
                    self.standup_sequence = self.controller.standup(msg, t=self.standup_duration)
                self.lowcmd = self.standup_sequence.pop(0)
                if len(self.standup_sequence) == 0:
                    self.stood_up = True
                    self.mode = "blocked"
            case "damp":
                # emergency stop
                self.lowcmd = get_damping_cmd()


            case "move":
                #sportmodestate = self.sportmodestate_subscriber.Read()
                self.lowcmd = self.controller.get_cmd(msg, self.sportmodestate, movement=self.command)

        self.current_counter += 1
        self.lowcmd_writer.Write(self.lowcmd)

    def lidar_handler(self, msg: PointCloud2_):
        if len(self.lidar_sample_rays) == 0:
            return
        msg.data = bytes(msg.data)
        pc = pypcd4.PointCloud.from_msg(msg)
        #print(pc.fields)

        arr = np.nan_to_num(pc.numpy(("x", "y", "z")), nan=1e9)
        #print(arr[np.isnan(arr)].shape, arr.shape)
        arr_lengths, arr_normalized = normalize(arr)

        # filter out very high values
        mask = (arr_lengths < 10) & (arr_lengths > 0)
        arr = arr[mask]
        arr_normalized = arr_normalized[mask]
        arr_lengths = arr_lengths[mask]

        #arr3d = np.repeat(arr_normalized[:, :, np.newaxis], self.lidar_sample_rays.shape[0], axis=2)

        #differences = np.abs((arr3d - np.reshape(self.lidar_sample_rays, (*self.lidar_sample_rays.shape, 1))).sum(axis=1))

        dotproducts = np.dot(self.lidar_sample_rays, arr_normalized.T)

        k = 4
        idx = np.argpartition(dotproducts, -k)[:, -k:] # the 4 rays closest to the desired samples

        #print(arr.shape, dotproducts.shape, idx.shape)
        #print(arr_lengths[idx], 
        #    arr[idx, :],
            #arr_normalized[idx, :],
            #self.lidar_sample_rays, 
            #dotproducts[0, idx], 
            #dotproducts[np.isnan(dotproducts)].shape,
            #dotproducts[dotproducts == 0].shape
        #)

        if False and self.counter % 50 == 0:
            #self.shows_plt = True
            # only called once
            
            #arr_lengths = arr_lengths[arr_lengths < 10]#!= np.inf]
            plt.hist(arr_lengths, bins=50)
            plt.title(self.counter/10)
            plt.show()

        self.counter += 1

    def rangefinder_handler(self, msg: Go2FrontVideoData_):
        arr = np.array(msg.video180p).reshape(self.rangefinder_resolution).astype(np.uint8)

        # decompress
        self.distances = 29.7/255 * arr + 0.3

        if self.show_rangefinder:
            if not hasattr(self, "rangefinder_image"):
                plt.ion()
                self.rangefinder_image = plt.imshow(self.distances)
            else:
                self.rangefinder_image.set_data(self.distances)
            plt.draw()
            plt.pause(0.05)

        #print(self.distances.tolist(), arr.shape)

    ## Actions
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

        if not (vx, vy, wz) == (0,0,0):
            wz += self.rotation_bias

        self.command = [vx, vy, wz]
        self.mode = "move"

        if sync: 
            self.ensure_sync(t)
            self.command = [0,0,0]

        return

    def turn_degrees(self, degree, speed):
        """Turn some degrees at a specified speed.

        Positive values rotate in the mathematically positive direction (left), negative the other way.

        Args:
            degree (float): angle in degrees
            speed (float): angular velocity in rad/s
        """
        starting_rotation = np.array(self.lowstate.imu_state.quaternion)

        self.move(0,0,speed,1,sync=False)

        angle = 0
        while abs(degree) > abs(angle):
            sleep(0.1)
            new_quats = np.array(self.lowstate.imu_state.quaternion)
            angle = angle_between_quats(starting_rotation[[3,0,1,2]], new_quats[[3,0,1,2]])
            #print("angle:", angle)

        self.move(0,0,0,1,sync=False)

    

    ### getter functions
    def get_velocity(self):
        return self.sportmodestate.velocity

    def get_position(self):
        """This position is not tested in the real world.

        Returns:
            list<float>: position of the robot 
        """
        return self.sportmodestate.position

    def ensure_sync(self, wait_time):
        self.current_counter = 0
        while self.current_counter < 500*wait_time: # 500Hz
            sleep(0.02)

    def get_distance_angles(self, angles=[[0,0]]):
        """Based on a list of euler angles (vertical, horizontal), return the distances at these vectors.

        The depth image is rendered at 15x10 pixels (87x58 degrees FOV) with a depth resolution of roughly 1.2cm between 0.3-30m.
        Values below or above these limits get rounded to the limits.

        Args:
            angles (list, optional): _description_. Defaults to [[0,0]].
        """

        results = []
        for angle in angles:
            
            i = []
            er = []
            for m, x in zip(self.resolution_to_angle_map, angle):
                e = np.abs(m - x)
                sort = np.argpartition(e, 2)[:2]
                es = e[sort]
                i.append(sort)
                er.append((es / sum(es))[::-1])

            weights = np.tile(er[0],2) * np.repeat(er[1],2)
            positions = np.vstack((np.tile(i[0],2), np.repeat(i[1],2)))

            weighted = [e*self.distances[d[0],d[1]] for e,d in zip(weights, positions.T)]

            #print(positions, weights, weighted)
                
            result = np.sum(weighted)
            results.append(result)
        return results