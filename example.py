from isem_go2_interface import Go2
from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from time import sleep

# Setup the communication with the robot
# This is the only thing that would need to be changed to switch between simulation and the real robot
ChannelFactoryInitialize(0, "eth0")

go2 = Go2()

# We assume a starting position where the robot can raise up safely
go2.standup()
print("Stood up")

# move forward with 0.5m/s and 0.5rad/s for 2 seconds
go2.move(0.5,0,0.5,2)
print("Moved!")
#print(go2.lowstate.imu_state.quaternion)
#go2.move(0,0,0.5,3)
#print(go2.lowstate.imu_state.quaternion)
# move backwards with 1m/s for 2 seconds
go2.move(-1,0,0,2)

sleep(5) # the robot will stand for 5 seconds with a movement command of 0,0,0

go2.damp()
print("Damp!")
# this takes 5s, to stabilize before doing anything else.