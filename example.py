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

sleep(3) # the robot will stand for 3 seconds with a movement command of 0,0,0



go2.turn_degrees(-90, -1)

print("Now to a more complex example:")
print("We will take measurements from the depth camera mounted at the head. The camera is not visible in the sim.")
print("The value will be between 0.3m and 28.8m, with objects further away being shown as the upper limit (and vice versa)")

distances = go2.get_distance_angles([[0,-43], [0,0], [0,43]])

print("The distance at -43° (to the left):", distances[0])
print("The distance at the center (0 degrees to the left, and 0 up):", distances[1])
print("The distance at 43° (to the right):", distances[2])

print("These can be used to, e.g., walk until an object is 0.5m in front of the robot:")

go2.move(0.5, 0, 0, 1, sync=False) # this will make the robot walk forward until another command is written.

i = 0
while i < 1000:
    distance = go2.get_distance_angles([[0,0]])
    print("Measured distance:", distance[0])
    if distance[0] < 0.5:
        print("An object was detected and the robot will now stop")
        break
    i += 1
    sleep(0.1)

if i == 1000:
    print("There was no object detected, so we'll just stop :)")

go2.move(0,0,0,1) # stop moving


print("This is the end of this tutorial :) Now observe the shutdown:")
go2.damp()
print("Damp!")

print("If you click onto the simulation, you can reset it by pressing 'Backspace'.")
# this takes 5s, to stabilize before doing anything else.