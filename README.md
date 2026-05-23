# Unitree Go2 robot interface
Simple interface to make the Go2 walk using lowlevel commands, both in sim and real.
This interface is used in our lecture SMS - Smart Machine Systems by the [ISEM](https://www.tuhh.de/isem/en/welcome-1). Also see [unitree_sdk2_docker](https://github.com/ma4096/unitree_sdk2_docker) for a full easy-to-use development environment (unix only).

## Installation
1. Clone the repo
2. `pip install -e .`
    - `unitree_sdk2_python` (package name: `unitree_sdk2py`) must already be installed.

## Usage
See `example.py`. This interface should work with a simulation not running in relatime, as it assumes the topic `rt/lowstate` to get updates at 500Hz with no other method to measure time.

Simulation is available using [unitree_mujoco](https://github.com/ma4096/unitree_mujoco), while we use our own fork with an integrated LiDAR sensor (https://github.com/ma4096/unitree_mujoco).

## Todo
- Make sensors available

## Takeaways
- The used `policy.onnx` uses a different order of the legs compared to the unitree sdk:
    - FL, FR, RL, RR vs FR, FL, RR, RL
- The policy should be used at 50Hz, with linear interpolations to send commands to the bot at 500Hz.
- The policy needs to be started in its default position, for which we use a hard-coded position.

## Credits
- `policy.onnx`: https://github.com/qiayuanl/unitree_bringup/blob/master/config/go2/policy.onnx
- The `OnnxController.py` was adapted from https://github.com/discoverse-dev/MuJoCo-LiDAR/blob/main/examples/unitree_go2.py