# tb3_task4_ekf

ROS 2 (`ament_python`) package for **Task 4: Sensor Fusion with EKF** using `robot_localization`.

## Build

```bash
unzip tb3_task4_ekf.zip -d ~/ros2_ws/src/
cd ~/ros2_ws
colcon build --packages-select tb3_task4_ekf
source install/setup.bash
```

## Run

Verify your IMU topic name first (`ros2 topic list | grep -i imu`), and update `imu0` in `config/ekf.yaml` if it is `/imu/data` instead of `/imu`.

```bash
ros2 launch tb3_task4_ekf ekf_fusion.launch.py use_sim_time:=true output_prefix:=runs/task4_ekf_compare
```

Drive a closed loop with teleop, return to start, and press `Ctrl+C` to generate the CSV and comparison plot.
