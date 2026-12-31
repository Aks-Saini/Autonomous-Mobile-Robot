# Autonomous Mobile Robot (AMR)

This repository holds the ROS 2 Jazzy software stack and ESP32 firmware for a ~15 kg, 2WD differential-drive Autonomous Mobile Robot I built in November 2026 during my first semester of M.Tech Robotics at IIT Delhi under Prof. Sunil Jha. 

## Commands to run the robot
Run each command in a separate terminal:

```bash
ros2 launch amr_bringup robot_base.launch.py
```
```bash
ros2 launch sllidar_ros2 sllidar_s2e_launch.py frame_id:=laser_frame
```
```bash
ros2 launch foxglove_bridge foxglove_bridge_launch.xml
```
```bash
ros2 launch amr_bringup nav2.launch.py
```
