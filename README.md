# Autonomous Mobile Robot (AMR)

This repository holds the ROS 2 Jazzy software stack and ESP32 firmware for a ~15 kg, 2WD differential-drive Autonomous Mobile Robot I built in November 2026 during my first semester of M.Tech Robotics at IIT Delhi under Prof. Sunil Jha. 

## Build Gallery

| Finished Exterior | Internal Layout & Wiring |
| :---: | :---: |
| ![Final External Look](build_images/final_external_look.jpg) | ![Final Internal View](build_images/final_internal_view.jpeg) |

| Enclosure & LiDAR Mount | Initial Chassis Build |
| :---: | :---: |
| ![Orthographic Top View](build_images/orthro_top_view.jpeg) | ![Initial Chassis Build](build_images/intial_chasis_build.jpeg) |


## Demo Runs

| Indoor (Lab) Run | Outdoor Run |
| :---: | :---: |
| <video src="https://github.com/user-attachments/assets/01b5abb4-0f35-4c9d-a8fa-1011663912c3" width="320" controls></video> | <video src="https://github.com/user-attachments/assets/7177299c-5f7d-49d9-a6b0-10f224f77ef4" width="320" controls></video> |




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
