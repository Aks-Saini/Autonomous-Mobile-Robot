# Autonomous Mobile Robot (AMR)

This repository holds the ROS 2 Jazzy software stack and ESP32 firmware for a ~10 kg, 2WD differential-drive Autonomous Mobile Robot I built in November 2026 during my first semester of M.Tech Robotics at IIT Delhi under Prof. Sunil Jha. 

## Commands to run the robot

ros2 launch amr_bringup robot_base.launch.py
\nros2 launch sllidar_ros2 sllidar_s2e_launch.py frame_id:=laser_frame
\nros2 launch foxglove_bridge foxglove_bridge_launch.xml
\nros2 launch amr_bringup nav2.launch.py

