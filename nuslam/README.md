# SLAM Node

## Overview

The `slam` node implements a 2D Extended Kalman Filter SLAM (EKF-SLAM) system for a differential drive robot in ROS 2. It estimates the:

- The robot pose in the `map` frame  
- The positions of static cylindrical landmarks in the `map` frame

The EKF maintains a combined state vector of the form: [theta,x,y,m1x,m2x,...]

Where:

- `theta, x, y` represent the robot orientation and position in the map frame  
- `m_i_x, m_i_y` represent the coordinates of landmark i in the map frame  

## Launch File

The command `ros2 launch nuslam slam.launch.py robot:=nusim` will start and run the slam simulation in rviz2. You can drive the robot around with your keyboard and see the robot and landmark positions localize. 

## RVIZ

Example Screenshot: <img width="2560" height="1600" alt="slam" src="https://github.com/user-attachments/assets/7f458d15-16e7-42f4-a84b-6b8875bcf107" />


Example Video: 

[slam.webm](https://github.com/user-attachments/assets/8e905b28-696d-440f-9ed3-f8908b7113cd)


