# SLAM Node

## Overview

The `slam` node implements a 2D Extended Kalman Filter SLAM (EKF-SLAM) system for a differential drive robot in ROS 2. It estimates the:

- The robot pose in the `map` frame  
- The positions of static cylindrical landmarks in the `map` frame

The EKF maintains a combined state vector of the form: [theta,x,y,m1x,m2x,...]

Where:

- `theta, x, y` represent the robot orientation and position in the map frame  
- `m_i_x, m_i_y` represent the coordinates of landmark i in the map frame  

The `landmarks` node implements a clustering and circle fitting algorithm, which is neccessary to perform slam with lidar data. It generates clusters from lidar data, either simulation or real data, and fits circles to each of them. These circles are used by the slam node. 

## Launch File

### Simulation 

The command `ros2 launch nuslam slam.launch.py robot:=nusim` will start and run the slam simulation in rviz2. You can drive the robot around with your keyboard and see the robot and landmark positions localize. It assumes you know which landmark gives which measurement. 

The command `ros2 launch nuslam unknown_data_assoc.launch.xml` will start and run the slam simulation in rviz2. You can drive the robot around with your keyboard and see the robot and landmark positions localize. This node performes data association using simulated lidar data. 

The command `ros2 launch nuslam landmark_detect.launch.xml robot:=nusim` will start and run the landmark detection node in rviz2. It will take the simulated lidar data and ouput fitted circles. This can be used to visualize the clustering and circle fitting that the slam algorithm uses.


### Real Robot

Ensure your computer and the turtlebot are on the same network. 

Run `ros2 launch nuslam turtlebot_bringup.launch.xml` on the turtlebot.

Run `ros2 launch nuslam pc_bringup.launch.xml` on your computer. 

You can control the motion of the turtlebot using the teleop twist keyboard, which will pop up in a seperate terminal. As the robot moves around, you can see the odometry and slam paths displayed. The robot will also display the detected landmarks. The true landmark positions will be displayed in red. These pulled from nusim/config/basic_world.yaml. 

## Images and Videos

### Slam with known data association (simulation only)

Example Screenshot: <img width="2560" height="1600" alt="slam" src="https://github.com/user-attachments/assets/7f458d15-16e7-42f4-a84b-6b8875bcf107" />


Example Video (running in simulation with known data association): 

[slam.webm](https://github.com/user-attachments/assets/8e905b28-696d-440f-9ed3-f8908b7113cd)

### Slam with unknown data association (simulation)

Video: 

[Screencast from 2026-03-18 01-16-47.webm](https://github.com/user-attachments/assets/456750af-dc41-40a2-9c21-63aa4d3d3f94)

Odometry error:

x: 0.055

y: 0.186

theta: 17.175 (degrees)


Slam error:

x: 0.000

y: 0.001

theta: 0.2 (degrees)


### Slam on the real robot

Rviz screenshot: 

<img width="2560" height="1600" alt="Screenshot from 2026-03-15 19-48-36" src="https://github.com/user-attachments/assets/53fe3334-24c9-47ed-97cf-12289ec39034" />

Video:

The error was measured relative to the robot's starting position. 


https://github.com/user-attachments/assets/011837b8-3606-498c-800b-1b308a42d6fb



Slam error:

x: 0.026

y: -0.025

theta: -0.197 (degrees)

Odometry error:

x: -0.080

y: -0.180

theta: 9.626 (degrees)

The slam performed better than the odometry (as expected).




