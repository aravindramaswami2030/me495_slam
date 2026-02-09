# nuturtle_control

Author: Aravind Ramaswami

Date: 02/07/2026

The `nuturtle_control` package provides control, odometry, and sample path generation nodes used for both simulation and real TurtleBot operation. These nodes connect high-level velocity commands with low-level wheel control, estimate robot state via odometry, and provide simple a path generator to test out the other nodes. 

This package is designed to work with both the `nusim` simulator and the physical TurtleBot platform.

## Package Overview

This package implements the following functionality:

- Conversion of `cmd_vel` velocity commands into wheel motor commands
- Conversion of encoder sensor data into joint states
- Odometry estimation
- A simple circular motion command generator
- ROS API integration tests
- A launch file for simulation and real robot operation


The `nuturtlebot_msgs` package (https://github.com/NU-MSR/nuturtlebot_msgs.git) must be cloned into the workspace and checked out on the `ros2` branch

## Node Architecture and Data Flow

This package contains nodes that convert velocity commands into wheel commands, estimate robot state via odometry, and generate simple motion commands to drive the robot in a circle of varying radii at different speeds. 

## Nodes

### `turtle_control`
- Converts `cmd_vel` into wheel angular velocities using differential-drive kinematics
- Converts encoder ticks into wheel angles and angular velocities
- Publishes joint states for use by odometry and visualization
- Uses the `DiffDrive` class from `turtlelib` for all kinematic calculations

### `odometry`
- Uses differential-drive forward kinematics to update pose
- Publishes pose in the `odom` frame
- Publishes velocity in the robot body frame
- Broadcasts TF transforms required for localization and visualization

### `circle`
- Publishes velocity commands at a fixed frequency
- Allows the user to change the radius and speed of the circle via services
- Allows the user to stop or reverse the motion of the robot via services.

## Usage

The nodes in this package can be started using a launch file with the following command: 
```ros2 launch nuturtle_control start_robot.launch.xml cmd_src:=X robot:=Y use_rviz:=Z```

#### X
- circle to start the circle node
- teleop to start the turtlebot3_teleop teleop_twist_keyboard
- none to start nothing, another node not started by this launchfile will publish the cmd_vel commands

#### Y
- nusim: launch the robot in simulator, not the real robot
- localhost: run code on the real robot, simulator node is not launched
- None: Essentially no nodes are launched

#### Z
- true to display rviz
- false to not display rviz (this must be true to robot is localhost)


This shows an example of the real robot moving in a cirlce. After two circles, the 
final odometry position is:


<img width="2560" height="1600" alt="Screenshot from 2026-02-03 21-10-12" src="https://github.com/user-attachments/assets/fb50f1e4-c97d-41f9-b5a8-3c8e7b6cb1c4" />



https://github.com/user-attachments/assets/86d640cd-8e90-4588-8555-b1632884fef4




