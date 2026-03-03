# nusim

## Overview

`nusim` is a 2D simulator for the TurtleBot3-burger robot. The simulator currently publishes the robot’s true pose using TF and visualizes the arena walls and obstacles in RViz. All obstacles, walls, robot poses that are in the red namespace are the true values. It also publishes simulated noisy lidar data based on the current robot position in the simulator. It also publishes noisy fake relative sensor information to the obstacles. It also adds noisy to incoming wheel commands and simulates wheel slippage to generate realistic encoder readings. It also simulates collisions between the robot and any obstacles. 

## Launch Files

Run `ros2 launch nusim nusim.launch.xml` to start the node. 

This launch file launches the NuSimulator node with configurable parameters loaded from a yaml file. The yaml file is stored 
in the config directory. The default file is config/basic_world.yaml. To specify a custom file, 
run `ros2 launch nusim nusim.launch.xml config_file:=name_of_config_file`. 

When launched, the simulator currently:

- Starts the `nusim` node
- Publishes arena walls and true obstacles as RViz markers
- Publishes a timestep counter
- Broadcasts the robot’s true pose using TF
- Subscribes to incoming encoder data
- Subscribes to any incoming wheel commands 
- Adds noise to the wheel commands to simulate noisy velocity information 
- Adds wheel slipping so the odometry will differ from the true robot position
- Publishes noisy simulated lidar based on the robot's position
- Publishes noisy fake relative sensor data to the landmarks 
- Publishes the true robot path

## Parameters

The following ROS parameters can be used to configure the simulator behavior and environment:

| Parameter | Description |
|---------- |-------------|
| `rate`  | Simulation update rate in Hz |
| `x0` | Initial x-position of the robot in the world frame |
| `y0` | Initial y-position of the robot in the world frame |
| `theta0` | Initial orientation of the robot |
| `arena_x`  | Length of the arena in the x-direction |
| `arena_y` | Length of the arena in the y-direction |
| `obstacles.x` | x positions of circular obstacles |
| `obstacles.y`  | y positions of circular obstacles |
| `obstacles.r`  | Radius of each circular obstacle |
|`motor_cmd_per_rad_sec`| Conversion between mcu and rad/s |
|`encoder_ticks_per_rad`| Conversion between encoder ticks |
|`track_width`| Perpendicular distance between left and right wheels |
|`wheel_radius`| Radius of the wheels |
|`input_noise`| Variance of guassian noise added to incoming wheel commands |
|`slip_fraction`| Relative to 1, how much should the wheels slip over each rotation |
|`max_range`| Maximum range of the fake sensor |
|`collision_radius`| Minimum distance between robot and obstacle before collision occurs|
|`min_laser_range`| Minimum valid laser distance |
|`max_laser_range`| Maximum valid laser distance |
|`angle_increment`| Angle change between each distance measurement |
|`laser_samples`| How many measurements in one completion revolution |
|`laser_resolution`| laser resolution |
|`laser_noise`| Variance of gaussian noise added onto laser distance measurements |


These parameters can be specified in config/basic_world.yaml and nuturtle_description/config/diff_params.yaml and config/sensor.yaml Note, obstacles.x and obstacles.y must have the same length, or the node will throw an error. config/sensor.yaml controls the noise and laser parameters and should be tuned based on the real system parameters. 

## RViz Screenshot

The following image shows the simulator running in RViz when launched using `nusim.launch.py`, including the arena walls and obstacles:

![NuSim RViz Screenshot](images/nusim1.png)


