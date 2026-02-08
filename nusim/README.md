# nusim

## Overview

`nusim` is a 2D simulator for the TurtleBot3-burger robot. The simulator currently publishes the robot’s true pose using TF and visualizes the arena walls and obstacles in RViz. It also publishes simulated sensor data based on the current robot position in the simulator. All obstacles, walls, robot poses that are in the red namespace are the true values. The simulator is eventually mintended to support the development of SLAM algorithms. 

## Launch Files

Run `ros2 launch nusim nusim.launch.xml` to start the node. 

This launch file launches the NuSimulator node with configurable parameters loaded from a yaml file. The yaml file is stored 
in the config directory. The default file is config/basic_world.yaml. To specify a custom file, 
run `ros2 launch nusim nusim.launch.xml config_file:=name_of_config_file`

When launched, the simulator currently:

- Starts the `nusim` node
- Publishes arena walls and obstacles as RViz markers
- Publishes a timestep counter
- Broadcasts the robot’s true pose using TF
- Subscribes to incoming encoder data
- Publishes simulated sensor data based on the robot's position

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


These parameters can be specified in config/basic_world.yaml and nuturtle_description/config/diff_params.yaml Note, obstacles.x and obstacles.y must have the same length, or the node will throw an error. 

## RViz Screenshot

The following image shows the simulator running in RViz when launched using `nusim.launch.py`, including the arena walls and obstacles:

![NuSim RViz Screenshot](images/nusim1.png)
