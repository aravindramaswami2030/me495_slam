# Nuturtle  Description
URDF files for Nuturtle turtlebot3_burger
* `ros2 launch nuturtle_description load_one.launch.xml color:=green` to see the robot in rviz.
* `ros2 launch nuturtle_description load_all.launch.xml` to see four copies of the robot in rviz.
![](images/four_robots_rviz.png)
* The rqt_graph when all four robots are visualized (Nodes Only, Hide Debug) is:
![](images/rosgraph.svg)

# Launch File Details
* `ros2 launch nuturtle_description load_one.launch.xml -s`
  Arguments (pass arguments as '<name>:=<value>'):

    'use_jsp':
        Controls whether joint_state_publisher is launched
        (default: 'true')

    'use_rviz':
        Path to rviz config file relative to the share directory
        (default: 'true')

    'color':
        Possible colors for base_link: choices are red, green, blue purple. Default is purple. Valid choices are: ['red', 'green', 'blue', 'purple']
        (default: 'purple')
* `ros2 launch nuturtle_description load_all.launch.xml -s`
  Arguments (pass arguments as '<name>:=<value>'):

    'use_jsp':
        Controls whether joint_state_publisher is launched
        (default: 'true')

    'use_rviz':
        Path to rviz config file relative to the share directory
        (default: 'true')

    'color':
        Possible colors for base_link: choices are red, green, blue purple. Default is purple. Valid choices are: ['red', 'green', 'blue', 'purple']
        (default: 'purple')