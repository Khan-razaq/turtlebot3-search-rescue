# Daily Progress

## Day 1
- To run TurtleBot3, export the model first: `export TURTLEBOT3_MODEL=burger`
- Launch in Gazebo: `ros2 launch turtlebot3_gazebo empty_world.launch.py`
- Teleop with default keys (u/i/o/j/k/l): `ros2 run teleop_twist_keyboard teleop_twist_keyboard`
- For arrow keys instead of u/i/o, use key_teleop: `ros2 run key_teleop key_teleop --ros-args -r key_vel:=cmd_vel`

- Ran SLAM (cartographer) in Gazebo and mapped the world; studied how SLAM works (localization + mapping, scan matching, occupancy grid, ray casting).
- Created slam_mapper Python package; wrote first rclpy subscriber node (listener) from scratch and tested it with ros2 topic pub.
