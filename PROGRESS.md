# Daily Progress

## Day 1
- To run TurtleBot3, export the model first: `export TURTLEBOT3_MODEL=burger`
- Launch in Gazebo: `ros2 launch turtlebot3_gazebo empty_world.launch.py`
- Teleop with default keys (u/i/o/j/k/l): `ros2 run teleop_twist_keyboard teleop_twist_keyboard`
- For arrow keys instead of u/i/o, use key_teleop: `ros2 run key_teleop key_teleop --ros-args -r key_vel:=cmd_vel`

- Ran SLAM (cartographer) in Gazebo and mapped the world; studied how SLAM works (localization + mapping, scan matching, occupancy grid, ray casting).
- Created slam_mapper Python package; wrote first rclpy subscriber node (listener) from scratch and tested it with ros2 topic pub.

## Day 2
- Learned OOP behind the rclpy node: class = blueprint, `Listener(Node)` inherits (is-a Node), `self` = the specific object, `__init__` runs once per object, `super().__init__()` runs the parent Node setup.

- Learned BFS: flood spreads ring by ring, ring number = distance, first touch of goal = shortest path; diagonals are a choice; the path is made of the search steps, not a separate step.

- Wrote BFS from scratch in `bfs.py` on a toy 5x5 grid: `deque` queue + `came_from` dict for visited-tracking and backtrace.

- Wrote `map_loader.py`: loads `map.yaml`/`map.pgm` into a 0=free/1=wall grid; `cell_to_world` / `world_to_cell` conversion (with image-row to world-y flip); round-trip verified.

- Ran BFS on the real saved map in `plan_path.py`; got a valid path in cells and meters.

- Switched burger -> waffle (camera needed for AprilTag later); set `export TURTLEBOT3_MODEL=waffle` in `~/.bashrc`.

- Hit the odom-vs-map frame problem (different zero-points, robot didn't line up with map). Fix = localization.

- Ran AMCL on the saved map, set initial pose in RViz (2D Pose Estimate); laser scan on walls = good. AMCL is itself a particle filter (will build one from scratch later).

- Wrote `driver.py`: reads pose from `/amcl_pose` (map frame), turn-then-go control, publishes `/cmd_vel`; robot drives BFS path to goal.

- Added click-to-goal via `/goal_pose` (RViz 2D Goal Pose), replans on each click.

- Added obstacle inflation (`inflate_grid`): grows walls by robot radius (~0.15 m) so the path keeps clear of walls.

- Published planned path on `/bfs_path` so RViz draws the route (for comparing BFS/Dijkstra/A* later).