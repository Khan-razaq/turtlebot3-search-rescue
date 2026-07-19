# TurtleBot3 Search-and-Rescue

An autonomous search-and-rescue robot built on TurtleBot3 in ROS2 (Humble) and Gazebo.
The robot uses SLAM to map an unknown indoor environment, autonomously navigates and
explores it, and uses AprilTag detection to identify and localize "victim" markers,
flagging their positions for recovery.

Core algorithms (SLAM, particle-filter localization, and path planning) are implemented
from scratch to build mechanism-level understanding, using ROS2/TurtleBot3/Gazebo as the
supporting infrastructure.

**Status:** In progress.

## Planned components
- ROS2 + TurtleBot3 Gazebo simulation setup
- Occupancy-grid mapping / SLAM
- Particle-filter localization
- Path planning (BFS, Dijkstra, A*)
- AprilTag detection for victim markers
- Full autonomous search-and-rescue behavior
