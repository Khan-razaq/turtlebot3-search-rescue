import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped, PoseStamped
from nav_msgs.msg import Path
from geometry_msgs.msg import Twist

from map_loader import load_map, cell_to_world, world_to_cell
from plan_path import bfs


# ---- tuning knobs (safe values for TurtleBot3 burger) ----
ROBOT_RADIUS = 0.15    # meters, waffle radius + a little safety margin
DRIVE_SPEED     = 0.15    # m/s forward
TURN_SPEED      = 0.4     # rad/s when rotating in place
REACH_THRESH    = 0.15    # m: "close enough" to a waypoint
ANGLE_THRESH    = 0.10    # rad (~6 deg): "aimed well enough" to drive
WAYPOINT_STRIDE = 5       # use every Nth path cell (149 cells -> ~30 waypoints)
GOAL_CELL       = (95, 100)   # a free cell we validated earlier


def normalize_angle(a):
    # squash any angle into [-pi, pi] so 359deg vs 1deg behave sanely
    return math.atan2(math.sin(a), math.cos(a))


def yaw_from_quaternion(q):
    # pull the flat-ground heading (yaw) out of the odom quaternion
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Driver(Node):
    def __init__(self):
        super().__init__('bfs_driver')

        # map + conversion setup
        self.grid, self.resolution, self.origin = load_map("/home/rak/turtlebot3-search-rescue/src/map.yaml")
        from map_loader import inflate_grid
        self.grid = inflate_grid(self.grid, self.resolution, ROBOT_RADIUS)
        self.total_rows = self.grid.shape[0]

        self.pose = None          # (x, y, yaw) once odom arrives
        self.waypoints = None     # list of (x, y) in meters
        self.wp_index = 0
        self.done = False

        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.pose_cb, 10)
        self.create_subscription(PoseStamped, '/goal_pose', self.goal_cb, 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.path_pub = self.create_publisher(Path, '/bfs_path', 10)

        # control loop at 10 Hz
        self.create_timer(0.1, self.control_loop)
        self.get_logger().info("driver started, waiting for odom...")

    def pose_cb(self, msg):
        p = msg.pose.pose.position
        yaw = yaw_from_quaternion(msg.pose.pose.orientation)
        self.pose = (p.x, p.y, yaw)

    def goal_cb(self, msg):
        if self.pose is None:
            self.get_logger().warn("goal received but robot position unknown yet, nudge the robot once")
            return

        gx = msg.pose.position.x
        gy = msg.pose.position.y
        goal_cell = world_to_cell(gx, gy, self.resolution, self.origin, self.total_rows)
        self.get_logger().info(f"goal clicked at world ({gx:.2f},{gy:.2f}) -> cell {goal_cell}")

        rows, cols = self.grid.shape
        gr, gc = goal_cell
        if not (0 <= gr < rows and 0 <= gc < cols):
            self.get_logger().error("clicked goal is outside the map, pick a spot on the map")
            return
        if self.grid[gr][gc] == 1:
            self.get_logger().error("clicked goal is on a wall/unknown cell, pick a free spot")
            return

        # replan from current position to the clicked goal
        self.plan_to(goal_cell)

    def plan_to(self, goal_cell):
        x, y, _ = self.pose
        start_cell = world_to_cell(x, y, self.resolution, self.origin, self.total_rows)
        self.get_logger().info(f"robot at world ({x:.2f},{y:.2f}) -> cell {start_cell}")

        rows, cols = self.grid.shape
        r0, c0 = start_cell
        if not (0 <= r0 < rows and 0 <= c0 < cols):
            self.get_logger().error(f"robot cell {start_cell} is OUTSIDE the map")
            self.waypoints = []
            return
        if self.grid[r0][c0] == 1:
            self.get_logger().error("robot is standing on a non-free cell, cannot plan")
            self.waypoints = []
            return

        path = bfs(self.grid, start_cell, goal_cell)
        if path is None:
            self.get_logger().error("NO PATH from robot to that goal")
            self.waypoints = []
            return

        thinned = path[::WAYPOINT_STRIDE]
        if thinned[-1] != path[-1]:
            thinned.append(path[-1])

        self.waypoints = [cell_to_world(r, c, self.resolution, self.origin, self.total_rows)
                          for (r, c) in thinned]
        # reset progress so we drive this new path from its start
        self.wp_index = 0
        self.done = False
        self.get_logger().info(f"planned {len(self.waypoints)} waypoints to goal")

        self.publish_path()

    def publish_path(self):
        msg = Path()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        for (x, y) in self.waypoints:
            ps = PoseStamped()
            ps.header.frame_id = "map"
            ps.pose.position.x = x
            ps.pose.position.y = y
            ps.pose.orientation.w = 1.0
            msg.poses.append(ps)
        self.path_pub.publish(msg)

    def stop(self):
        self.cmd_pub.publish(Twist())   # all zeros = stop

    def control_loop(self):
        if self.pose is None or self.waypoints is None:
            return
        if self.done or len(self.waypoints) == 0:
            return

        if self.wp_index >= len(self.waypoints):
            self.stop()
            self.done = True
            self.get_logger().info("GOAL REACHED")
            return

        x, y, yaw = self.pose
        tx, ty = self.waypoints[self.wp_index]
        dx, dy = tx - x, ty - y
        dist = math.hypot(dx, dy)

        # reached this waypoint? advance to next
        if dist < REACH_THRESH:
            self.wp_index += 1
            return

        desired_yaw = math.atan2(dy, dx)
        yaw_error = normalize_angle(desired_yaw - yaw)

        cmd = Twist()
        if abs(yaw_error) > ANGLE_THRESH:
            # TURN: face the waypoint first
            cmd.angular.z = TURN_SPEED if yaw_error > 0 else -TURN_SPEED
        else:
            # GO: aimed well enough, drive straight
            cmd.linear.x = DRIVE_SPEED
        self.cmd_pub.publish(cmd)


def main():
    rclpy.init()
    node = Driver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()