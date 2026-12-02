#!/usr/bin/env python3
"""
AMR-POLEBOT Modular Plugin Template Node (Motion Control / Obstacle Avoidance).

Standard Topic Contract with Core AMR Brain:
  Subscribes:
    - /odom          (nav_msgs/Odometry)     : Robot pose & current velocity
    - /scan          (sensor_msgs/LaserScan) : 2D LiDAR distances for obstacle safety
    - /plan          (nav_msgs/Path)         : Global path from Nav2 or custom planner
    - /safety/estop  (std_msgs/Bool)         : MANDATORY Core Safety Supervisor E-stop
  Publishes:
    - /cmd_vel       (geometry_msgs/Twist)   : Clamped differential-drive command

How to customize:
  Replace the logic inside `compute_control()` with your own controller
  (e.g., MPC, LQR, Fuzzy Logic, Stanley, Artificial Potential Field, VFH, etc.).
  Keep the E-stop guard and velocity saturation intact for physical robot safety!
"""

import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool


def yaw_from_quaternion(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


class TemplateControllerNode(Node):
    def __init__(self):
        super().__init__('template_controller_node')

        # Tunable safety & control limits (keep conservative on real hardware!)
        self.declare_parameter('max_linear_vel', 0.15)      # m/s
        self.declare_parameter('max_angular_vel', 0.25)     # rad/s
        self.declare_parameter('min_obstacle_dist', 0.45)   # meters
        self.declare_parameter('control_rate_hz', 20.0)     # Hz
        self.declare_parameter('goal_tolerance', 0.15)      # meters

        self.max_v = float(self.get_parameter('max_linear_vel').value)
        self.max_w = float(self.get_parameter('max_angular_vel').value)
        self.min_obs = float(self.get_parameter('min_obstacle_dist').value)
        self.goal_tol = float(self.get_parameter('goal_tolerance').value)
        rate_hz = max(1.0, float(self.get_parameter('control_rate_hz').value))

        # Internal state
        self.pose_x = 0.0
        self.pose_y = 0.0
        self.pose_yaw = 0.0
        self.odom_ready = False
        self.current_path = []
        self.min_front_dist = float('inf')
        self.estop_active = False

        # Standard AMR-POLEBOT Core Subscriptions
        self.create_subscription(Odometry, '/odom', self._odom_cb, 10)
        self.create_subscription(LaserScan, '/scan', self._scan_cb, 10)
        self.create_subscription(Path, '/plan', self._plan_cb, 10)
        self.create_subscription(Bool, '/safety/estop', self._estop_cb, 10)

        # Standard Velocity Output
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.timer = self.create_timer(1.0 / rate_hz, self._control_loop)

        self.get_logger().info(
            f'TemplateControllerNode started (v_max={self.max_v:.2f} m/s, '
            f'w_max={self.max_w:.2f} rad/s, min_obs={self.min_obs:.2f} m)'
        )

    def _odom_cb(self, msg: Odometry):
        self.pose_x = msg.pose.pose.position.x
        self.pose_y = msg.pose.pose.position.y
        self.pose_yaw = yaw_from_quaternion(msg.pose.pose.orientation)
        self.odom_ready = True

    def _scan_cb(self, msg: LaserScan):
        valid = [r for r in msg.ranges if msg.range_min < r < msg.range_max and math.isfinite(r)]
        self.min_front_dist = min(valid) if valid else float('inf')

    def _plan_cb(self, msg: Path):
        self.current_path = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]

    def _estop_cb(self, msg: Bool):
        self.estop_active = bool(msg.data)
        if self.estop_active:
            self._publish_stop()

    def _publish_stop(self):
        self.cmd_pub.publish(Twist())

    def compute_control(self):
        """
        ====================================================================
        TODO: REPLACE THIS METHOD WITH YOUR RESEARCH ALGORITHM!
        ====================================================================
        Inputs available on `self`:
          - self.pose_x, self.pose_y, self.pose_yaw  (meters, radians)
          - self.current_path                        (list of (x, y) tuples)
          - self.min_front_dist                      (meters)

        Return:
          (v_cmd, w_cmd) in (m/s, rad/s)
        """
        if not self.current_path:
            return 0.0, 0.0

        # Simple proportional look-at-goal baseline placeholder
        gx, gy = self.current_path[-1]
        dx = gx - self.pose_x
        dy = gy - self.pose_y
        dist = math.hypot(dx, dy)
        if dist < self.goal_tol:
            return 0.0, 0.0

        heading_err = normalize_angle(math.atan2(dy, dx) - self.pose_yaw)
        w_cmd = 0.8 * heading_err
        v_cmd = 0.3 * dist if abs(heading_err) < 0.6 else 0.0
        return v_cmd, w_cmd

    def _control_loop(self):
        # 1. MANDATORY Safety Supervisor E-stop guard
        if self.estop_active or not self.odom_ready:
            self._publish_stop()
            return

        # 2. Local reactive obstacle safety guard
        if self.min_front_dist < self.min_obs:
            self._publish_stop()
            return

        # 3. Compute research algorithm output
        v_cmd, w_cmd = self.compute_control()

        # 4. Enforce hard velocity clamping before sending to TongYi / Gazebo motors
        cmd = Twist()
        cmd.linear.x = max(-self.max_v, min(self.max_v, float(v_cmd)))
        cmd.angular.z = max(-self.max_w, min(self.max_w, float(w_cmd)))
        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = TemplateControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._publish_stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
