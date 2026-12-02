#!/usr/bin/env python3
"""
Deterministic Velocity Safety Gate for Physical AMR-POLEBOT.

Sits transparently between navigation/teleop controllers (`/cmd_vel`) and
the physical TongYi CANopen motor driver (`/polebot/cmd_vel_gated`).

Priority hierarchy (strict preemption):
  1. Priority 200 : Emergency Stop        (`/cmd_vel_estop`, timeout 0.50 s)
  2. Priority 100 : FMR Clearance Hold    (`/cmd_vel_fmr_hold`, timeout 0.30 s)
  3. Priority  10 : Normal Motion Control (`/cmd_vel` from Nav2 / PID / SMC / Teleop)

When FMR Vantage is NOT running, `/cmd_vel` passes straight through 1:1 with
sub-millisecond latency. When FMR Vantage holds the robot at `limitS`, zero
Twist on `/cmd_vel_fmr_hold` strictly overrides `/cmd_vel` at 25 Hz so the
physical BLDC wheels brake cleanly and stay at 0 rpm until GRANTED.
"""

import json
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Bool, String


class CmdVelSafetyGate(Node):
    def __init__(self) -> None:
        super().__init__('cmd_vel_safety_gate')

        self.declare_parameter('nav_topic', '/cmd_vel')
        self.declare_parameter('fmr_hold_topic', '/cmd_vel_fmr_hold')
        self.declare_parameter('estop_topic', '/cmd_vel_estop')
        self.declare_parameter('out_topic', '/polebot/cmd_vel_gated')
        self.declare_parameter('status_topic', '/polebot/cmd_vel_gate_status')
        self.declare_parameter('fmr_hold_timeout_s', 0.30)
        self.declare_parameter('estop_timeout_s', 0.50)

        self.nav_topic = str(self.get_parameter('nav_topic').value)
        self.fmr_hold_topic = str(self.get_parameter('fmr_hold_topic').value)
        self.estop_topic = str(self.get_parameter('estop_topic').value)
        self.out_topic = str(self.get_parameter('out_topic').value)
        self.status_topic = str(self.get_parameter('status_topic').value)
        self.fmr_timeout = float(self.get_parameter('fmr_hold_timeout_s').value)
        self.estop_timeout = float(self.get_parameter('estop_timeout_s').value)

        self._last_estop_t = -1e9
        self._supervisor_estop = False
        self._last_fmr_t = -1e9
        self._last_fmr_msg = Twist()
        self._active_state = 'NAV_PASSTHROUGH'

        self.pub_out = self.create_publisher(Twist, self.out_topic, 10)
        self.pub_status = self.create_publisher(String, self.status_topic, 10)

        self.create_subscription(Twist, self.nav_topic, self._on_nav, 10)
        self.create_subscription(Twist, self.fmr_hold_topic, self._on_fmr_hold, 10)
        self.create_subscription(Twist, self.estop_topic, self._on_estop, 10)
        self.create_subscription(Bool, '/safety/estop', self._on_supervisor_estop, 10)

        # 25 Hz enforcement & status heartbeat when held
        self.create_timer(0.04, self._enforce_hold)
        self.create_timer(0.50, self._publish_status)

        self.get_logger().info(
            f'CmdVelSafetyGate ready: {self.nav_topic} (prio 10) | '
            f'{self.fmr_hold_topic} (prio 100) | {self.estop_topic} (prio 200) -> {self.out_topic}'
        )

    def _state_now(self) -> str:
        now = time.monotonic()
        if self._supervisor_estop or (now - self._last_estop_t) <= self.estop_timeout:
            return 'ESTOP_LOCK'
        if (now - self._last_fmr_t) <= self.fmr_timeout:
            return 'FMR_CLEARANCE_HOLD'
        return 'NAV_PASSTHROUGH'

    def _on_supervisor_estop(self, msg: Bool) -> None:
        self._supervisor_estop = bool(msg.data)
        if self._supervisor_estop:
            self.pub_out.publish(Twist())

    def _on_estop(self, _msg: Twist) -> None:
        self._last_estop_t = time.monotonic()
        self.pub_out.publish(Twist())

    def _on_fmr_hold(self, msg: Twist) -> None:
        self._last_fmr_t = time.monotonic()
        self._last_fmr_msg = msg
        if (time.monotonic() - self._last_estop_t) > self.estop_timeout:
            # FMR hold enforces zero forward motion (never allow accidental acceleration)
            safe = Twist()
            safe.linear.x = min(0.0, max(0.0, float(msg.linear.x)))
            safe.angular.z = 0.0
            self.pub_out.publish(safe)

    def _on_nav(self, msg: Twist) -> None:
        state = self._state_now()
        if state == 'NAV_PASSTHROUGH':
            self.pub_out.publish(msg)

    def _enforce_hold(self) -> None:
        state = self._state_now()
        if state != self._active_state:
            self.get_logger().info(f'Gate state transition: {self._active_state} -> {state}')
            self._active_state = state
            self._publish_status()
        if state in ('ESTOP_LOCK', 'FMR_CLEARANCE_HOLD'):
            self.pub_out.publish(Twist())

    def _publish_status(self) -> None:
        msg = String()
        msg.data = json.dumps({
            'state': self._state_now(),
            'out_topic': self.out_topic,
        })
        self.pub_status.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CmdVelSafetyGate()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
