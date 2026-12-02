#!/usr/bin/env python3
"""
AMR-POLEBOT Lightweight Safety Supervisor Node.
Monitors PZEM-017 battery telemetry (/battery_state, /battery/telemetry) and
provides a debounced critical-battery cutoff + software E-stop latch.

Topics:
  Subscribes: /battery_state (sensor_msgs/BatteryState)
              /battery/telemetry (std_msgs/String JSON)
  Publishes:  /safety/status (std_msgs/String JSON, 2 Hz)
              /safety/estop  (std_msgs/Bool, 2 Hz)
              /cmd_vel       (geometry_msgs/Twist zero, 10 Hz ONLY while latched)

Services:
  /safety/estop_trigger (std_srvs/SetBool) — engage/release software E-stop
  /safety/reset         (std_srvs/Trigger) — clear latched cutoff / E-stop
"""

import json
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger


class SafetySupervisorNode(Node):
    def __init__(self):
        super().__init__('safety_supervisor_node')

        self.declare_parameter('enable_battery_cutoff', True)
        self.declare_parameter('warn_voltage', 46.4)
        self.declare_parameter('critical_voltage', 43.0)
        self.declare_parameter('critical_debounce_sec', 5.0)
        self.declare_parameter('min_valid_voltage', 5.0)

        self.enable_battery_cutoff = bool(self.get_parameter('enable_battery_cutoff').value)
        self.warn_voltage = float(self.get_parameter('warn_voltage').value)
        self.critical_voltage = float(self.get_parameter('critical_voltage').value)
        self.critical_debounce_sec = float(self.get_parameter('critical_debounce_sec').value)
        self.min_valid_voltage = float(self.get_parameter('min_valid_voltage').value)

        self.last_voltage = 0.0
        self.last_soc_pct = 0.0
        self.battery_online = False
        self.low_since = None

        self.manual_estop = False
        self.battery_cutoff_latched = False
        self.last_state = 'OK'

        self.create_subscription(BatteryState, '/battery_state', self._batt_state_cb, 10)
        self.create_subscription(String, '/battery/telemetry', self._batt_tele_cb, 10)

        self.status_pub = self.create_publisher(String, '/safety/status', 10)
        self.estop_pub = self.create_publisher(Bool, '/safety/estop', 10)
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.create_service(SetBool, '/safety/estop_trigger', self._estop_srv_cb)
        self.create_service(Trigger, '/safety/reset', self._reset_srv_cb)

        self.create_timer(0.5, self._status_timer_cb)   # 2 Hz status
        self.create_timer(0.1, self._cutoff_timer_cb)   # 10 Hz zero-vel hold if latched

        self.get_logger().info(
            f'SafetySupervisor started (cutoff={self.enable_battery_cutoff}, '
            f'warn<={self.warn_voltage:.1f}V, critical<={self.critical_voltage:.1f}V '
            f'for {self.critical_debounce_sec:.1f}s)'
        )

    def _evaluate_voltage(self, voltage: float, soc_pct: float, online: bool):
        self.battery_online = online
        if not online or voltage < self.min_valid_voltage:
            self.low_since = None
            return

        self.last_voltage = voltage
        self.last_soc_pct = soc_pct

        now = time.monotonic()
        if self.enable_battery_cutoff and voltage <= self.critical_voltage:
            if self.low_since is None:
                self.low_since = now
            elif (now - self.low_since) >= self.critical_debounce_sec:
                if not self.battery_cutoff_latched:
                    self.battery_cutoff_latched = True
                    self.cmd_vel_pub.publish(Twist())
                    self.get_logger().error(
                        f'[CRITICAL BATTERY CUTOFF] Voltage {voltage:.2f}V <= '
                        f'{self.critical_voltage:.1f}V for {self.critical_debounce_sec:.1f}s! '
                        f'Commanding zero /cmd_vel. Call /safety/reset after charging.'
                    )
                    self._status_timer_cb()
        else:
            self.low_since = None

    def _batt_state_cb(self, msg: BatteryState):
        self._evaluate_voltage(
            float(msg.voltage),
            float(msg.percentage * 100.0),
            bool(msg.present),
        )

    def _batt_tele_cb(self, msg: String):
        try:
            d = json.loads(msg.data)
            self._evaluate_voltage(
                float(d.get('voltage', 0.0)),
                float(d.get('soc_pct', 0.0)),
                bool(d.get('online', False)),
            )
        except Exception:
            pass

    def _estop_srv_cb(self, request, response):
        self.manual_estop = bool(request.data)
        if self.manual_estop:
            self.cmd_vel_pub.publish(Twist())
            self.get_logger().warn('[SAFETY] Manual software E-STOP ENGAGED!')
            response.message = 'Software E-STOP engaged'
        else:
            self.get_logger().info('[SAFETY] Manual software E-STOP released.')
            response.message = 'Software E-STOP released'
        response.success = True
        return response

    def _reset_srv_cb(self, request, response):
        self.manual_estop = False
        self.battery_cutoff_latched = False
        self.low_since = None
        self.get_logger().info('[SAFETY] Safety latches reset.')
        response.success = True
        response.message = 'Safety latches cleared'
        return response

    def _is_latched(self) -> bool:
        return self.manual_estop or self.battery_cutoff_latched

    def _cutoff_timer_cb(self):
        if self._is_latched():
            self.cmd_vel_pub.publish(Twist())

    def _status_timer_cb(self):
        if self.manual_estop:
            state = 'ESTOP'
            reason = 'Manual software E-STOP active'
        elif self.battery_cutoff_latched:
            state = 'CRITICAL_CUTOFF'
            reason = f'Critical battery voltage ({self.last_voltage:.2f}V <= {self.critical_voltage:.1f}V)'
        elif self.battery_online and self.last_voltage >= self.min_valid_voltage and self.last_voltage <= self.warn_voltage:
            state = 'WARN_LOW_BATTERY'
            reason = f'Low battery warning ({self.last_voltage:.2f}V, {self.last_soc_pct:.0f}%)'
        else:
            state = 'OK'
            reason = 'Nominal'

        if state != self.last_state:
            if state == 'WARN_LOW_BATTERY':
                self.get_logger().warn(f'[SAFETY] {reason}')
            elif state == 'OK':
                self.get_logger().info('[SAFETY] State returned to OK')
            self.last_state = state

        estop_msg = Bool()
        estop_msg.data = self._is_latched()
        self.estop_pub.publish(estop_msg)

        status_msg = String()
        status_msg.data = json.dumps({
            'state': state,
            'estop': estop_msg.data,
            'manual_estop': self.manual_estop,
            'battery_cutoff': self.battery_cutoff_latched,
            'battery_online': self.battery_online,
            'voltage': round(self.last_voltage, 2),
            'soc_pct': round(self.last_soc_pct, 1),
            'reason': reason,
        })
        self.status_pub.publish(status_msg)


def main(args=None):
    rclpy.init(args=args)
    node = SafetySupervisorNode()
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
