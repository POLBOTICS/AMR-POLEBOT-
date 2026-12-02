#!/usr/bin/env python3
"""
ROS 2 Driver Node for Peacefair PZEM-017 DC Battery Monitor (RS485 Modbus-RTU).
Publishes:
  - /battery_state      (sensor_msgs/msg/BatteryState)
  - /battery/telemetry  (std_msgs/msg/String — JSON for Web Command Center)

Zero external Python dependencies (uses POSIX termios + select).
"""

import json
import os
import select
import struct
import termios
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String


def modbus_crc16(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            if crc & 0x0001:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc


def build_read_frame(addr: int, func: int, reg_start: int, reg_count: int) -> bytes:
    payload = struct.pack('>BBHH', addr, func, reg_start, reg_count)
    return payload + struct.pack('<H', modbus_crc16(payload))


def verify_modbus_frame(resp: bytes, expected_func: int, expected_bytes: int):
    expected_total = expected_bytes + 5
    if len(resp) < expected_total:
        return None
    frame = resp[:expected_total]
    if frame[1] != expected_func or frame[2] != expected_bytes:
        return None
    calc_crc = modbus_crc16(frame[:-2])
    recv_crc = struct.unpack('<H', frame[-2:])[0]
    if calc_crc != recv_crc:
        return None
    return frame


class Pzem017BatteryNode(Node):
    def __init__(self):
        super().__init__('pzem017_battery_node')

        self.declare_parameter('serial_port', '/dev/pzem017')
        self.declare_parameter('fallback_port', '/dev/ttyUSB0')
        self.declare_parameter('baudrate', 9600)
        self.declare_parameter('two_stop_bits', True)
        self.declare_parameter('slave_address', 1)
        self.declare_parameter('poll_hz', 1.0)
        self.declare_parameter('auto_detect_pack', True)
        self.declare_parameter('nominal_voltage', 48.0)
        self.declare_parameter('voltage_full', 51.2)
        self.declare_parameter('voltage_empty', 42.0)
        self.declare_parameter('low_voltage_warn', 46.4)
        self.declare_parameter('critical_voltage', 44.0)
        self.declare_parameter('frame_id', 'base_link')

        self.serial_port = str(self.get_parameter('serial_port').value)
        self.fallback_port = str(self.get_parameter('fallback_port').value)
        self.two_stop_bits = bool(self.get_parameter('two_stop_bits').value)
        self.slave_address = int(self.get_parameter('slave_address').value)
        self.poll_hz = max(0.2, float(self.get_parameter('poll_hz').value))
        self.auto_detect_pack = bool(self.get_parameter('auto_detect_pack').value)
        self.nominal_voltage = float(self.get_parameter('nominal_voltage').value)
        self.voltage_full = float(self.get_parameter('voltage_full').value)
        self.voltage_empty = float(self.get_parameter('voltage_empty').value)
        self.low_voltage_warn = float(self.get_parameter('low_voltage_warn').value)
        self.critical_voltage = float(self.get_parameter('critical_voltage').value)
        self.frame_id = str(self.get_parameter('frame_id').value)

        self.fd = None
        self.active_port = None
        self.active_addr = self.slave_address
        self.consecutive_errors = 0
        self.shunt_range = 'unknown'

        self.batt_pub = self.create_publisher(BatteryState, '/battery_state', 10)
        self.tele_pub = self.create_publisher(String, '/battery/telemetry', 10)

        self.get_logger().info(
            f'PZEM-017 Battery Monitor starting (port={self.serial_port}, '
            f'fallback={self.fallback_port}, addr=0x{self.slave_address:02X}, '
            f'nominal={self.nominal_voltage:.0f}V, poll={self.poll_hz:.1f}Hz)'
        )
        self.timer = self.create_timer(1.0 / self.poll_hz, self.poll_callback)

    def _resolve_port(self):
        for candidate in (self.serial_port, self.fallback_port, '/dev/ttyUSB0', '/dev/ttyUSB1'):
            if candidate and os.path.exists(candidate):
                return candidate
        return None

    def _close_serial(self):
        if self.fd is not None:
            try:
                os.close(self.fd)
            except OSError:
                pass
            self.fd = None
            self.active_port = None

    def _open_serial(self, two_stop_bits: bool) -> bool:
        self._close_serial()
        port = self._resolve_port()
        if not port:
            return False
        try:
            fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
            attrs = termios.tcgetattr(fd)
            attrs[0] = 0
            attrs[1] = 0
            cflag = termios.CS8 | termios.CREAD | termios.CLOCAL
            if two_stop_bits:
                cflag |= termios.CSTOPB
            attrs[2] = cflag
            attrs[3] = 0
            attrs[4] = termios.B9600
            attrs[5] = termios.B9600
            attrs[6][termios.VMIN] = 0
            attrs[6][termios.VTIME] = 0
            termios.tcsetattr(fd, termios.TCSANOW, attrs)
            termios.tcflush(fd, termios.TCIOFLUSH)
            self.fd = fd
            self.active_port = port
            self.two_stop_bits = two_stop_bits
            self.get_logger().info(
                f'Opened RS485 port {port} (9600 {"8N2" if two_stop_bits else "8N1"})'
            )
            return True
        except PermissionError:
            self.get_logger().error(
                f'Permission denied on {port}. Run amr-hw-setup on host Fedora to grant dialout/udev access.'
            )
            return False
        except OSError as exc:
            self.get_logger().warn(f'Cannot open {port}: {exc}')
            return False

    def _transceive(self, req: bytes, expected_len: int, timeout: float = 0.45) -> bytes:
        termios.tcflush(self.fd, termios.TCIOFLUSH)
        os.write(self.fd, req)
        buf = bytearray()
        deadline = time.monotonic() + timeout
        while len(buf) < expected_len:
            rem = deadline - time.monotonic()
            if rem <= 0:
                break
            rlist, _, _ = select.select([self.fd], [], [], rem)
            if not rlist:
                break
            chunk = os.read(self.fd, expected_len - len(buf))
            if not chunk:
                break
            buf.extend(chunk)
        return bytes(buf)

    def _read_measurements(self):
        if self.fd is None:
            if not self._open_serial(self.two_stop_bits):
                return None

        # Try active address first, then wildcard 0xF8 on errors
        addrs = [self.active_addr] if self.consecutive_errors < 2 else [self.active_addr, 0x01, 0xF8]
        for addr in addrs:
            try:
                req = build_read_frame(addr, 0x04, 0x0000, 0x0008)
                resp = self._transceive(req, 21, timeout=0.45)
                frame = verify_modbus_frame(resp, 0x04, 16)
                if frame:
                    self.active_addr = frame[0]
                    regs = struct.unpack('>8H', frame[3:19])
                    voltage = regs[0] * 0.01
                    current = regs[1] * 0.01
                    power = ((regs[3] << 16) | regs[2]) * 0.1
                    energy = float((regs[5] << 16) | regs[4])
                    hi_alarm = regs[6] == 0xFFFF
                    lo_alarm = regs[7] == 0xFFFF

                    if self.shunt_range == 'unknown':
                        self._read_shunt_config(self.active_addr)

                    return {
                        'voltage': voltage,
                        'current': current,
                        'power_w': power,
                        'energy_wh': energy,
                        'high_alarm': hi_alarm,
                        'low_alarm': lo_alarm,
                    }
            except OSError as exc:
                self.get_logger().warn(f'Serial I/O error on {self.active_port}: {exc}')
                self._close_serial()
                return None

        # If repeated timeouts, toggle 8N2 <-> 8N1 once to accommodate USB-RS485 adapters
        if self.consecutive_errors == 3:
            self._open_serial(not self.two_stop_bits)
        return None

    def _read_shunt_config(self, addr: int):
        shunt_map = {0: '100A', 1: '50A', 2: '200A', 3: '300A'}
        try:
            req = build_read_frame(addr, 0x03, 0x0000, 0x0004)
            resp = self._transceive(req, 13, timeout=0.35)
            frame = verify_modbus_frame(resp, 0x03, 8)
            if frame:
                hregs = struct.unpack('>4H', frame[3:11])
                self.shunt_range = shunt_map.get(hregs[3], f'code_{hregs[3]}')
        except OSError:
            pass

    def _estimate_soc(self, voltage: float):
        # Auto-scale VRLA lead-acid thresholds if pack is 12V/24V/36V/48V
        nom = self.nominal_voltage
        v_full = self.voltage_full
        v_empty = self.voltage_empty
        v_warn = self.low_voltage_warn
        v_crit = self.critical_voltage

        if self.auto_detect_pack and voltage > 8.0:
            n_bats = max(1, min(6, int(round(voltage / 12.6))))
            expected_nom = 12.0 * n_bats
            if abs(expected_nom - nom) >= 6.0:
                nom = expected_nom
                v_full = 12.8 * n_bats
                v_empty = 10.5 * n_bats
                v_warn = 11.6 * n_bats
                v_crit = 11.0 * n_bats

        if voltage <= 1.0:
            return 0.0, nom, 'NO_POWER'

        # Piecewise linear lead-acid VRLA OCV curve (10.5V=0%, 11.6V=20%, 12.1V=50%, 12.8V=100%)
        n_units = nom / 12.0
        v_per_bat = voltage / n_units
        if v_per_bat >= 12.8:
            soc = 100.0
        elif v_per_bat >= 12.1:
            soc = 50.0 + (v_per_bat - 12.1) / (12.8 - 12.1) * 50.0
        elif v_per_bat >= 11.6:
            soc = 20.0 + (v_per_bat - 11.6) / (12.1 - 11.6) * 30.0
        elif v_per_bat >= 10.5:
            soc = (v_per_bat - 10.5) / (11.6 - 10.5) * 20.0
        else:
            soc = 0.0

        soc = max(0.0, min(100.0, soc))
        if voltage <= v_crit:
            status = 'CRITICAL'
        elif voltage <= v_warn:
            status = 'LOW'
        elif voltage >= v_full + 0.6:
            status = 'CHARGING'
        else:
            status = 'OK'
        return soc, nom, status

    def poll_callback(self):
        data = self._read_measurements()
        now_msg = self.get_clock().now().to_msg()

        if data is None:
            self.consecutive_errors += 1
            if self.consecutive_errors in (1, 5) or self.consecutive_errors % 30 == 0:
                self.get_logger().warn(
                    f'No response from PZEM-017 (errors={self.consecutive_errors}, port={self.active_port or self.serial_port})'
                )
            tele = String()
            tele.data = json.dumps({
                'online': False,
                'port': self.active_port or self.serial_port,
                'status': 'OFFLINE',
                'voltage': 0.0,
                'current': 0.0,
                'power_w': 0.0,
                'energy_wh': 0.0,
                'soc_pct': 0.0,
                'pack_nominal_v': int(self.nominal_voltage),
                'shunt_range': self.shunt_range,
                'high_alarm': False,
                'low_alarm': False,
            })
            self.tele_pub.publish(tele)
            return

        if self.consecutive_errors > 0:
            self.get_logger().info(
                f'PZEM-017 online on {self.active_port} (addr=0x{self.active_addr:02X}, '
                f'V={data["voltage"]:.2f}V, I={data["current"]:.2f}A, P={data["power_w"]:.1f}W)'
            )
        self.consecutive_errors = 0

        soc_pct, nom_v, status = self._estimate_soc(data['voltage'])

        # 1. Standard ROS 2 sensor_msgs/BatteryState
        msg = BatteryState()
        msg.header.stamp = now_msg
        msg.header.frame_id = self.frame_id
        msg.voltage = float(data['voltage'])
        msg.current = -float(data['current'])  # REP-103: negative when discharging
        msg.charge = float('nan')
        msg.capacity = float('nan')
        msg.design_capacity = float('nan')
        msg.percentage = float(soc_pct / 100.0)
        msg.present = True
        msg.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_UNKNOWN
        if status == 'CHARGING':
            msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_CHARGING
        elif soc_pct >= 99.0:
            msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_FULL
        else:
            msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_DISCHARGING

        if data['high_alarm']:
            msg.power_supply_health = BatteryState.POWER_SUPPLY_HEALTH_OVERVOLTAGE
        elif data['low_alarm'] or status == 'CRITICAL':
            msg.power_supply_health = BatteryState.POWER_SUPPLY_HEALTH_DEAD
        else:
            msg.power_supply_health = BatteryState.POWER_SUPPLY_HEALTH_GOOD

        msg.location = f'pzem017:{self.active_port}'
        msg.serial_number = f'addr_0x{self.active_addr:02X}_shunt_{self.shunt_range}'
        self.batt_pub.publish(msg)

        # 2. Rich JSON telemetry for Web Mission Control Dashboard
        tele = String()
        tele.data = json.dumps({
            'online': True,
            'port': self.active_port,
            'addr': self.active_addr,
            'voltage': round(data['voltage'], 2),
            'current': round(data['current'], 2),
            'power_w': round(data['power_w'], 1),
            'energy_wh': round(data['energy_wh'], 1),
            'soc_pct': round(soc_pct, 1),
            'pack_nominal_v': int(round(nom_v)),
            'shunt_range': self.shunt_range,
            'status': status,
            'high_alarm': data['high_alarm'],
            'low_alarm': data['low_alarm'],
        })
        self.tele_pub.publish(tele)

    def destroy_node(self):
        self._close_serial()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = Pzem017BatteryNode()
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
