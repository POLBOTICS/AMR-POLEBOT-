#!/usr/bin/env python3
"""
AMR-POLEBOT Automatic Hardware Discovery Scanner & ROS 2 Node.

Auto-discovers connected physical hardware without hardcoded device paths:
  1. Motor Driver (SocketCAN can0/can1 — gs_usb / CANopen TongYi Node 10 & 11)
  2. 2D LiDAR (Autonics LSC Ethernet — checks enp*/eth* subnet & TCP:8000)
  3. Battery Monitor (Peacefair PZEM-017 RS485 — probes /dev/pzem017 & /dev/ttyUSB*)
  4. 3D / RGB Camera (Intel RealSense D435 & /dev/video*)
  5. Low-Level MCU (Teensy / USB CDC serial on /dev/ttyACM*)

Usage:
  # One-shot CLI scan (works on host or inside container without ROS 2 master):
  python3 hardware_discovery_node.py --once
  python3 hardware_discovery_node.py --once --json

  # ROS 2 Node mode (publishes /hardware/status @ 0.2 Hz + /hardware/rescan service):
  ros2 run polebot_bringup hardware_discovery_node.py
"""

import glob
import json
import os
import select
import socket
import struct
import subprocess
import sys
import termios
import time


def _run_cmd(cmd, timeout=2.0):
    try:
        res = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
        return res.returncode, res.stdout.strip(), res.stderr.strip()
    except Exception as exc:
        return -1, '', str(exc)


def _read_sysfs(path, default=''):
    try:
        with open(path, 'r', encoding='utf-8') as f:
            return f.read().strip()
    except OSError:
        return default


def _modbus_crc16(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc >> 1) ^ 0xA001) if (crc & 1) else (crc >> 1)
    return crc


def _probe_pzem017(port: str):
    """Quick non-intrusive Modbus-RTU read on a serial port to confirm PZEM-017."""
    for two_stop in (True, False):
        fd = None
        try:
            fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
            attrs = termios.tcgetattr(fd)
            attrs[0] = 0
            attrs[1] = 0
            attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL | (termios.CSTOPB if two_stop else 0)
            attrs[3] = 0
            attrs[4] = termios.B9600
            attrs[5] = termios.B9600
            attrs[6][termios.VMIN] = 0
            attrs[6][termios.VTIME] = 0
            termios.tcsetattr(fd, termios.TCSANOW, attrs)
            for addr in (0x01, 0xF8):
                termios.tcflush(fd, termios.TCIOFLUSH)
                payload = struct.pack('>BBHH', addr, 0x04, 0x0000, 0x0008)
                req = payload + struct.pack('<H', _modbus_crc16(payload))
                os.write(fd, req)
                buf = bytearray()
                deadline = time.monotonic() + 0.35
                while len(buf) < 21:
                    rem = deadline - time.monotonic()
                    if rem <= 0:
                        break
                    rlist, _, _ = select.select([fd], [], [], rem)
                    if not rlist:
                        break
                    chunk = os.read(fd, 21 - len(buf))
                    if not chunk:
                        break
                    buf.extend(chunk)
                if len(buf) >= 21 and buf[1] == 0x04 and buf[2] == 16:
                    frame = bytes(buf[:21])
                    if _modbus_crc16(frame[:-2]) == struct.unpack('<H', frame[-2:])[0]:
                        regs = struct.unpack('>8H', frame[3:19])
                        return {
                            'detected': True,
                            'addr': frame[0],
                            'framing': '9600 8N2' if two_stop else '9600 8N1',
                            'voltage_v': round(regs[0] * 0.01, 2),
                            'current_a': round(regs[1] * 0.01, 2),
                            'power_w': round(((regs[3] << 16) | regs[2]) * 0.1, 1),
                        }
        except PermissionError:
            return {'detected': False, 'error': 'permission_denied'}
        except OSError:
            return {'detected': False, 'error': 'open_failed'}
        finally:
            if fd is not None:
                try:
                    os.close(fd)
                except OSError:
                    pass
    return {'detected': False, 'error': 'no_modbus_reply'}


def _usb_vid_pid_for_tty(dev_path: str):
    real = os.path.realpath(dev_path)
    tty_name = os.path.basename(real)
    sys_dev = os.path.realpath(f'/sys/class/tty/{tty_name}/device')
    d = sys_dev
    for _ in range(6):
        vid = _read_sysfs(os.path.join(d, 'idVendor'))
        pid = _read_sysfs(os.path.join(d, 'idProduct'))
        if vid and pid:
            prod = _read_sysfs(os.path.join(d, 'product'))
            return f'{vid}:{pid}', prod
        parent = os.path.dirname(d)
        if parent == d:
            break
        d = parent
    return '', ''


def scan_can_motor_drivers():
    interfaces = []
    for net_path in sorted(glob.glob('/sys/class/net/can*')):
        iface = os.path.basename(net_path)
        rc, out, _ = _run_cmd(['ip', '-details', 'link', 'show', iface])
        state = 'UP' if 'state UP' in out else 'DOWN'
        bitrate = None
        for token_idx, tok in enumerate(out.split()):
            if tok == 'bitrate' and token_idx + 1 < len(out.split()):
                try:
                    bitrate = int(out.split()[token_idx + 1])
                except ValueError:
                    pass
        bus_state = 'UNKNOWN'
        for st in ('ERROR-ACTIVE', 'ERROR-WARNING', 'ERROR-PASSIVE', 'BUS-OFF', 'STOPPED'):
            if st in out:
                bus_state = st
                break

        can_nodes_seen = []
        if state == 'UP':
            try:
                s = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
                s.bind((iface,))
                s.setblocking(False)
                # Send lightweight NMT/SDO read of Device Type (0x1000:00) to TongYi Node 10 & 11
                for node_id in (10, 11):
                    sdo_req = struct.pack('<IB3x8s', 0x600 + node_id, 8, b'\x40\x00\x10\x00\x00\x00\x00\x00')
                    try:
                        s.send(sdo_req)
                    except OSError:
                        pass
                deadline = time.monotonic() + 0.25
                seen = set()
                while time.monotonic() < deadline:
                    rlist, _, _ = select.select([s], [], [], max(0.01, deadline - time.monotonic()))
                    if not rlist:
                        break
                    raw = s.recv(16)
                    can_id = struct.unpack('<I', raw[:4])[0] & 0x7FF
                    if 0x580 <= can_id <= 0x5FF:
                        seen.add(can_id - 0x580)
                    elif 0x700 <= can_id <= 0x77F:
                        seen.add(can_id - 0x700)
                can_nodes_seen = sorted(seen)
                s.close()
            except OSError:
                pass

        interfaces.append({
            'interface': iface,
            'state': state,
            'bus_state': bus_state,
            'bitrate': bitrate,
            'canopen_nodes_responding': can_nodes_seen,
            'expected_nodes': [10, 11],
            'ready': state == 'UP',
        })

    return {
        'component': 'motor_driver',
        'model': 'TongYi BLDC CANopen DS402 (SocketCAN)',
        'detected': len(interfaces) > 0,
        'ready': any(i['ready'] for i in interfaces),
        'interfaces': interfaces,
    }


def scan_lidar(lidar_ips=('192.168.0.1',), lidar_port=8000):
    eth_ifaces = []
    rc, out, _ = _run_cmd(['ip', '-brief', 'addr', 'show'])
    for line in out.splitlines():
        parts = line.split()
        if not parts:
            continue
        name = parts[0]
        if name.startswith(('en', 'eth')):
            eth_ifaces.append({
                'interface': name,
                'state': parts[1] if len(parts) > 1 else 'UNKNOWN',
                'addresses': parts[2:],
            })

    lidars = []
    for ip in lidar_ips:
        reachable_tcp = False
        reachable_ping = False
        try:
            with socket.create_connection((ip, lidar_port), timeout=0.5):
                reachable_tcp = True
        except OSError:
            pass
        if not reachable_tcp:
            prc, _, _ = _run_cmd(['ping', '-c', '1', '-W', '1', ip], timeout=1.5)
            reachable_ping = (prc == 0)
        lidars.append({
            'ip': ip,
            'port': lidar_port,
            'tcp_port_open': reachable_tcp,
            'ping_ok': reachable_tcp or reachable_ping,
            'ready': reachable_tcp or reachable_ping,
        })

    return {
        'component': 'lidar',
        'model': 'Autonics LSC Series 2D LiDAR (Ethernet)',
        'detected': any(l['ready'] for l in lidars),
        'ready': any(l['ready'] for l in lidars),
        'ethernet_interfaces': eth_ifaces,
        'targets': lidars,
    }


def scan_battery_pzem(probe_modbus=True):
    candidates = []
    seen_real = set()
    for p in ['/dev/pzem017'] + sorted(glob.glob('/dev/ttyUSB*')):
        if not os.path.exists(p):
            continue
        real = os.path.realpath(p)
        if real in seen_real:
            continue
        seen_real.add(real)
        vidpid, product = _usb_vid_pid_for_tty(p)
        entry = {
            'device': p,
            'real_device': real,
            'usb_vid_pid': vidpid,
            'product': product,
            'readable': os.access(real, os.R_OK | os.W_OK),
            'modbus': None,
        }
        if probe_modbus and entry['readable']:
            entry['modbus'] = _probe_pzem017(p)
        candidates.append(entry)

    detected = any(
        (c['modbus'] and c['modbus'].get('detected')) or c['usb_vid_pid'] == '1a86:7523'
        for c in candidates
    )
    ready = any(c['modbus'] and c['modbus'].get('detected') for c in candidates)
    return {
        'component': 'battery_monitor',
        'model': 'Peacefair PZEM-017 DC (RS485 Modbus-RTU)',
        'detected': detected,
        'ready': ready,
        'ports': candidates,
    }


def scan_cameras_and_mcu():
    rc, lsusb_out, _ = _run_cmd(['lsusb'])
    usb_lines = lsusb_out.splitlines() if rc == 0 else []

    realsense_devs = [l for l in usb_lines if '8086:0b07' in l.lower() or 'realsense' in l.lower()]
    video_devs = sorted(glob.glob('/dev/video*'))

    mcu_ports = []
    for p in sorted(glob.glob('/dev/ttyACM*')):
        vidpid, prod = _usb_vid_pid_for_tty(p)
        mcu_ports.append({
            'device': p,
            'usb_vid_pid': vidpid,
            'product': prod,
            'is_teensy': vidpid == '16c0:0483',
            'readable': os.access(p, os.R_OK | os.W_OK),
        })

    return {
        'cameras': {
            'component': 'camera',
            'model': 'Intel RealSense D435 / V4L2 USB Camera',
            'realsense_detected': len(realsense_devs) > 0,
            'realsense_usb': realsense_devs,
            'v4l2_devices': video_devs,
            'ready': len(realsense_devs) > 0 or len(video_devs) > 0,
        },
        'low_level_mcu': {
            'component': 'low_level_mcu',
            'model': 'Teensy 3.2 / Ultrasonic & IMU MCU (USB CDC)',
            'detected': len(mcu_ports) > 0,
            'ready': any(m['readable'] for m in mcu_ports),
            'ports': mcu_ports,
        },
    }


def run_full_hardware_scan(probe_modbus=True):
    motor = scan_can_motor_drivers()
    lidar = scan_lidar()
    battery = scan_battery_pzem(probe_modbus=probe_modbus)
    aux = scan_cameras_and_mcu()

    core_ready = motor['ready'] and lidar['ready']
    return {
        'timestamp': time.time(),
        'summary': {
            'core_navigation_ready': core_ready,
            'motor_can_ready': motor['ready'],
            'lidar_ready': lidar['ready'],
            'battery_ready': battery['ready'],
            'camera_ready': aux['cameras']['ready'],
            'mcu_ready': aux['low_level_mcu']['ready'],
        },
        'devices': {
            'motor_driver': motor,
            'lidar': lidar,
            'battery_monitor': battery,
            'camera': aux['cameras'],
            'low_level_mcu': aux['low_level_mcu'],
        },
    }


def print_human_report(report: dict):
    s = report['summary']
    d = report['devices']

    def badge(ok, det=True):
        if ok:
            return '\033[1;32m[READY]\033[0m'
        if det:
            return '\033[1;33m[FOUND / NOT UP]\033[0m'
        return '\033[1;31m[NOT FOUND]\033[0m'

    print('================================================================')
    print('  AMR-POLEBOT Automatic Hardware Discovery Report')
    print('================================================================')

    m = d['motor_driver']
    print(f"1. Motor Driver (CANopen) : {badge(m['ready'], m['detected'])}")
    for itf in m['interfaces']:
        nodes = itf['canopen_nodes_responding']
        print(f"   - {itf['interface']}: state={itf['state']} ({itf['bus_state']}), "
              f"bitrate={itf['bitrate']}, nodes={nodes if nodes else 'none/idle'}")
    if not m['interfaces']:
        print('   - No SocketCAN interface (can0) detected. Plug USB-CAN adapter.')

    l = d['lidar']
    print(f"2. 2D LiDAR (Autonics)    : {badge(l['ready'], l['detected'])}")
    for t in l['targets']:
        print(f"   - {t['ip']}:{t['port']} -> ping={t['ping_ok']}, tcp_8000={t['tcp_port_open']}")
    for eth in l['ethernet_interfaces']:
        print(f"   - NIC {eth['interface']}: {eth['state']} {eth['addresses']}")

    b = d['battery_monitor']
    print(f"3. Battery (PZEM-017)     : {badge(b['ready'], b['detected'])}")
    for p in b['ports']:
        mb = p.get('modbus') or {}
        if mb.get('detected'):
            print(f"   - {p['device']} ({p['usb_vid_pid']}): "
                  f"{mb['voltage_v']:.2f}V | {mb['current_a']:.2f}A | {mb['power_w']:.1f}W ({mb['framing']}, addr=0x{mb['addr']:02X})")
        else:
            print(f"   - {p['device']} ({p['usb_vid_pid']}): readable={p['readable']}, probe={mb.get('error', 'skipped')}")
    if not b['ports']:
        print('   - No /dev/pzem017 or /dev/ttyUSB* serial port found.')

    c = d['camera']
    print(f"4. Camera / Depth         : {badge(c['ready'], c['realsense_detected'] or bool(c['v4l2_devices']))}")
    print(f"   - RealSense D435: {len(c['realsense_usb'])} | V4L2 nodes: {c['v4l2_devices'][:4]}")

    u = d['low_level_mcu']
    print(f"5. Low-Level MCU (Teensy) : {badge(u['ready'], u['detected'])}")
    if u['ports']:
        for p in u['ports']:
            print(f"   - {p['device']} ({p['usb_vid_pid']} {p['product']})")
    else:
        print('   - No /dev/ttyACM* MCU connected (optional in current prototype).')

    print('----------------------------------------------------------------')
    overall = '\033[1;32mCORE READY\033[0m' if s['core_navigation_ready'] else '\033[1;33mACTION NEEDED (run amr-hw-setup)\033[0m'
    print(f'  Overall Hardware Status : {overall}')
    print('================================================================')


def run_ros_node():
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String
    from std_srvs.srv import Trigger

    class HardwareDiscoveryNode(Node):
        def __init__(self):
            super().__init__('hardware_discovery_node')
            self.declare_parameter('scan_period_sec', 10.0)
            # Avoid contending with pzem017_battery_node on /dev/pzem017 during periodic scans
            self.declare_parameter('probe_modbus_in_node', False)

            self.period = max(2.0, float(self.get_parameter('scan_period_sec').value))
            self.probe_modbus = bool(self.get_parameter('probe_modbus_in_node').value)
            self.pub = self.create_publisher(String, '/hardware/status', 10)
            self.create_service(Trigger, '/hardware/rescan', self._rescan_cb)
            self.last_report = None

            self.timer = self.create_timer(self.period, self._scan_cb)
            self._scan_cb()
            self.get_logger().info(
                f'HardwareDiscoveryNode active (period={self.period:.0f}s, topic=/hardware/status, srv=/hardware/rescan)'
            )

        def _scan_cb(self):
            report = run_full_hardware_scan(probe_modbus=self.probe_modbus)
            self.last_report = report
            msg = String()
            msg.data = json.dumps(report)
            self.pub.publish(msg)

        def _rescan_cb(self, request, response):
            self._scan_cb()
            s = self.last_report['summary']
            response.success = True
            response.message = (
                f"motor_can={s['motor_can_ready']}, lidar={s['lidar_ready']}, "
                f"battery={s['battery_ready']}, camera={s['camera_ready']}, mcu={s['mcu_ready']}"
            )
            return response

    rclpy.init()
    node = HardwareDiscoveryNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main():
    if '--once' in sys.argv:
        probe_modbus = '--no-modbus' not in sys.argv
        report = run_full_hardware_scan(probe_modbus=probe_modbus)
        if '--json' in sys.argv:
            print(json.dumps(report, indent=2))
        else:
            print_human_report(report)
        return
    run_ros_node()


if __name__ == '__main__':
    main()
