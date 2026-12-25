#!/usr/bin/env python3
"""
battery_monitor.py
------------------
Spoken low-battery warnings for the Beast.

The voltage now comes from the ESP32 bridge (/voltage) instead of reading the
INA219 over I2C from the Pi. The ESP32 already owns that chip, and the Pi's
direct reads were occasionally corrupted (9.3 V glitches on an 11.4 V pack),
which caused false warnings.

Readings are averaged over a short window so a single bad sample or a motor
current spike can't trigger a warning.

Subscribed Topics:
  /voltage  (std_msgs/Float32)  — from esp32_bridge

Published Topics:
  /speak    (std_msgs/String)   — spoken by speech_node

Parameters:
  low_voltage_threshold       volts, say "Low battery warning"
  critical_voltage_threshold  volts, say "Critical battery..."
  recover_margin              volts above low threshold before warnings re-arm
  average_window              seconds of readings to average
  low_repeat                  seconds between repeated low warnings
  critical_repeat             seconds between repeated critical warnings
  log_interval                seconds between voltage lines in the log
  min_voltage / max_voltage   readings outside this range are ignored
"""

import time
from collections import deque

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, String


class BatteryMonitor(Node):
    def __init__(self):
        super().__init__('battery_monitor')

        self.declare_parameter('low_voltage_threshold', 10.5)
        self.declare_parameter('critical_voltage_threshold', 10.0)
        self.declare_parameter('recover_margin', 0.3)
        self.declare_parameter('average_window', 10.0)   # seconds
        self.declare_parameter('low_repeat', 60.0)       # seconds
        self.declare_parameter('critical_repeat', 20.0)  # seconds
        self.declare_parameter('log_interval', 60.0)     # seconds
        self.declare_parameter('min_voltage', 6.0)
        self.declare_parameter('max_voltage', 13.0)

        self.low_voltage = self.get_parameter('low_voltage_threshold').value
        self.critical_voltage = self.get_parameter('critical_voltage_threshold').value
        self.recover_margin = self.get_parameter('recover_margin').value
        self.window = self.get_parameter('average_window').value
        self.low_repeat = self.get_parameter('low_repeat').value
        self.critical_repeat = self.get_parameter('critical_repeat').value
        self.log_interval = self.get_parameter('log_interval').value
        self.min_voltage = self.get_parameter('min_voltage').value
        self.max_voltage = self.get_parameter('max_voltage').value

        self.samples = deque()          # (timestamp, voltage)
        self.last_low_warning = None        # time of the last spoken warning, None = armed
        self.last_critical_warning = None
        self.last_log = None

        self.speak_pub = self.create_publisher(String, 'speak', 10)
        self.create_subscription(Float32, 'voltage', self.voltage_callback, 10)
        self.create_timer(1.0, self.check_battery)

        self.get_logger().info(
            f'Battery monitor started — using /voltage from ESP32, '
            f'{self.window:.0f}s average, low {self.low_voltage}V, '
            f'critical {self.critical_voltage}V')

    def voltage_callback(self, msg: Float32):
        v = msg.data
        if self.min_voltage < v < self.max_voltage:
            now = time.time()
            self.samples.append((now, v))
            while self.samples and now - self.samples[0][0] > self.window:
                self.samples.popleft()

    def check_battery(self):
        # Need most of a full window before judging, so startup can't false-trigger
        if not self.samples or self.samples[-1][0] - self.samples[0][0] < self.window * 0.8:
            return
        avg = sum(v for _, v in self.samples) / len(self.samples)

        now = time.time()

        # Leave a voltage history in the log, so a shutdown can be explained afterwards
        if self._due(self.last_log, self.log_interval, now):
            self.get_logger().info(f'Battery: {avg:.2f}V')
            self.last_log = now

        if avg < self.critical_voltage:
            if self._due(self.last_critical_warning, self.critical_repeat, now):
                self.get_logger().error(f'CRITICAL BATTERY: {avg:.2f}V - Stop and recharge immediately!')
                self.speak_pub.publish(String(data='Critical battery. Stop and recharge immediately'))
                self.last_critical_warning = now
                self.last_low_warning = now
        elif avg < self.low_voltage:
            if self._due(self.last_low_warning, self.low_repeat, now):
                self.get_logger().warn(f'LOW BATTERY: {avg:.2f}V - Recharge soon!')
                self.speak_pub.publish(String(data='Low battery warning'))
                self.last_low_warning = now
        elif avg > self.low_voltage + self.recover_margin:
            # Only re-arm once clearly recovered (e.g. after a battery swap)
            self.last_low_warning = None
            self.last_critical_warning = None

    @staticmethod
    def _due(last, interval, now):
        """True if this has never happened, or 'interval' seconds have passed."""
        return last is None or now - last >= interval


def main(args=None):
    rclpy.init(args=args)
    battery_monitor = BatteryMonitor()
    try:
        rclpy.spin(battery_monitor)
    except KeyboardInterrupt:
        pass
    finally:
        battery_monitor.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
