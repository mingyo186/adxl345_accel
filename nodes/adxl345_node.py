#!/usr/bin/env python3
# Copyright 2025 The adxl345_accel Authors
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.
"""ROS2 node that reads ADXL345 over I2C and publishes sensor_msgs/Imu."""

import time

from adxl345_accel.adxl345_driver import ADXL345Driver, FakeADXL345Driver
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_srvs.srv import Trigger


class ADXL345AccelNode(Node):
    """ROS2 node for ADXL345 3-axis accelerometer."""

    def __init__(self):
        """Initialize the ADXL345 accelerometer node."""
        super().__init__('adxl345_accel_node')

        # Declare parameters
        self.declare_parameter('fake_mode', True)
        self.declare_parameter('i2c_bus', 1)
        self.declare_parameter('device_address', 0x53)
        self.declare_parameter('publish_rate', 50.0)
        self.declare_parameter('frame_id', 'accel_link')
        self.declare_parameter('accel_range', 0)
        self.declare_parameter('full_resolution', True)
        self.declare_parameter('data_rate', 0x0A)
        self.declare_parameter('accel_covariance', 0.04)

        # Read parameters
        self.fake_mode = self.get_parameter('fake_mode').value
        self.bus_num = self.get_parameter('i2c_bus').value
        self.address = self.get_parameter('device_address').value
        rate = self.get_parameter('publish_rate').value
        self.frame_id = self.get_parameter('frame_id').value
        self.accel_range = self.get_parameter('accel_range').value
        self.full_resolution = self.get_parameter('full_resolution').value
        self.data_rate = self.get_parameter('data_rate').value
        self.accel_cov = self.get_parameter('accel_covariance').value

        # Accelerometer bias (set by calibration)
        self.accel_bias = [0.0, 0.0, 0.0]

        # Initialise driver
        self._init_driver()

        # Publisher + timer
        self.pub = self.create_publisher(Imu, 'accel/data_raw', 10)
        self.timer = self.create_timer(1.0 / rate, self._timer_cb)
        self.get_logger().info(
            f'Publishing sensor_msgs/Imu on "accel/data_raw" @ {rate} Hz')

        # Services
        self.create_service(Trigger, 'accel/calibrate', self._calibrate_cb)
        self.create_service(Trigger, 'accel/reset', self._reset_cb)
        self.get_logger().info(
            'Services: "accel/calibrate", "accel/reset"')

        # Parameter change callback
        self.add_on_set_parameters_callback(self._on_param_change)

    def _init_driver(self):
        """Initialize the ADXL345 driver in fake or real mode."""
        if self.fake_mode:
            self.driver = FakeADXL345Driver()
            self.get_logger().info(
                'FAKE MODE enabled — generating random accelerometer data')
        else:
            try:
                self.driver = ADXL345Driver(
                    self.bus_num, self.address,
                    self.accel_range, self.full_resolution,
                    self.data_rate)
                chip_id = self.driver.who_am_i()
                self.get_logger().info(
                    f'ADXL345 initialised  bus={self.bus_num}  '
                    f'addr=0x{self.address:02X}  DEVID=0x{chip_id:02X}')
            except Exception as e:
                self.get_logger().fatal(f'Failed to open ADXL345: {e}')
                raise

    def _timer_cb(self):
        """Read sensor data and publish an Imu message."""
        try:
            (ax, ay, az) = self.driver.read_accel()
        except OSError as e:
            self.get_logger().warn(
                f'I2C read error: {e}', throttle_duration_sec=2.0)
            return

        # Apply accelerometer bias correction
        ax -= self.accel_bias[0]
        ay -= self.accel_bias[1]
        az -= self.accel_bias[2]

        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id

        # Orientation is not estimated -> mark unknown
        msg.orientation_covariance[0] = -1.0

        # Angular velocity is not available -> mark unknown
        msg.angular_velocity_covariance[0] = -1.0

        # Linear acceleration (m/s^2)
        msg.linear_acceleration.x = ax
        msg.linear_acceleration.y = ay
        msg.linear_acceleration.z = az
        ac = self.accel_cov
        msg.linear_acceleration_covariance = [
            ac, 0.0, 0.0,
            0.0, ac, 0.0,
            0.0, 0.0, ac,
        ]

        self.pub.publish(msg)

    def _calibrate_cb(self, request, response):
        """Handle calibrate service: collect accel samples to compute bias."""
        if self.fake_mode:
            response.success = True
            response.message = 'Calibration complete (fake)'
            self.get_logger().info(
                'Calibration requested in fake mode — skipped')
            return response

        self.get_logger().info(
            'Calibrating accelerometer — collecting data for 2 seconds...')
        samples = []
        end_time = time.monotonic() + 2.0
        while time.monotonic() < end_time:
            try:
                (ax, ay, az) = self.driver.read_accel()
                samples.append((ax, ay, az))
            except OSError:
                pass
            time.sleep(0.01)

        if not samples:
            response.success = False
            response.message = 'Calibration failed — no samples collected'
            return response

        n = len(samples)
        gravity = 9.80665
        self.accel_bias[0] = sum(s[0] for s in samples) / n
        self.accel_bias[1] = sum(s[1] for s in samples) / n
        self.accel_bias[2] = sum(s[2] for s in samples) / n - gravity

        response.success = True
        response.message = (
            f'Calibration complete — {n} samples, '
            f'bias=({self.accel_bias[0]:.4f}, '
            f'{self.accel_bias[1]:.4f}, {self.accel_bias[2]:.4f}) m/s^2')
        self.get_logger().info(response.message)
        return response

    def _reset_cb(self, request, response):
        """Handle reset service: clear bias and reinitialize sensor."""
        self.accel_bias = [0.0, 0.0, 0.0]
        self.driver.close()
        self._init_driver()

        response.success = True
        response.message = 'Sensor reset complete'
        self.get_logger().info(response.message)
        return response

    def _on_param_change(self, params):
        """Handle runtime parameter changes such as publish_rate."""
        for param in params:
            if param.name == 'publish_rate':
                new_rate = param.value
                if new_rate <= 0.0:
                    return SetParametersResult(
                        successful=False,
                        reason='publish_rate must be > 0')
                self.timer.cancel()
                self.timer = self.create_timer(
                    1.0 / new_rate, self._timer_cb)
                self.get_logger().info(
                    f'publish_rate changed to {new_rate} Hz')
        return SetParametersResult(successful=True)


def main(args=None):
    """Entry point for the ADXL345 accelerometer node."""
    rclpy.init(args=args)
    node = ADXL345AccelNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.driver.close()
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
