#!/usr/bin/env python3
"""Log a P yaw-rate correction and wheel offsets without sending control commands."""

import argparse
from collections import deque
import csv
import math
from pathlib import Path
import statistics
import time


FIELDS = (
    'stamp_ns', 'state', 'cmd_linear_m_s', 'cmd_yaw_rad_s', 'imu_stamp_ns',
    'imu_age_s', 'imu_yaw_rad_s', 'bias_rad_s', 'filtered_yaw_rad_s',
    'yaw_error_rad_s', 'delta_yaw_rad_s', 'delta_left_wheel_rad_s',
    'delta_right_wheel_rad_s', 'heading_error_rad',
)
STRAIGHT_YAW = 0.03          # rad/s: below this the command counts as "drive straight"
HEADING_ERROR_LIMIT = 0.3    # rad: anti-windup for the heading integral


def wheel_factors(params):
    """Convert a body yaw-rate offset to offsets for the two wheel joints."""
    half_track = params['wheel_separation'] * params.get('wheel_separation_multiplier', 1.0) / 2
    factors = {}
    for side, sign in (('left', -1), ('right', 1)):
        joint, = params[f'{side}_wheel_names']
        radius = params['wheel_radius'] * params.get(f'{side}_wheel_radius_multiplier', 1.0)
        if not (math.isfinite(radius) and radius > 0 and math.isfinite(half_track) and half_track > 0):
            raise ValueError('A geometria do controlador diferencial precisa ser positiva')
        factors[joint] = sign * half_track / radius
    if set(factors) != {'left_wheel_joint', 'right_wheel_joint'}:
        raise ValueError('Esperadas as juntas left_wheel_joint e right_wheel_joint')
    return factors['left_wheel_joint'], factors['right_wheel_joint']


class YawObserver:
    """Yaw correction: delta = gain * yaw-rate error + ki * heading error.

    The heading error is the integral of the yaw-rate error. It only builds up while the
    command is straight (|yaw| <= STRAIGHT_YAW) and is cleared when stopped, turning or when
    the IMU sample is missing, so the robot holds the heading it had when it started going
    straight. ki = 0 keeps the original P-only behaviour.
    """

    REST_SAMPLES = 80     # most rest samples kept for the bias
    MIN_REST_SAMPLES = 20

    def __init__(self, factors, gain=0.4, limit=0.15, ki=0.0, track_bias=False):
        """track_bias=False measures the gyro bias once, at the first rest (trials).
        track_bias=True keeps the last REST_SAMPLES rest samples and refreshes the bias
        every time the robot starts moving (long-running bringup node)."""
        self.left_factor, self.right_factor = factors
        self.gain, self.limit, self.ki = gain, limit, ki
        self.track_bias = track_bias
        self.rest_rates = {}
        self.bias = None
        self.filtered_yaw = None
        self.last_imu_stamp = None
        self.heading_error = 0.0
        self.last_heading_stamp = None

    def evaluate(self, stamp, linear, yaw, imu):
        result = dict(stamp_ns=stamp, cmd_linear_m_s=linear, cmd_yaw_rad_s=yaw,
                      delta_yaw_rad_s=0.0, delta_left_wheel_rad_s=0.0,
                      delta_right_wheel_rad_s=0.0, heading_error_rad=0.0)
        active = abs(linear) > 0.01 or abs(yaw) > 0.03
        if not (math.isfinite(linear) and math.isfinite(yaw)):
            state = 'invalid_command'
        elif imu is None:
            state = 'no_imu'
        else:
            imu_stamp, rate = imu
            age = (stamp - imu_stamp) * 1e-9
            result.update(imu_stamp_ns=imu_stamp, imu_age_s=age, imu_yaw_rad_s=rate)
            if not (0 <= age <= 0.15 and math.isfinite(rate)):
                state = 'stale_or_invalid_imu'
            elif not active:
                if abs(rate) < 0.08:
                    if self.track_bias:
                        self.rest_rates[imu_stamp] = rate
                        while len(self.rest_rates) > self.REST_SAMPLES:
                            del self.rest_rates[next(iter(self.rest_rates))]
                    elif self.bias is None and len(self.rest_rates) < self.REST_SAMPLES:
                        self.rest_rates[imu_stamp] = rate
                state = 'stopped'
            else:
                if ((self.bias is None or (self.track_bias and self.filtered_yaw is None))
                        and len(self.rest_rates) >= self.MIN_REST_SAMPLES):
                    self.bias = statistics.median(self.rest_rates.values())
                state = 'active' if self.bias is not None else 'need_rest'
        result.update(state=state, bias_rad_s=self.bias)
        if state != 'active':
            self.filtered_yaw = self.last_imu_stamp = None
            self.heading_error, self.last_heading_stamp = 0.0, None
            return result

        rate -= self.bias
        if self.last_imu_stamp is None or imu_stamp - self.last_imu_stamp > 150_000_000:
            self.filtered_yaw = rate
        elif imu_stamp > self.last_imu_stamp:
            dt = (imu_stamp - self.last_imu_stamp) * 1e-9
            self.filtered_yaw += -math.expm1(-dt / 0.15) * (rate - self.filtered_yaw)
        self.last_imu_stamp = imu_stamp

        error = yaw - self.filtered_yaw
        if self.ki == 0.0 or abs(yaw) > STRAIGHT_YAW:
            self.heading_error, self.last_heading_stamp = 0.0, None
        else:
            if self.last_heading_stamp is not None:
                dt = (stamp - self.last_heading_stamp) * 1e-9
                if 0.0 < dt < 0.2:
                    self.heading_error = max(-HEADING_ERROR_LIMIT, min(
                        self.heading_error + error * dt, HEADING_ERROR_LIMIT))
            self.last_heading_stamp = stamp
        correction = self.gain * error + self.ki * self.heading_error
        delta = max(-self.limit, min(correction, self.limit))
        result.update(filtered_yaw_rad_s=self.filtered_yaw, yaw_error_rad_s=error,
                      delta_yaw_rad_s=delta, delta_left_wheel_rad_s=delta * self.left_factor,
                      delta_right_wheel_rad_s=delta * self.right_factor,
                      heading_error_rad=self.heading_error)
        return result


def main():
    import rclpy
    from ament_index_python.packages import get_package_share_directory
    from geometry_msgs.msg import TwistStamped
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu
    import yaml

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('csv', type=Path, help='New CSV file')
    parser.add_argument('--base-z', type=float, nargs=3, required=True, metavar=('X', 'Y', 'Z'))
    parser.add_argument('--controller-config', type=Path)
    parser.add_argument('--seconds', type=float, default=30.0)
    args = parser.parse_args()
    norm = math.hypot(*args.base_z)
    if not (math.isfinite(norm) and norm > 0 and math.isfinite(args.seconds) and args.seconds > 0):
        parser.error('Provide a finite, nonzero base Z vector and a finite positive duration')
    base_z = [v / norm for v in args.base_z]
    config = args.controller_config or (
        Path(get_package_share_directory('minihema_launch')) / 'config/controllers.yaml'
    )
    observer = YawObserver(wheel_factors(yaml.safe_load(config.read_text())[
        'diff_controller']['ros__parameters']))
    gyro = deque(maxlen=8)

    def stamp_ns(msg):
        return msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec

    def receive_imu(msg):
        angular = msg.angular_velocity
        rate = sum(v * axis for v, axis in zip((angular.x, angular.y, angular.z), base_z))
        gyro.append((stamp_ns(msg), rate))

    with args.csv.open('x', newline='', encoding='utf-8', buffering=1) as output:
        writer = csv.DictWriter(output, fieldnames=FIELDS)
        writer.writeheader()
        count = 0

        def receive_command(msg):
            nonlocal count
            stamp = stamp_ns(msg)
            sample = next((item for item in reversed(gyro) if item[0] <= stamp), None)
            result = observer.evaluate(stamp, msg.twist.linear.x, msg.twist.angular.z, sample)
            writer.writerow(result)
            count += result['state'] == 'active'

        rclpy.init(args=[])
        node = rclpy.create_node('observe_yaw_correction')
        try:
            node.create_subscription(Imu, '/imu_broadcaster/imu', receive_imu, qos_profile_sensor_data)
            node.create_subscription(TwistStamped, '/diff_controller/cmd_vel_out',
                                     receive_command, qos_profile_sensor_data)
            deadline = time.monotonic() + args.seconds
            while rclpy.ok() and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
    print(f'{args.csv} | sugestões em movimento: {count}')
    return 0 if count else 1


if __name__ == '__main__':
    raise SystemExit(main())
