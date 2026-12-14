import csv
import math
import os
from pathlib import Path
import signal
import statistics
import subprocess
import sys
import time

from ament_index_python.packages import get_package_prefix
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
import yaml

root = Path.home() / 'hemabot_ros2'
sys.path.insert(0, str(root / 'imu_calibracao_ZBxLhJ10'))
from verify_imu import make_params

directory = Path(sys.argv[1])
params_path = directory / 'imu_params.yaml'
params_path.write_text(yaml.safe_dump(make_params()))
cm = Path(get_package_prefix('controller_manager')) / 'lib/controller_manager'

with (directory / 'imu_controller.log').open('w') as log, \
        (directory / 'imu_giro.csv').open('w', newline='', buffering=1) as output:
    writer = csv.writer(output)
    writer.writerow(['receipt_s', 'stamp_ns', 'ax', 'ay', 'az', 'gx', 'gy', 'gz'])
    rclpy.init()
    node = rclpy.create_node('hemabot_imu_rotation')
    start = time.monotonic()
    stationary_norms = []
    count = 0
    invalid = 0

    def receive(msg):
        global count, invalid
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        accel = [getattr(msg.linear_acceleration, axis) for axis in 'xyz']
        gyro = [getattr(msg.angular_velocity, axis) for axis in 'xyz']
        if not all(math.isfinite(value) for value in accel + gyro):
            invalid += 1
        writer.writerow([time.monotonic() - start, stamp, *accel, *gyro])
        count += 1
        if count <= 40:
            stationary_norms.append(math.hypot(*accel))

    node.create_subscription(Imu, '/imu_broadcaster/imu', receive, qos_profile_sensor_data)
    manager = subprocess.Popen([str(cm / 'ros2_control_node'), '--ros-args',
                                '--params-file', str(params_path)], stdout=log,
                               stderr=subprocess.STDOUT, start_new_session=True)
    try:
        subprocess.run([str(cm / 'spawner'), 'imu_broadcaster', '-c', '/controller_manager',
                        '--controller-manager-timeout', '12'], check=True, timeout=18)
        deadline = time.monotonic() + 12
        while count < 40 and time.monotonic() < deadline and manager.poll() is None:
            rclpy.spin_once(node, timeout_sec=0.2)
        if count < 40 or invalid:
            raise RuntimeError(f'IMU sem amostras válidas suficientes: {count=}, {invalid=}')
        norm = statistics.median(stationary_norms)
        if abs(norm - 9.80665) > 0.3:
            raise RuntimeError(f'Módulo da aceleração em repouso: {norm:.4f} m/s²')
        print(f'READY REST_ACCEL={norm:.4f} DIRECTORY={directory}', flush=True)
        deadline = time.monotonic() + 360
        while not (directory / 'stop').exists() and time.monotonic() < deadline:
            if manager.poll() is not None:
                raise RuntimeError('ros2_control_node encerrou durante a gravação')
            rclpy.spin_once(node, timeout_sec=0.2)
        print(f'DONE SAMPLES={count} NON_FINITE={invalid}', flush=True)
    finally:
        if manager.poll() is None:
            os.killpg(manager.pid, signal.SIGINT)
            try:
                manager.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(manager.pid, signal.SIGTERM)
                manager.wait(timeout=5)
        node.destroy_node()
        rclpy.try_shutdown()