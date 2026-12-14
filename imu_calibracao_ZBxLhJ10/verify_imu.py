"""Verify the calibrated IMU in an isolated ros2_control process (no motors)."""
import math
from pathlib import Path
import signal
import statistics
import subprocess
import tempfile
import time
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix, get_package_share_directory
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
import xacro
import yaml


def read_trim():
    return subprocess.check_output(
        ['i2ctransfer', '-y', '1', 'w1@0x68', '0x00', 'r12'], text=True).strip()


def make_params():
    root = Path(get_package_share_directory('d_hospital_description'))
    robot = ET.fromstring(xacro.process_file(str(root / 'urdf/d_hospital.xacro')).toxml())
    components = robot.findall('ros2_control')
    imu = [node for node in components if
           node.findtext('hardware/plugin') == 'minihema_launch/MPU6050Hardware']
    if len(imu) != 1 or imu[0].get('type') != 'sensor':
        raise RuntimeError('Exatamente um sensor MPU6050 precisa estar no URDF')
    for node in components:
        if node is not imu[0]:
            robot.remove(node)
    launch = Path(get_package_share_directory('minihema_launch'))
    current = yaml.safe_load((launch / 'config/controllers.yaml').read_text())
    previous = current['controller_manager']['ros__parameters']
    return {
        'controller_manager': {'ros__parameters': {
            'robot_description': ET.tostring(robot, encoding='unicode'),
            'update_rate': previous['update_rate'],
            'imu_broadcaster': previous['imu_broadcaster'],
        }},
        'imu_broadcaster': current['imu_broadcaster'],
    }


def main():
    trim_before = read_trim()
    cm = Path(get_package_prefix('controller_manager')) / 'lib/controller_manager'
    rclpy.init()
    node = rclpy.create_node('validate_mpu6050')
    samples = []

    def receive(msg):
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        accel = tuple(getattr(msg.linear_acceleration, axis) for axis in 'xyz')
        gyro = tuple(getattr(msg.angular_velocity, axis) for axis in 'xyz')
        samples.append((stamp, msg.header.frame_id, accel, gyro))

    node.create_subscription(Imu, '/imu_broadcaster/imu', receive, qos_profile_sensor_data)
    with tempfile.TemporaryDirectory(prefix='validate_mpu6050_') as tmp:
        folder = Path(tmp)
        params, log_path = folder / 'params.yaml', folder / 'controller.log'
        params.write_text(yaml.safe_dump(make_params()), encoding='utf-8')
        with log_path.open('w', encoding='utf-8') as log:
            manager = subprocess.Popen([str(cm / 'ros2_control_node'), '--ros-args',
                                        '--params-file', str(params)], stdout=log,
                                       stderr=subprocess.STDOUT, start_new_session=True)
            try:
                subprocess.run([str(cm / 'spawner'), 'imu_broadcaster', '-c',
                                '/controller_manager', '--controller-manager-timeout', '12'],
                               timeout=18, check=True)
                deadline = time.monotonic() + 10
                while len(samples) < 120 and time.monotonic() < deadline:
                    rclpy.spin_once(node, timeout_sec=0.2)
                    if manager.poll() is not None:
                        raise RuntimeError('Controlador encerrou antes da verificação')
                if len(samples) < 100:
                    raise RuntimeError(f'Apenas {len(samples)} mensagens recebidas')
                stable = samples[5:]
                times = [s[0] for s in stable]
                frames = {s[1] for s in stable}
                norms = [math.hypot(*s[2]) for s in stable]
                accel = [statistics.mean(axis) for axis in zip(*(s[2] for s in stable))]
                gyro = [statistics.mean(axis) for axis in zip(*(s[3] for s in stable))]
                if not all(math.isfinite(x) for x in norms + accel + gyro):
                    raise RuntimeError('Dados de IMU não finitos')
                rate = (len(stable)-1)*1e9 / (times[-1]-times[0])
                median = statistics.median(norms)
                preserved = trim_before == read_trim()
                print(f'MESSAGES={len(samples)} RATE_HZ={rate:.3f} FRAMES={sorted(frames)}')
                print('ACCEL_MEAN_M_S2=', accel)
                print(f'ACCEL_NORM_MEDIAN={median:.4f} STD={statistics.pstdev(norms):.4f} '
                      f'RANGE=({min(norms):.4f},{max(norms):.4f})')
                print('GYRO_MEAN_RAD_S=', gyro)
                print(f'FACTORY_TRIM_PRESERVED={preserved}')
                if not (frames == {'imu_link'} and preserved and abs(median-9.80665) < 0.2
                        and all(b > a for a, b in zip(times, times[1:]))):
                    raise RuntimeError('O teste da aceleração em repouso não atingiu o critério')
            finally:
                if manager.poll() is None:
                    manager.send_signal(signal.SIGINT)
                    try:
                        manager.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        manager.terminate()
                        manager.wait(timeout=5)
                node.destroy_node()
                rclpy.try_shutdown()
                print(log_path.read_text(encoding='utf-8', errors='replace')[-4000:])


if __name__ == '__main__':
    main()
