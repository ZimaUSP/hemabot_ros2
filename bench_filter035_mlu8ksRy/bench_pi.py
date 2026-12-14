"""Run the installed Minihema hardware plugin in an isolated, time-limited bench test."""

import csv
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix, get_package_share_directory
import rclpy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
import xacro
import yaml


JOINTS = ('left_wheel_joint', 'right_wheel_joint')
BENCH_FEEDFORWARD = {
    'left_static_duty': 0.029, 'left_duty_per_rad_s': 0.0240,
    'right_static_duty': 0.055, 'right_duty_per_rad_s': 0.0235,
}
SETTINGS = {'speed_kp': 0.001, 'speed_ki': 0.0175,
            'speed_integral_limit': 0.25, 'velocity_filter_alpha': 0.35}
PROFILE = [
    ('baseline', 0.0, 2), ('spinup', 6.5, 3),
    ('r1_4_5', 4.5, 5), ('r1_5_5', 5.5, 5), ('r1_6_5', 6.5, 5),
    ('r2_4_5', 4.5, 5), ('r2_5_5', 5.5, 5), ('r2_6_5', 6.5, 5),
    ('return_4_5', 4.5, 5), ('stop', 0.0, 3),
]


def make_params(path):
    xacro_path = Path(get_package_share_directory('d_hospital_description')) / 'urdf/d_hospital.xacro'
    robot = ET.fromstring(xacro.process_file(str(xacro_path)).toxml())
    for component in list(robot.findall('ros2_control')):
        if component.findtext('hardware/plugin') != 'firmware_minihema/MinihemaHardware':
            robot.remove(component)
    hardware = robot.find('ros2_control/hardware')
    if hardware is None:
        raise RuntimeError('Plugin de hardware do MiniHema ausente no URDF')
    observed = {p.get('name'): p.text for p in hardware.findall('param')}
    for name, expected in SETTINGS.items():
        if float(observed.get(name, 'nan')) != expected:
            raise RuntimeError(f'Parâmetro {name} diferente do esperado no URDF final')
    # Keep the original experiment's feedforward so the filter change is isolated.
    for name, value in BENCH_FEEDFORWARD.items():
        param = hardware.find(f"param[@name='{name}']")
        if param is None:
            raise RuntimeError(f'Parâmetro {name} ausente no URDF final')
        param.text = str(value)
    print('Feedforward do ensaio anterior carregado exclusivamente na bancada.', flush=True)
    params = {
        'controller_manager': {'ros__parameters': {
            'robot_description': ET.tostring(robot, encoding='unicode'), 'update_rate': 20,
            'bench_wheels': {'type': 'forward_command_controller/ForwardCommandController'},
            'bench_states': {'type': 'joint_state_broadcaster/JointStateBroadcaster'},
        }},
        'bench_wheels': {'ros__parameters': {'joints': list(JOINTS), 'interface_name': 'velocity'}},
    }
    path.write_text(yaml.safe_dump(params), encoding='utf-8')


def guarded_signal(sig, _frame):
    raise KeyboardInterrupt(f'sinal {sig}')


def main(folder):
    params = folder / 'bench_ros_params.yaml'
    make_params(params)
    cm_bin = Path(get_package_prefix('controller_manager')) / 'lib/controller_manager'
    rclpy.init()
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, guarded_signal)
    node = rclpy.create_node('bench_capture')
    pub = node.create_publisher(Float64MultiArray, '/bench_wheels/commands', 10)
    t0 = time.monotonic()
    last_state = None
    last_motion = dict.fromkeys(JOINTS, t0)
    segment = 'setup'
    segment_started = t0
    reference = 0.0
    manager = None

    with (folder / 'bench_velocities.csv').open('x', newline='', encoding='utf-8') as out, \
         (folder / 'bench_controller.log').open('x', encoding='utf-8') as log:
        writer = csv.writer(out)
        writer.writerow(('event', 'monotonic_s', 'ros_stamp_s', 'segment', 'segment_s',
                         'wheel', 'target_rad_s', 'measured_rad_s', 'position_rad'))

        def state(msg):
            nonlocal last_state
            now = time.monotonic()
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            rows = []
            for wheel in JOINTS:
                if wheel not in msg.name:
                    return
                i = msg.name.index(wheel)
                if i >= len(msg.velocity) or i >= len(msg.position):
                    return
                speed, pos = msg.velocity[i], msg.position[i]
                if not math.isfinite(speed) or not math.isfinite(pos):
                    raise RuntimeError(f'Estado inválido de {wheel}')
                if abs(speed) > 0.8:
                    last_motion[wheel] = now
                if abs(speed) > 12:
                    raise RuntimeError(f'Velocidade acima do limite da bancada ({wheel}: {speed:.2f})')
                rows.append(('sample', now-t0, stamp, segment, now-segment_started,
                             wheel, reference, speed, pos))
            last_state = now
            writer.writerows(rows)

        node.create_subscription(JointState, '/joint_states', state, 10)

        def publish(value):
            pub.publish(Float64MultiArray(data=[value, value]))

        def pump(seconds, check_state=False):
            until = time.monotonic() + seconds
            while time.monotonic() < until:
                publish(reference)
                rclpy.spin_once(node, timeout_sec=0.05)
                if not check_state:
                    continue
                now = time.monotonic()
                if manager.poll() is not None or last_state is None or now - last_state > 0.6:
                    raise RuntimeError('Telemetria de rodas interrompida')
                if reference and now - segment_started > 2.3 and any(now-t > 2.0 for t in last_motion.values()):
                    raise RuntimeError('Pelo menos uma roda ficou sem movimento por 2 segundos')

        try:
            manager = subprocess.Popen([
                str(cm_bin / 'ros2_control_node'), '--ros-args', '--params-file', str(params),
                '--log-level', 'MinihemaHardware:=debug',
            ], stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            for controller in ('bench_states', 'bench_wheels'):
                subprocess.run([str(cm_bin / 'spawner'), controller, '-c', '/controller_manager',
                                '--controller-manager-timeout', '12'], check=True, timeout=18)
            until = time.monotonic() + 6
            while time.monotonic() < until and (last_state is None or not pub.get_subscription_count()):
                rclpy.spin_once(node, timeout_sec=0.10)
            if last_state is None or not pub.get_subscription_count():
                raise RuntimeError('Controlador ou telemetria não conectou')
            for segment, reference, seconds in PROFILE:
                segment_started = time.monotonic()
                writer.writerow(('command', segment_started-t0, '', segment, 0, 'both', reference, '', ''))
                out.flush()
                print(f'{segment}: {reference:.1f} rad/s por {seconds} s', flush=True)
                pump(seconds, check_state=True)
        finally:
            reference = 0.0
            try:
                if manager is not None and manager.poll() is None:
                    segment = 'cleanup'
                    segment_started = time.monotonic()
                    pump(0.8)
            finally:
                if manager is not None and manager.poll() is None:
                    manager.send_signal(signal.SIGINT)
                    try:
                        manager.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        manager.terminate()
                        manager.wait(timeout=5)
                if manager is not None and manager.returncode != 0:
                    motor_stop = Path(get_package_prefix('firmware_minihema')) / 'lib/firmware_minihema/motor_stop'
                    subprocess.run([str(motor_stop)], timeout=5, check=True)
                node.destroy_node()
                rclpy.try_shutdown()


if __name__ == '__main__':
    main(Path(sys.argv[1]).resolve())
