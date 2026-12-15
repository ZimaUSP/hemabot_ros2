#!/usr/bin/env python3
"""Reta pelo caminho do bringup: /cmd_vel -> twist_mux -> yaw_hold -> diff_controller.

Uso: teste_bringup.py <saida.csv> [segundos_de_reta]
Grava a IMU, a odometria e a correção do yaw_hold; mede o próprio bias do gyro no repouso
inicial (independente do nó) e no fim imprime rumo e desvio lateral previsto.
Para (Twist zero) ao terminar, em Ctrl+C ou em erro.
"""
import csv
import math
import statistics
import sys
import time

import rclpy
from geometry_msgs.msg import Twist, Vector3Stamped
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

SINAL_IMU = -1.0  # o mesmo imu_yaw_sign do yaw_hold
LINEAR = -0.12    # frente física


def main():
    saida = sys.argv[1]
    reta = float(sys.argv[2]) if len(sys.argv) > 2 else 20.0
    fases = [('repouso', 0.0, 3.0), ('reta', LINEAR, reta), ('repouso_final', 0.0, 2.0)]
    rclpy.init()
    node = rclpy.create_node('teste_bringup')
    pub = node.create_publisher(Twist, '/cmd_vel', 1)
    t0 = time.monotonic()
    estado = {'fase': 'preparo', 'v': 0.0, 'corr': 0.0}
    linhas = []

    def imu(msg):
        linhas.append((time.monotonic() - t0, estado['fase'], SINAL_IMU * msg.angular_velocity.z,
                       estado['v'], estado['corr']))

    def odom(msg):
        estado['v'] = msg.twist.twist.linear.x

    def corr(msg):
        estado['corr'] = msg.vector.x

    node.create_subscription(Imu, '/imu_broadcaster/imu', imu, qos_profile_sensor_data)
    node.create_subscription(Odometry, '/diff_controller/odom', odom, qos_profile_sensor_data)
    node.create_subscription(Vector3Stamped, '/yaw_hold/correction', corr, 10)

    def publica(lin):
        msg = Twist()
        msg.linear.x = lin
        pub.publish(msg)

    try:
        for fase, lin, dur in fases:
            estado['fase'] = fase
            if fase != 'reta':
                estado['corr'] = 0.0
            fim = time.monotonic() + dur
            while time.monotonic() < fim:
                publica(lin)
                rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        print('Interrompido')
    finally:
        for _ in range(10):
            publica(0.0)
            time.sleep(0.02)
        node.destroy_node()
        rclpy.try_shutdown()

    with open(saida, 'x', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t', 'fase', 'gyro_base_rad_s', 'odom_linear_m_s', 'correcao_rad_s'])
        w.writerows(linhas)
    repouso = [g for t, fase, g, v, c in linhas if fase == 'repouso' and t > 1.0]
    bias = statistics.median(repouso)
    rumo = x = y = pior = 0.0
    reta_l = [l for l in linhas if l[1] == 'reta']
    for a, b in zip(reta_l, reta_l[1:]):
        dt = b[0] - a[0]
        x += abs(a[3]) * math.cos(rumo) * dt
        y += abs(a[3]) * math.sin(rumo) * dt
        rumo += (a[2] - bias) * dt
        pior = max(pior, rumo, key=abs)
    corr_l = [l[4] for l in reta_l]
    sat = sum(abs(c) >= 0.2499 for c in corr_l)
    print(f'rumo final {math.degrees(rumo):+.1f}° | pior {math.degrees(pior):+.1f}° | '
          f'desvio lateral previsto {100 * y:+.0f} cm (+ = esquerda) em {x:.2f} m | '
          f'correção média {statistics.mean(corr_l):+.3f} rad/s, no limite {sat}/{len(corr_l)} | '
          f'bias {bias:+.4f}')


if __name__ == '__main__':
    main()
