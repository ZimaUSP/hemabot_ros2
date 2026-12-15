#!/usr/bin/env python3
"""Publica um perfil de comando em /yaw_trial/cmd_vel (entrada do apply_yaw_correction).

Uso: perfil_guinada.py seco|chao
  seco: repouso 3 s e depois linear 0,10 m/s por 25 s (gire o robô com a mão)
  chao: repouso 3 s, reta 6 s, pausa, curva esquerda 4 s, pausa, curva direita 4 s, repouso
Ao terminar ou em Ctrl+C publica zero.
"""
import sys
import time

import rclpy
from geometry_msgs.msg import Twist

PERFIS = {
    'seco': [('repouso', 0.0, 0.0, 3.0), ('comando_reto', 0.10, 0.0, 25.0),
             ('repouso_final', 0.0, 0.0, 1.0)],
    'chao': [('repouso', 0.0, 0.0, 3.0), ('reta', -0.12, 0.0, 6.0),
             ('pausa_1', 0.0, 0.0, 2.0), ('curva_esq', -0.12, 0.30, 4.0),
             ('pausa_2', 0.0, 0.0, 2.0), ('curva_dir', -0.12, -0.30, 4.0),
             ('repouso_final', 0.0, 0.0, 2.0)],
    'reta_longa': [('repouso', 0.0, 0.0, 3.0), ('reta', -0.12, 0.0, 10.0),
                   ('repouso_final', 0.0, 0.0, 2.0)],
    'reta_20': [('repouso', 0.0, 0.0, 3.0), ('reta', -0.12, 0.0, 20.0),
                ('repouso_final', 0.0, 0.0, 2.0)],
}


def main():
    perfil = PERFIS[sys.argv[1]]
    rclpy.init()
    node = rclpy.create_node('perfil_guinada')
    pub = node.create_publisher(Twist, '/yaw_trial/cmd_vel', 1)
    t0 = time.monotonic()

    def publica(lin, ang):
        msg = Twist()
        msg.linear.x, msg.angular.z = lin, ang
        pub.publish(msg)

    try:
        for fase, lin, ang, dur in perfil:
            print(f'{time.monotonic() - t0:5.1f}s {fase} linear={lin} angular={ang}', flush=True)
            fim = time.monotonic() + dur
            while time.monotonic() < fim:
                publica(lin, ang)
                time.sleep(0.05)
    except KeyboardInterrupt:
        print('Interrompido')
    finally:
        for _ in range(10):
            publica(0.0, 0.0)
            time.sleep(0.02)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
