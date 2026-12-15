#!/usr/bin/env python3
"""Teste 1: degraus de velocidade nas rodas (robô suspenso).

Publica Twist em /diff_controller/cmd_vel_unstamped e grava /dynamic_joint_states.
Para os motores (Twist zero) ao terminar, em Ctrl+C, em erro ou se uma roda
passar do dobro da referência.
"""
import csv
import math
import sys
import time

import rclpy
from control_msgs.msg import DynamicJointState
from geometry_msgs.msg import Twist
from rclpy.qos import qos_profile_sensor_data

RAIO = 0.040
TOPICO = '/diff_controller/cmd_vel_unstamped'
# (fase, velocidade da roda em rad/s, duração em s); linear = rad/s * raio
PERFIS = {
    'suspenso': [
        ('repouso', 0.0, 2.0),
        ('frente_3.8', 3.8, 5.0), ('pausa', 0.0, 2.5),
        ('re_3.8', -3.8, 5.0), ('pausa', 0.0, 2.5),
        ('frente_2.0', 2.0, 5.0), ('pausa', 0.0, 2.5),
        ('frente_5.0', 5.0, 5.0), ('repouso_final', 0.0, 2.0),
    ],
    # No chão a frente física é linear.x negativo; ida e volta para o robô voltar à partida
    'chao': [
        ('repouso', 0.0, 2.0),
        ('frente_3.8', -3.8, 4.0), ('pausa', 0.0, 2.0),
        ('re_3.8', 3.8, 4.0), ('pausa', 0.0, 2.0),
        ('frente_2.5', -2.5, 4.0), ('pausa', 0.0, 2.0),
        ('re_2.5', 2.5, 4.0), ('repouso_final', 0.0, 2.0),
    ],
}
FASES = PERFIS[sys.argv[2] if len(sys.argv) > 2 else 'suspenso']
CAMPOS = ['t', 'fase', 'ref_cmd']
for lado in ('L', 'R'):
    CAMPOS += [f'{lado}_ref', f'{lado}_vel', f'{lado}_pwm', f'{lado}_valida']
JUNTAS = {'left_wheel_joint': 'L', 'right_wheel_joint': 'R'}


def main():
    saida = sys.argv[1]
    rclpy.init()
    node = rclpy.create_node('teste1_degrau')
    pub = node.create_publisher(Twist, TOPICO, 10)
    estado = {'fase': 'preparo', 'ref': 0.0, 'abortar': ''}
    t0 = time.monotonic()
    seguidas = {'L': 0, 'R': 0}
    extremas = {'L': 0, 'R': 0}

    arquivo = open(saida, 'x', newline='')
    escritor = csv.DictWriter(arquivo, fieldnames=CAMPOS)
    escritor.writeheader()

    def recebe(msg):
        linha = {'t': round(time.monotonic() - t0, 4), 'fase': estado['fase'],
                 'ref_cmd': estado['ref']}
        for nome, iv in zip(msg.joint_names, msg.interface_values):
            lado = JUNTAS.get(nome)
            if not lado:
                continue
            v = dict(zip(iv.interface_names, iv.values))
            linha[f'{lado}_ref'] = v.get('velocity_reference')
            linha[f'{lado}_vel'] = v.get('velocity')
            linha[f'{lado}_pwm'] = v.get('pwm_count')
            linha[f'{lado}_valida'] = v.get('velocity_valid')
            ref, vel = abs(estado['ref']), v.get('velocity')
            alto = vel is not None and math.isfinite(vel) and ref > 0 and abs(vel) > 2 * ref + 1
            extremo = vel is not None and math.isfinite(vel) and abs(vel) > 20
            seguidas[lado] = seguidas[lado] + 1 if alto else 0
            extremas[lado] = extremas[lado] + 1 if extremo else 0
            if seguidas[lado] >= 5 or extremas[lado] >= 3:
                estado['abortar'] = f'{nome} a {vel:.1f} rad/s (ref {estado["ref"]}) sustentado'
        escritor.writerow(linha)

    node.create_subscription(DynamicJointState, '/dynamic_joint_states', recebe,
                             qos_profile_sensor_data)

    def publica(ref):
        msg = Twist()
        msg.linear.x = ref * RAIO
        pub.publish(msg)

    try:
        for fase, ref, dur in FASES:
            estado['fase'], estado['ref'] = fase, ref
            print(f'{time.monotonic() - t0:6.1f}s  {fase}  ref={ref:+.1f} rad/s', flush=True)
            fim = time.monotonic() + dur
            while time.monotonic() < fim:
                publica(ref)
                rclpy.spin_once(node, timeout_sec=0.05)
                if estado['abortar']:
                    raise RuntimeError('ABORTADO: ' + estado['abortar'])
    except KeyboardInterrupt:
        print('Interrompido pelo usuário')
    finally:
        for _ in range(10):
            publica(0.0)
            time.sleep(0.02)
        arquivo.close()
        node.destroy_node()
        rclpy.try_shutdown()
        print('Motores parados; dados em', saida)


if __name__ == '__main__':
    main()
