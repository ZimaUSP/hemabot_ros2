#!/usr/bin/env python3
"""Resumo da reta longa pela IMU: rumo final, pior rumo e desvio lateral previsto.

O desvio lateral integra 0,12 m/s ao longo do rumo medido pela IMU (+ = para a esquerda
do robô). Compare com a trena: se divergirem, o rumo da IMU (bias) está errado.
"""
import csv
import math
import sys

linhas = [l for l in csv.DictReader(open(sys.argv[1]))
          if l['state'] == 'active' and float(l['cmd_linear_m_s']) != 0]
limite = float(sys.argv[2]) if len(sys.argv) > 2 else 0.15
falha = next((l['fault'] for l in csv.DictReader(open(sys.argv[1])) if l.get('fault')), '')
odom = []
if len(sys.argv) > 3:
    odom = [(int(l['stamp_ns']), abs(float(l['linear_m_s']))) for l in csv.DictReader(open(sys.argv[3]))]
fonte = 'odometria' if odom else 'comando'


def velocidade(stamp, comando):
    if not odom:
        return comando
    return min(odom, key=lambda o: abs(o[0] - stamp))[1]


rumo = x = y = 0.0
pior = 0.0
for a, b in zip(linhas, linhas[1:]):
    dt = (int(b['stamp_ns']) - int(a['stamp_ns'])) * 1e-9
    w = float(a['imu_yaw_rad_s']) - float(a['bias_rad_s'])
    v = velocidade(int(a['stamp_ns']), abs(float(a['cmd_linear_m_s'])))
    x += v * math.cos(rumo) * dt
    y += v * math.sin(rumo) * dt
    rumo += w * dt
    pior = max(pior, rumo, key=abs)
delta = [float(l['delta_yaw_rad_s']) for l in linhas]
sat = sum(abs(d) >= limite - 1e-4 for d in delta)
dur = (int(linhas[-1]['stamp_ns']) - int(linhas[0]['stamp_ns'])) * 1e-9
print(f'falha={falha or "nenhuma"} | {dur:.1f} s | rumo final {math.degrees(rumo):+.1f}° | '
      f'pior {math.degrees(pior):+.1f}° | desvio lateral previsto {100 * y:+.0f} cm '
      f'(+ = esquerda) em {x:.2f} m [{fonte}] | correção no limite {sat}/{len(delta)}')
