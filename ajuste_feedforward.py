#!/usr/bin/env python3
"""Ajusta o feedforward das rodas a partir do log de debug do MinihemaHardware.

Uso (no robô, depois de gravar o log com hardware_log_level:=debug):

    python3 ajuste_feedforward.py calib.log

Lê as linhas
    Target L=.. R=.. | Vel L=.. R=.. rad/s | Duty L=.. R=.. | Integral L=.. R=..
guarda só as amostras em regime (alvo igual ao da linha anterior e velocidade
perto do alvo) e ajusta, por roda, a reta |duty| = static_duty + duty_per_rad_s * |vel|.
Não depende de numpy.
"""

import re
import sys
from collections import defaultdict

LINE = re.compile(
    r"Target L=(?P<tl>-?[\d.]+) R=(?P<tr>-?[\d.]+) \| "
    r"Vel L=(?P<vl>-?[\d.]+) R=(?P<vr>-?[\d.]+) rad/s \| "
    r"Duty L=(?P<dl>-?[\d.]+) R=(?P<dr>-?[\d.]+) \| "
    r"Integral L=(?P<il>-?[\d.]+) R=(?P<ir>-?[\d.]+)"
)

MIN_SPEED = 1.0          # rad/s: abaixo disso o encoder não mede (ver README do firmware)
TARGET_TOLERANCE = 0.05  # rad/s: alvo "igual" ao da linha anterior
SPEED_TOLERANCE = 0.10   # fração do alvo: velocidade considerada em regime


def fit_line(points):
    n = len(points)
    sx = sum(x for x, _ in points)
    sy = sum(y for _, y in points)
    sxx = sum(x * x for x, _ in points)
    sxy = sum(x * y for x, y in points)
    den = n * sxx - sx * sx
    if n < 2 or abs(den) < 1e-9:
        return None
    slope = (n * sxy - sx * sy) / den
    return (sy - slope * sx) / n, slope


def main(path):
    samples = {"L": [], "R": []}
    integrals = {"L": defaultdict(list), "R": defaultdict(list)}
    previous = None

    with open(path, errors="replace") as log:
        for text in log:
            match = LINE.search(text)
            if not match:
                continue
            v = {k: float(x) for k, x in match.groupdict().items()}
            for side, t, vel, duty, integ in (("L", "tl", "vl", "dl", "il"), ("R", "tr", "vr", "dr", "ir")):
                target = abs(v[t])
                same_target = previous is not None and abs(abs(previous[t]) - target) < TARGET_TOLERANCE
                steady = abs(abs(v[vel]) - target) <= SPEED_TOLERANCE * target
                if target >= MIN_SPEED and same_target and steady:
                    samples[side].append((abs(v[vel]), abs(v[duty])))
                    integrals[side][round(target, 1)].append(v[integ])
            previous = v

    name = {"L": "left", "R": "right"}
    for side in ("L", "R"):
        points = samples[side]
        print(f"\n=== Roda {name[side]} ({len(points)} amostras em regime)")
        for target, values in sorted(integrals[side].items()):
            print(f"  alvo {target:5.1f} rad/s: Integral médio {sum(values) / len(values):+.3f} ({len(values)} amostras)")
        speeds = {round(x, 0) for x, _ in points}
        if len(speeds) < 2:
            print("  Poucas velocidades diferentes para ajustar uma reta: rode ao menos 3 velocidades.")
            continue
        fit = fit_line(points)
        if fit is None:
            print("  Não deu para ajustar a reta.")
            continue
        static, slope = fit
        worst = max(abs(y - (static + slope * x)) for x, y in points)
        print(f"  <param name='{name[side]}_static_duty'>{static:.3f}</param>")
        print(f"  <param name='{name[side]}_duty_per_rad_s'>{slope:.4f}</param>")
        print(f"  maior resíduo: {worst:.3f} de duty")


if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    main(sys.argv[1])
