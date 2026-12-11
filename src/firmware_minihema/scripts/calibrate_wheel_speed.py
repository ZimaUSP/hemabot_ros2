#!/usr/bin/env python3
"""Fit MiniHema wheel feedforward and suggest a shared PI from motor_test CSV data."""

import argparse
import csv
from dataclasses import dataclass
from itertools import groupby
import math
from statistics import mean
import sys


WHEELS = ("left", "right")
FIELDS = (
    "t_us", "step", "step_start_us", "duration_ms", "left_pwm_pct", "right_pwm_pct",
    "left_ticks", "left_pulse_us", "right_ticks", "right_pulse_us",
)


@dataclass
class Step:
    number: int
    start_us: int
    duration_s: float
    wheel: str
    pwm: int
    pulses: list  # (seconds relative to the step, cumulative ticks along the command)

    def steady_rate(self):
        """Return tick/s over the last 40% of a step after checking for settling."""
        tail = [p for p in self.pulses if 0.6 * self.duration_s <= p[0] <= self.duration_s]
        if len(tail) < 5:
            return None
        first, middle, last = tail[0], tail[len(tail) // 2], tail[-1]
        rate = (last[1] - first[1]) / (last[0] - first[0])
        early = (middle[1] - first[1]) / (middle[0] - first[0])
        late = (last[1] - middle[1]) / (last[0] - middle[0])
        if rate <= 0 or abs(early - late) > 0.25 * rate:
            return None
        return rate


def read_steps(path):
    with open(path, encoding="utf-8-sig", newline="") as csvfile:
        reader = csv.DictReader(csvfile)
        if not set(FIELDS).issubset(reader.fieldnames or ()):
            raise ValueError("CSV incompatível. Use o CSV de motor_test --calibrate.")
        previous_time = -1
        previous_step = -1
        rows = (tuple(int(row[field]) for field in FIELDS) for row in reader)
        for number, chunks in groupby(rows, key=lambda row: row[1]):
            samples = list(chunks)
            _, _, start, duration, left, right, *_ = samples[0]
            if (number <= previous_step or start < 0 or duration <= 0 or
                    max(abs(left), abs(right)) > 100 or (left and right)):
                raise ValueError(f"Etapa {number} inválida.")
            previous_step = number
            wheel = "left" if left else "right" if right else ""
            pwm = left or right
            sign = -1 if pwm < 0 else 1
            pulses = []
            for timestamp, _, step_start, dwell, lpwm, rpwm, lt, lu, rt, ru in samples:
                if ((step_start, dwell, lpwm, rpwm) != (start, duration, left, right) or
                        timestamp < max(previous_time, start) or not 0 <= max(lu, ru) <= timestamp or
                        min(lu, ru) < 0):
                    raise ValueError(f"Tempos ou PWM inconsistentes na etapa {number}.")
                previous_time = timestamp
                ticks, pulse_us = (lt, lu) if wheel == "left" else (rt, ru)
                if not wheel or not pulse_us or pulse_us < start:
                    continue
                pulse = ((pulse_us - start) / 1e6, sign * ticks)
                if pulses and pulse == pulses[-1]:
                    continue  # Several samples can report the same last pulse.
                if pulses and (pulse[0] <= pulses[-1][0] or pulse[1] <= pulses[-1][1]):
                    raise ValueError(f"Pulsos fora de ordem na etapa {number}.")
                pulses.append(pulse)

            if samples[-1][0] - start < duration * 1000 - 20000:
                print(f"Etapa {number} incompleta, descartada.", file=sys.stderr)
                pulses = []
            yield Step(number, start, duration / 1000, wheel, pwm, pulses)


def fit_feedforward(points):
    """Fit duty = intercept + slope * angular speed by least squares."""
    if len({duty for _, duty in points}) < 2:
        return None
    speeds, duties = zip(*points)
    speed_mean, duty_mean = mean(speeds), mean(duties)
    variance = sum((speed - speed_mean) ** 2 for speed in speeds)
    if variance == 0:
        return None
    slope = sum((s - speed_mean) * (d - duty_mean) for s, d in points) / variance
    intercept = duty_mean - slope * speed_mean
    residual = sum((d - intercept - slope * s) ** 2 for s, d in points)
    duty_variance = sum((d - duty_mean) ** 2 for d in duties)
    if slope <= 0 or not 0 <= intercept < 1 or residual > 0.2 * duty_variance:
        return None
    return intercept, slope


def fit_transition(previous, current, low, high):
    """Fit a first-order step with delay to encoder position at the pulse instants."""
    gap = (current.start_us - previous.start_us) / 1e6
    before = [(t - gap, ticks) for t, ticks in previous.pulses if -0.7 <= t - gap < 0]
    after = [(t, ticks) for t, ticks in current.pulses if 0 <= t <= 1.6]
    if len(before) < 3 or len(after) < 6 or high <= low:
        return None

    # Integrate angular speed in ticks/s. Fitting position at real pulse instants avoids
    # differentiating sparse counts and assigning an artificial zero between pulses.
    points = before + after
    base = [(t, ticks - points[0][1] - low * t) for t, ticks in points]

    def error(delay, tau):
        residuals = []
        for time, position in base:
            elapsed = max(0, time - delay)
            travel = elapsed + tau * math.expm1(-elapsed / tau) if tau else elapsed
            residuals.append(position - (high - low) * travel)
        phase = sum(residuals) / len(residuals)
        return math.sqrt(sum((r - phase) ** 2 for r in residuals) / len(points))

    # Search two physical parameters with a coarse grid, then refine near the minimum.
    best = min((error(d / 40, t / 40), d / 40, t / 40)
               for d in range(25) for t in range(1, 33))
    _, delay, tau = best
    best = min((error(d / 200, t / 200), d / 200, t / 200)
               for d in range(max(0, round(delay * 200) - 5), min(120, round(delay * 200) + 5) + 1)
               for t in range(max(1, round(tau * 200) - 5), min(160, round(tau * 200) + 5) + 1))
    rmse, delay, tau = best
    # Require evidence of a transient, including pulses during the rise. If an instantaneous
    # response with its own delay fits almost as well, delay and tau cannot be separated.
    no_rise_rmse = min(error(d / 200, 0) for d in range(1 + round((delay + tau + 0.05) * 200)))
    if (rmse > 0.75 or no_rise_rmse - rmse < 0.05 or tau >= 0.8 or delay >= 0.6 or
            sum(delay <= t <= delay + 2 * tau for t, _ in after) < 2):
        return None
    return delay, tau


def calibrate(steps, ticks_per_rev, control_hz, filter_alpha):
    radians_per_tick = 2 * math.pi / ticks_per_rev
    control_period = 1 / control_hz
    keys = [(wheel, sign) for wheel in WHEELS for sign in (1, -1)]
    steady = {key: [] for key in keys}
    pi = {key: [] for key in keys}
    previous, previous_rate = None, None
    for step in steps:
        rate = step.steady_rate()
        if rate is not None:
            key = (step.wheel, 1 if step.pwm > 0 else -1)
            steady[key].append((radians_per_tick * rate, abs(step.pwm) / 100))
            if (previous_rate is not None and step.number == previous.number + 1 and
                    step.wheel == previous.wheel and step.pwm * previous.pwm > 0 and
                    abs(step.pwm) > abs(previous.pwm)):
                dynamics = fit_transition(previous, step, previous_rate, rate)
                if dynamics is not None:
                    delay, tau = dynamics
                    gain = radians_per_tick * (rate - previous_rate) / (abs(step.pwm - previous.pwm) / 100)
                    # Allow for the controller period and for the pulse-driven EMA in Wheel::update.
                    pulse_period = 1 / min(rate, previous_rate)
                    effective_delay = delay + control_period + pulse_period * (0.5 + (1 - filter_alpha) / filter_alpha)
                    target_time = 2 * effective_delay
                    kp = tau / (gain * (target_time + effective_delay))
                    integral_time = min(tau, 4 * (target_time + effective_delay))
                    pi[key].append((kp, integral_time))
        previous, previous_rate = step, rate

    params = {}
    for wheel in WHEELS:
        fits = []
        for sign in (1, -1):
            key = (wheel, sign)
            fit = fit_feedforward(steady[key])
            if fit is not None:
                fits.append(fit)
            print(f"{wheel} {sign:+d}: {len(steady[key])} patamares estáveis, "
                  f"{len(pi[key])} transientes aproveitáveis.", file=sys.stderr)
        if len(fits) == 2:
            params[f"{wheel}_static_duty"] = mean(fit[0] for fit in fits)
            params[f"{wheel}_duty_per_rad_s"] = mean(fit[1] for fit in fits)
        else:
            print(f"Feedforward {wheel}: faltam patamares válidos nos dois sentidos.", file=sys.stderr)

    if all(pi.values()):
        candidates = [candidate for group in pi.values() for candidate in group]
        kp = min(kp for kp, _ in candidates)
        params["speed_kp"] = kp
        params["speed_ki"] = kp / max(ti for _, ti in candidates)
    else:
        print("PI sem sugestão: é preciso resolver pelo menos um transiente por roda e por sentido.",
              file=sys.stderr)
    return params


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv_path", help="CSV produzido por motor_test --calibrate")
    parser.add_argument("--ticks-per-rev", type=int, default=12)
    parser.add_argument("--control-hz", type=float, default=20.0)
    parser.add_argument("--velocity-filter-alpha", type=float, default=0.5)
    args = parser.parse_args()
    if (args.ticks_per_rev <= 0 or not math.isfinite(args.control_hz) or args.control_hz <= 0 or
            not 0 < args.velocity_filter_alpha <= 1):
        parser.error("Parâmetros inválidos de resolução, frequência ou filtro.")

    try:
        params = calibrate(read_steps(args.csv_path), args.ticks_per_rev, args.control_hz,
                           args.velocity_filter_alpha)
    except (OSError, ValueError, TypeError, csv.Error) as error:
        parser.error(str(error))
    for name, value in params.items():
        print(f"<param name='{name}'>{value:.8g}</param>")
    return 0 if len(params) == 6 else 1


if __name__ == "__main__":
    sys.exit(main())
