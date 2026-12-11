import csv
from contextlib import redirect_stderr
import io
import math
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from calibrate_wheel_speed import FIELDS, calibrate, fit_transition, read_steps


def write_trace(path, tau):
    """Generate 100 Hz samples of a 12-tick encoder on two first-order motors."""
    delay = 0.08
    radians_per_tick = math.pi / 6
    with path.open("w", newline="") as output:
        writer = csv.writer(output)
        writer.writerow(FIELDS)
        step, start = 0, 100000
        ticks = [0, 0]
        for wheel, (static, slope) in enumerate(((0.22, 0.07), (0.24, 0.08))):
            for sign in (1, -1):
                previous_rate = 0.0
                for pwm in (45, 58, 71, 84):
                    rate = (pwm / 100 - static) / slope / radians_per_tick
                    pwm_pair = (sign * pwm, 0) if wheel == 0 else (0, sign * pwm)
                    initial = ticks[wheel]
                    last_count, last_pulse = 0, 0

                    def position(time):
                        elapsed = max(0, time - delay)
                        travel = elapsed + tau * math.expm1(-elapsed / tau) if tau else elapsed
                        return 0.37 + previous_rate * time + (rate - previous_rate) * travel

                    for sample in range(401):
                        time = sample / 100
                        count = math.floor(position(time))
                        if count > last_count:
                            low, high = time - 0.01, time
                            for _ in range(20):
                                middle = (low + high) / 2
                                if position(middle) < count:
                                    low = middle
                                else:
                                    high = middle
                            last_pulse = start + round(high * 1e6)
                            last_count = count
                        ticks[wheel] = initial + sign * count
                        writer.writerow((start + sample * 10000, step, start, 4000, *pwm_pair,
                                         ticks[0], last_pulse if wheel == 0 else 0,
                                         ticks[1], last_pulse if wheel == 1 else 0))

                    previous_rate = rate
                    step += 1
                    start += 4010000
                start += 2000000


class CalibrationTest(unittest.TestCase):
    def test_recovers_feedforward_and_suggests_shared_pi(self):
        with TemporaryDirectory() as temp:
            path = Path(temp) / "encoder.csv"
            write_trace(path, tau=0.30)
            steps = list(read_steps(path))
            with redirect_stderr(io.StringIO()):
                params = calibrate(steps, 12, 20, 0.5)

        self.assertAlmostEqual(params["left_static_duty"], 0.22, delta=0.005)
        self.assertAlmostEqual(params["right_static_duty"], 0.24, delta=0.005)
        self.assertAlmostEqual(params["left_duty_per_rad_s"], 0.07, delta=0.002)
        self.assertAlmostEqual(params["right_duty_per_rad_s"], 0.08, delta=0.002)
        self.assertGreater(params["speed_kp"], 0)
        self.assertGreater(params["speed_ki"], 0)
        delay, tau = fit_transition(steps[1], steps[2], steps[1].steady_rate(), steps[2].steady_rate())
        self.assertAlmostEqual(delay, 0.08, delta=0.03)
        self.assertAlmostEqual(tau, 0.30, delta=0.03)

    def test_fits_static_feedforward_without_inventing_pi_for_unresolved_transient(self):
        with TemporaryDirectory() as temp:
            path = Path(temp) / "encoder.csv"
            write_trace(path, tau=0)
            with redirect_stderr(io.StringIO()):
                params = calibrate(read_steps(path), 12, 20, 0.5)

        self.assertEqual(len(params), 4)
        self.assertNotIn("speed_kp", params)
        self.assertNotIn("speed_ki", params)


if __name__ == "__main__":
    unittest.main()
