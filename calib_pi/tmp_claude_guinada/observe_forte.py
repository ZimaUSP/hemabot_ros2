"""YawObserver com termo integral sobre o erro de rumo (manter rumo na reta).

delta = kp * erro_de_giro + ki * erro_de_rumo, limitado a +-limit.
O erro de rumo é a integral do erro de giro e só acumula enquanto o comando é reto
(|giro comandado| <= 0,03 rad/s); zera ao parar, em curvas e quando a IMU falha.
"""
from observe_yaw_correction import FIELDS, YawObserver, wheel_factors  # noqa: F401

FIELDS_PI = (*FIELDS, 'heading_error_rad')


def _clamp(valor, limite):
    return max(-limite, min(valor, limite))


class YawObserverPI(YawObserver):
    def __init__(self, factors, gain, limit, ki, heading_limit=0.3):
        super().__init__(factors, gain=gain, limit=limit)
        self.ki = ki
        self.heading_limit = heading_limit
        self.heading_error = 0.0
        self.last_stamp = None

    def evaluate(self, stamp, linear, yaw, imu):
        result = super().evaluate(stamp, linear, yaw, imu)
        if result['state'] != 'active' or abs(yaw) > 0.03 or self.ki == 0.0:
            self.heading_error, self.last_stamp = 0.0, None
            result['heading_error_rad'] = 0.0
            return result
        error = result['yaw_error_rad_s']
        if self.last_stamp is not None:
            dt = (stamp - self.last_stamp) * 1e-9
            if 0.0 < dt < 0.2:
                self.heading_error = _clamp(self.heading_error + error * dt, self.heading_limit)
        self.last_stamp = stamp
        delta = _clamp(self.gain * error + self.ki * self.heading_error, self.limit)
        result.update(delta_yaw_rad_s=delta, delta_left_wheel_rad_s=delta * self.left_factor,
                      delta_right_wheel_rad_s=delta * self.right_factor,
                      heading_error_rad=self.heading_error)
        return result
