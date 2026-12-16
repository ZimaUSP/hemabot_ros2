"""Nucleo puro do limite e watchdog do contrato de movimento."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class MotionCommand:
    """Comando diferencial reduzido as grandezas suportadas."""

    linear_x: float
    angular_z: float


ZERO_COMMAND = MotionCommand(0.0, 0.0)


class MotionSafety:
    """Satura comandos e produz uma unica parada quando o prazo expira."""

    def __init__(self, timeout_s, max_linear_m_s, max_angular_rad_s):
        values = (timeout_s, max_linear_m_s, max_angular_rad_s)
        if not all(math.isfinite(value) and value > 0.0 for value in values):
            raise ValueError('timeout e limites devem ser finitos e positivos')
        self.timeout_s = timeout_s
        self.max_linear_m_s = max_linear_m_s
        self.max_angular_rad_s = max_angular_rad_s
        self._deadline_s = None

    @staticmethod
    def _clamp(value, limit):
        return max(-limit, min(limit, value))

    def accept(self, now_s, linear_x, angular_z):
        """Aceita um comando finito, renova o prazo e devolve valores limitados."""
        if not all(math.isfinite(value) for value in (now_s, linear_x, angular_z)):
            raise ValueError('comando e instante devem ser finitos')
        self._deadline_s = now_s + self.timeout_s
        return MotionCommand(
            self._clamp(linear_x, self.max_linear_m_s),
            self._clamp(angular_z, self.max_angular_rad_s),
        )

    def stop(self):
        """Invalida a referencia atual e devolve o comando de parada."""
        self._deadline_s = None
        return ZERO_COMMAND

    def watchdog(self, now_s):
        """Devolve zero uma vez quando um comando ativo expira."""
        if not math.isfinite(now_s):
            raise ValueError('instante deve ser finito')
        if self._deadline_s is None or now_s < self._deadline_s:
            return None
        self._deadline_s = None
        return ZERO_COMMAND
