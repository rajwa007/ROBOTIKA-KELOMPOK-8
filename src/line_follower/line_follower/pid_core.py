"""Logika PID dan perhitungan error garis (murni Python, tanpa ROS agar mudah diuji)."""
from typing import Optional


def line_error(left: bool, center: bool, right: bool) -> Optional[float]:
    """Posisi garis relatif terhadap robot dari tiga sensor IR.

    -1.0 = garis di kiri, 0.0 = di tengah, +1.0 = di kanan.
    Mengembalikan None jika tidak ada sensor yang mendeteksi garis.
    """
    active = int(left) + int(center) + int(right)
    if active == 0:
        return None
    return (-1.0 * int(left) + 1.0 * int(right)) / active


class PID:
    """PID sederhana dengan batas integral (anti-windup) dan batas keluaran."""

    def __init__(self, kp: float, ki: float, kd: float,
                 integral_limit: float = 1.0, output_limit: float = 2.0):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.integral_limit = abs(integral_limit)
        self.output_limit = abs(output_limit)
        self.reset()

    def reset(self) -> None:
        self._integral = 0.0
        self._prev_error: Optional[float] = None

    def compute(self, error: float, dt: float) -> float:
        derivative = 0.0
        if dt > 0.0:
            self._integral += error * dt
            self._integral = max(-self.integral_limit,
                                 min(self.integral_limit, self._integral))
            if self._prev_error is not None:
                derivative = (error - self._prev_error) / dt
        self._prev_error = error
        out = self.kp * error + self.ki * self._integral + self.kd * derivative
        return max(-self.output_limit, min(self.output_limit, out))
