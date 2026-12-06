class PIDCore:
    def __init__(self, kp: float = 1.15, ki: float = 0.0, kd: float = 0.08, max_out: float = 2.4):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.max_out = max_out
        self.integral = 0.0
        self.prev_error = None

    def compute(self, error: float, dt: float) -> float:
        if dt <= 0.0:
            return 0.0
        self.integral = max(-0.4, min(0.4, self.integral + error * dt))
        derivative = 0.0 if self.prev_error is None else (error - self.prev_error) / dt
        self.prev_error = error
        out = (self.kp * error) + (self.ki * self.integral) + (self.kd * derivative)
        return max(-self.max_out, min(self.max_out, out))
