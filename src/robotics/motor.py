class MotorModel:
    """Simple DC motor estimate. Duty is percent from minus 100 to 100."""

    def __init__(self, max_rpm: float, deadband_percent: float = 8.0):
        if max_rpm <= 0:
            raise ValueError("max rpm must be positive")
        if not 0 <= deadband_percent < 100:
            raise ValueError("deadband must sit below 100")
        self.max_rpm = float(max_rpm)
        self.deadband = float(deadband_percent)

    @staticmethod
    def clamp_duty(duty: float) -> float:
        return max(-100.0, min(100.0, float(duty)))

    def pwm_to_rpm(self, duty: float) -> float:
        duty = self.clamp_duty(duty)
        if abs(duty) <= self.deadband:
            return 0.0
        usable = (abs(duty) - self.deadband) / (100.0 - self.deadband)
        return (1.0 if duty > 0 else -1.0) * usable * self.max_rpm

    def rpm_to_pwm(self, rpm: float) -> float:
        rpm = max(-self.max_rpm, min(self.max_rpm, float(rpm)))
        if rpm == 0:
            return 0.0
        usable = abs(rpm) / self.max_rpm
        duty = self.deadband + usable * (100.0 - self.deadband)
        return (1.0 if rpm > 0 else -1.0) * duty
