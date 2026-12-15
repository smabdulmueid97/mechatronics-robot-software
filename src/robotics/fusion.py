class ComplementaryFilter:
    """Fuse gyro rate with accelerometer angle. Alpha near one trusts the gyro more."""

    def __init__(self, alpha=0.98, angle=0.0):
        if not 0.0 <= alpha <= 1.0:
            raise ValueError("alpha must sit between zero and one")
        self.alpha = float(alpha)
        self.angle = float(angle)

    def update(self, gyro_rate: float, accel_angle: float, dt: float) -> float:
        if dt <= 0:
            raise ValueError("dt must be positive")
        predicted = self.angle + gyro_rate * dt
        self.angle = self.alpha * predicted + (1.0 - self.alpha) * accel_angle
        return self.angle
