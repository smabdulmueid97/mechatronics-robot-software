import math


class TwoLinkArm:
    """Planar arm with two rigid links and revolute joints."""

    def __init__(self, link1: float, link2: float):
        if link1 <= 0 or link2 <= 0:
            raise ValueError("link lengths must be positive")
        self.link1 = float(link1)
        self.link2 = float(link2)

    def forward(self, theta1: float, theta2: float):
        x = self.link1 * math.cos(theta1) + self.link2 * math.cos(theta1 + theta2)
        y = self.link1 * math.sin(theta1) + self.link2 * math.sin(theta1 + theta2)
        return (x, y)

    def inverse(self, x: float, y: float, elbow_up: bool = True):
        r2 = x * x + y * y
        reach = self.link1 + self.link2
        if r2 > reach * reach + 1e-12:
            raise ValueError("target is outside reach")
        if r2 < (abs(self.link1 - self.link2)) ** 2 - 1e-12:
            raise ValueError("target is inside dead zone")
        cos2 = (r2 - self.link1**2 - self.link2**2) / (2 * self.link1 * self.link2)
        cos2 = max(-1.0, min(1.0, cos2))
        theta2 = math.acos(cos2)
        if elbow_up:
            theta2 = -theta2
        theta1 = math.atan2(y, x) - math.atan2(
            self.link2 * math.sin(theta2), self.link1 + self.link2 * math.cos(theta2)
        )
        return (theta1, theta2)
