import math


class DifferentialDrive:
    def __init__(self, wheel_radius: float, wheel_base: float):
        if wheel_radius <= 0 or wheel_base <= 0:
            raise ValueError("wheel size values must be positive")
        self.wheel_radius = float(wheel_radius)
        self.wheel_base = float(wheel_base)
        self.x = self.y = self.theta = 0.0

    @property
    def pose(self):
        return (self.x, self.y, self.theta)

    def update_distances(self, left_distance: float, right_distance: float):
        distance = (left_distance + right_distance) / 2.0
        delta_theta = (right_distance - left_distance) / self.wheel_base
        middle = self.theta + delta_theta / 2.0
        self.x += distance * math.cos(middle)
        self.y += distance * math.sin(middle)
        self.theta = math.atan2(math.sin(self.theta + delta_theta), math.cos(self.theta + delta_theta))
        return self.pose

    def update_rotations(self, left_rotations: float, right_rotations: float):
        circumference = 2 * math.pi * self.wheel_radius
        return self.update_distances(left_rotations * circumference, right_rotations * circumference)
