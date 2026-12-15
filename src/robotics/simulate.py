import math

from .kinematics import TwoLinkArm
from .odometry import DifferentialDrive
from .pid import PID
from .planning import astar


def main():
    arm = TwoLinkArm(0.30, 0.25)
    target = (0.35, 0.20)
    joints = arm.inverse(*target)
    reached = arm.forward(*joints)
    print(f"arm target x={target[0]:.3f} y={target[1]:.3f}")
    print(f"arm joints rad theta1={joints[0]:.4f} theta2={joints[1]:.4f}")
    print(f"arm reached x={reached[0]:.4f} y={reached[1]:.4f}")

    pid = PID(kp=2.0, ki=1.5, kd=0.05, setpoint=1.0, output_limits=(-5.0, 5.0))
    value = 0.0
    dt = 0.01
    for _ in range(500):
        control = pid.update(value, dt)
        value += (control - value) * dt * 2.0
    print(f"pid final value={value:.4f} setpoint=1.0000 after 5.00 seconds")

    grid = [[0, 0, 0, 0], [0, 1, 1, 0], [0, 0, 0, 0], [0, 0, 1, 0]]
    path = astar(grid, (0, 0), (3, 3))
    print(f"astar path cells={len(path)} path={path}")

    robot = DifferentialDrive(wheel_radius=0.033, wheel_base=0.16)
    robot.update_distances(0.50, 0.50)
    robot.update_distances(-0.10, 0.10)
    x, y, theta = robot.pose
    print(f"odometry x={x:.4f} y={y:.4f} theta_deg={math.degrees(theta):.2f}")


if __name__ == "__main__":
    main()
