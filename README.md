# Mechatronics Robot Software

![Python](https://img.shields.io/badge/Python-3.11%20plus-blue)
![Licence](https://img.shields.io/badge/Licence-MIT-green)
![Tests](https://img.shields.io/badge/Tests-29%20passing-brightgreen)

Robot control code you can test on a laptop before touching hardware.
Status on 15 Dec 2026 is simulation only, with 29 tests passing and no robot hardware claimed.
The author is an AI engineer learning robotics in public, so every number here comes from simulation runs in this repo.

## Install in 30 seconds

```bash
git clone https://github.com/smabdulmueid97/mechatronics-robot-software.git
cd mechatronics-robot-software
PYTHONPATH=src python3 -m robotics.simulate
```

The package uses the Python standard library only, so install takes under 1 minute on a clean machine.

## Use it

The simulation prints arm joints, PID settling, A star path cells and odometry pose in 7 lines.
One run on 15 Dec 2026 reached arm target x 0.3500 and y 0.2000 with joints 1.1864 and minus 1.5041 radians.
The same run settled PID value at 0.9820 against setpoint 1.0000 after 5 seconds.

```python
from robotics import TwoLinkArm, PID, astar
arm = TwoLinkArm(0.30, 0.25)
joints = arm.inverse(0.35, 0.20)
print(arm.forward(*joints))
```

## What is inside

Kinematics covers a two link planar arm with forward and inverse solutions.
Control covers a PID controller with output limits and reset.
Estimation covers Kalman filters for one axis and for two axis constant velocity tracking.
Planning covers A star search on a grid with a clear no path result.
Odometry covers differential drive pose from left and right wheel distance.
Fusion covers a complementary filter that blends gyro rate with accelerometer angle.
Motor code maps PWM duty percent to an RPM estimate with deadband and clamping.

Embedded examples in the embedded folder show motor PWM with encoder interrupts, ultrasonic timing and a 100 Hz IMU loop.
ROS 2 examples in the ros2 folder show a pose publisher and subscriber pair that need a ROS 2 install.
Roadmap phases 0 to 5 sit in docs with a build and a gate test for each phase.

## Rules

Simulation comes first for every change in this repo.
Check board, wiring and polarity against the datasheet before power.
Set a current limit and fit an emergency stop before motor tests.
Never power motors from the logic supply.
Test wheels off the ground before any floor run.
Embedded sketches are example code and CI does not compile them.
ROS 2 nodes are examples and CI does not run them.

## Layout

```text
src/robotics/   kinematics, pid, kalman, planning, odometry, fusion, motor, simulate
tests/          29 tests for the simulation code
embedded/       Arduino style sketches for motor, ultrasonic and IMU timing
ros2/           pose publisher and subscriber examples
docs/phases/    phase 0 to phase 5 roadmap with gates
docs/guides/    parts tiers, simulation lab and safety checklist
docs/diagrams/  4 Mermaid diagrams
```

## Tests

```bash
python3 -m unittest discover -s tests
```

CI installs pytest and runs the same 29 tests on every push.
