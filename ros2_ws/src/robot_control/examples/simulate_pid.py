import sys
from pathlib import Path

sys.path.insert(
    0,
    str(Path(__file__).resolve().parent.parent)
)

from pid_controller import PIDController

pid = PIDController(
    kp=2.0,
    ki=0.5,
    kd=0.1,
    setpoint=100.0
)

motor_speed = 0.0
dt = 0.1

print("PID Motor Simulation")

for step in range(20):

    control = pid.update(motor_speed, dt)

    motor_speed += control * dt

    print(
        f"Step: {step + 1} | "
        f"Motor Speed: {motor_speed:.2f} | "
        f"Output: {control:.2f}"
    )
