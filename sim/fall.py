import math
import matplotlib.pyplot as plt

g = 9.81
L = 0.3
dt = 0.005
alpha = 0.0
theta = math.radians(0)
omega = 0.0
kp = 40
kd = 6
ki = 60
integral = 0.0


def pid_update(theta, omega, integral):
    """The controller: the part that will later run in C on the STM32.

    Gets the tilt (theta) and tilt speed (omega), and the integral from the last call.
    Returns the motor command u and the new integral.
    """
    integral = integral + theta * dt                     # I: add up the tilt over time
    u = kp * theta + ki * integral + kd * omega          # P + I + D
    return u, integral


times = []
angles = []

for step in range(2000):              # 2000 steps * 5 ms = 10 seconds
    t = step * dt                    # current time in seconds

    # Stop if the robot has fallen over
    if abs(theta) > math.radians(45):
        print(f"fell over at t = {t:.2f} s")
        break

    # Controller (later: STM32)
    u, integral = pid_update(theta, omega, integral)

    # Physics of the robot (stays on the PC)
    push = 2.0 if t >= 0.5 else 0.0     # a constant push from 0.5 s on
    alpha = (g / L) * theta - u / L + push
    omega = omega + alpha * dt
    theta = theta + omega * dt

    if step % 100 == 0:               # print only every 100th step (every 0.5 s)
        print(f"t = {t:.2f} s   angle = {math.degrees(theta):.2f} deg")
    
    times.append(t)
    angles.append(math.degrees(theta))

plt.plot(times, angles)
plt.xlabel("time [s]")
plt.ylabel("tilt angle [deg]")
plt.title("Robot with PID controller and a push")
plt.grid(True)
plt.show()