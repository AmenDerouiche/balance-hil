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

times = [] 
angles = []

for step in range(2000):              # 2000 steps * 5 ms = 10 seconds
    t = step * dt                    # current time in seconds

    # TODO 1: stop if the robot has fallen.
    #   If abs(theta) is bigger than math.radians(45):
    #   print the time t, then leave the loop with: break

    if abs(theta) > math.radians(45) :
        print(f"fell over at t = {t:.2f} s")
        break

    # TODO 2: your three lines from step1.py (alpha, omega, theta)
    integral = integral + theta * dt
    u = kp * theta + ki * integral + kd * omega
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