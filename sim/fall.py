import math

g = 9.81
L = 0.3
dt = 0.005
alpha = 0.0
theta = math.radians(1)
omega = 0.0
kp = 40
kd = 6


for step in range(2000):              # 400 steps * 5 ms = 2 seconds
    t = step * dt                    # current time in seconds

    # TODO 1: stop if the robot has fallen.
    #   If abs(theta) is bigger than math.radians(45):
    #   print the time t, then leave the loop with: break

    if abs(theta) > math.radians(45) :
        print(f"fell over at t = {t:.2f} s")
        break

    # TODO 2: your three lines from step1.py (alpha, omega, theta)
    u = kp * theta + kd * omega
    alpha = (g / L) * theta - u / L
    omega = omega + alpha * dt
    theta = theta + omega * dt

    if step % 100 == 0:               # print only every 20th step (every 0.1 s)
        print(f"t = {t:.2f} s   angle = {math.degrees(theta):.2f} deg")