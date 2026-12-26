/**
 * test_pid.c - runs the STM32 pid.c on the PC.
 *
 * 1. Small unit checks: does each part (P, I, D) do what it should?
 * 2. The same push test as sim/fall.py, with the C controller.
 *    The printed angles must match what fall.py prints.
 *
 * Build and run (from the repo root):
 *   gcc -Wall -Wextra -Ifirmware/hil_controller/Core/Inc \
 *       tests/test_pid.c firmware/hil_controller/Core/Src/pid.c -lm -o /tmp/test_pid
 *   /tmp/test_pid
 */
#include <math.h>
#include <stdio.h>
#include "pid.h"

static int failures = 0;

static void check(const char *name, float got, float want)
{
    int ok = fabsf(got - want) < 1e-4f;
    printf("%s %-32s got %10.5f  want %10.5f\n", ok ? "PASS" : "FAIL", name, got, want);
    if (!ok)
        failures++;
}

static void unit_checks(void)
{
    pid_ctrl_t pid;

    /* P only: u = kp * theta */
    pid_init(&pid, 40.0f, 0.0f, 0.0f, 0.005f);
    check("P only", pid_update(&pid, 0.1f, 0.0f), 4.0f);

    /* D only: u = kd * omega */
    pid_init(&pid, 0.0f, 0.0f, 6.0f, 0.005f);
    check("D only", pid_update(&pid, 0.0f, 0.5f), 3.0f);

    /* I only: integral grows by theta*dt each call */
    pid_init(&pid, 0.0f, 60.0f, 0.0f, 0.005f);
    pid_update(&pid, 0.1f, 0.0f);                   /* integral = 0.0005 */
    check("I after 2 calls", pid_update(&pid, 0.1f, 0.0f), 60.0f * 0.001f);

    /* reset clears the integral */
    pid_reset(&pid);
    check("I after reset", pid_update(&pid, 0.0f, 0.0f), 0.0f);
}

/* Same physics and push as sim/fall.py */
static void push_test(void)
{
    const double g = 9.81, L = 0.3, dt = 0.005;
    double theta = 0.0, omega = 0.0;
    pid_ctrl_t pid;

    pid_init(&pid, 40.0f, 60.0f, 6.0f, (float)dt);

    printf("\npush test (compare with: python3 sim/fall.py)\n");
    for (int step = 0; step < 2000; step++)
    {
        double t = step * dt;
        if (fabs(theta) > 45.0 * M_PI / 180.0)
        {
            printf("fell over at t = %.2f s\n", t);
            failures++;
            return;
        }

        /* the STM32 works in float, so the controller gets floats */
        double u = pid_update(&pid, (float)theta, (float)omega);
        double push = (t >= 0.5) ? 2.0 : 0.0;
        double alpha = (g / L) * theta - u / L + push;
        omega += alpha * dt;
        theta += omega * dt;

        if (step % 100 == 0)
            printf("t = %.2f s   angle = %.2f deg\n", t, theta * 180.0 / M_PI);
    }
}

int main(void)
{
    unit_checks();
    push_test();
    printf("\n%s (%d failure%s)\n", failures ? "FAILED" : "ALL PASSED",
           failures, failures == 1 ? "" : "s");
    return failures ? 1 : 0;
}
