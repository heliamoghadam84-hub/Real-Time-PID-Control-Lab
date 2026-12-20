#include "control.h"

PID defaults(void)
{
    PID p = {.kp = 0.8, .ki = 5, .kd = 0.01};
    return p;
}

double update(PID *p, double target, double speed)
{
    const double limit = 24, tau = 0.01;
    double error = target - speed;
    // Filter the measurement derivative to avoid setpoint kick.
    double raw = p->initialized ? (speed - p->previous) / DT : 0;
    p->initialized = 1;
    p->previous = speed;
    p->slope += DT / (tau + DT) * (raw - p->slope);

    double u = p->kp * error + p->integral - p->kd * p->slope;
    // Permit unwinding even while the voltage is clipped.
    if (!((u >= limit && error > 0) || (u <= -limit && error < 0)))
        p->integral += DT * p->ki * error;
    return u > limit ? limit : (u < -limit ? -limit : u);
}

static Motor rate(Motor m, double voltage, double load)
{
    const double R = 1, L = 0.01, K = 0.1, J = 0.005, b = 0.002;
    return (Motor){(voltage - R*m.current - K*m.speed) / L,
                   (K*m.current - b*m.speed - load) / J};
}

static Motor shift(Motor m, Motor k, double h)
{
    return (Motor){m.current + h*k.current, m.speed + h*k.speed};
}

void advance(Motor *m, double voltage, double load)
{
    // Classical RK4 with voltage and torque held over one sample.
    Motor a = rate(*m, voltage, load);
    Motor b = rate(shift(*m, a, DT/2), voltage, load);
    Motor c = rate(shift(*m, b, DT/2), voltage, load);
    Motor d = rate(shift(*m, c, DT), voltage, load);
    m->current += DT/6 * (a.current + 2*b.current + 2*c.current + d.current);
    m->speed += DT/6 * (a.speed + 2*b.speed + 2*c.speed + d.speed);
}
