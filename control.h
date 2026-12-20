#ifndef CONTROL_H
#define CONTROL_H

#define DT 0.001
#define STEPS 6000

typedef struct {
    double kp, ki, kd;
    double integral, previous, slope;
    int initialized;
} PID;

typedef struct { double current, speed; } Motor;

PID defaults(void);
double update(PID *p, double target, double speed);
void advance(Motor *m, double voltage, double load);

#endif
