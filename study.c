#include "control.h"
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

typedef struct { double iae, ripple, peak, end; } Metrics;

// Fixed stream per trial gives each controller the same measurement errors.
static double noise(uint32_t *state)
{
    *state = 1664525u * *state + 1013904223u;
    return 2.0 * (*state / 4294967296.0) - 1;
}

static Metrics trial(PID p, uint32_t seed, double amplitude, double torque)
{
    Motor m = {0};
    Metrics result = {0};
    double previous = 0;
    for (int i = 0; i < STEPS; ++i) {
        double ref = i < 200 ? 0 : (i < 4000 ? 100 : 60);
        double load = i >= 2000 && i < 3000 ? torque : 0;
        double voltage = update(&p, ref, m.speed + amplitude*noise(&seed));
        result.iae += fabs(ref - m.speed)*DT;
        result.ripple += (voltage-previous)*(voltage-previous);
        previous = voltage;
        if (i < 2000) result.peak = fmax(result.peak, m.speed - 100);
        advance(&m, voltage, load);
    }
    result.ripple = sqrt(result.ripple/STEPS);
    result.end = fabs(60-m.speed);
    return result;
}

static double cost(Metrics m)
{
    return m.iae + 2*m.ripple + 0.5*m.peak;
}

static PID tune(int mode)
{
    PID best = {0};
    double minimum = HUGE_VAL;
    for (int a = 2; a <= 20; ++a)
        for (int b = 0; b <= (mode ? 24 : 0); ++b)
            for (int c = 0; c <= (mode == 2 ? 6 : 0); ++c) {
                PID p = {.kp = a*0.2, .ki = mode ? 2+b*3 : 0,
                         .kd = mode == 2 ? 0.002 + c*0.004 : 0};
                double score = cost(trial(p, 1, 0, 0.3))
                             + cost(trial(p, 2, 0.4, 0.3));
                if (score < minimum) {
                    minimum = score;
                    best = p;
                }
            }
    return best;
}

int main(void)
{
    const char *names[] = {"P", "PI", "PID", "Original"};
    puts("controller,kp,ki,kd,seed,noise_bound,load,iae,delta_v_rms,overshoot_pct,final_error,cost");
    for (int k = 0; k < 4; ++k) {
        PID p = k == 3 ? defaults() : tune(k);
        for (int j = 0; j <= 30; ++j) {
            double amp = j ? 0.6 : 0;
            double torque = j ? 0.2 + 0.1*(j%3) : 0.3;
            Metrics m = trial(p, 100+j, amp, torque);
            if (!isfinite(cost(m)) || !isfinite(m.end)) return 1;
            printf("%s,%.4f,%.4f,%.4f,%d,%.2f,%.2f,%.9f,%.9f,%.9f,%.9f,%.9f\n",
                   names[k], p.kp, p.ki, p.kd, 100+j, amp, torque,
                   m.iae, m.ripple, m.peak, m.end, cost(m));
        }
    }
    return fflush(stdout) || ferror(stdout) ? EXIT_FAILURE : EXIT_SUCCESS;
}
