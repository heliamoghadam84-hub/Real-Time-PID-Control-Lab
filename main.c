#define _POSIX_C_SOURCE 200809L
#include "control.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#ifdef _WIN32
#include <windows.h>
static double now(void)
{
    LARGE_INTEGER ticks, freq;
    QueryPerformanceFrequency(&freq);
    QueryPerformanceCounter(&ticks);
    return (double)ticks.QuadPart / freq.QuadPart;
}
#else
#include <time.h>
static double now(void)
{
    struct timespec t;
    if (clock_gettime(CLOCK_MONOTONIC, &t)) {
        perror("clock");
        exit(1);
    }
    return t.tv_sec + t.tv_nsec * 1e-9;
}
#endif

static void wait_until(double deadline)
{
    while (now() < deadline) {
#ifndef _WIN32
        if (deadline - now() > 0.00025) {
            struct timespec delay = {0, 100000};
            nanosleep(&delay, NULL);
        }
#endif
    }
}

typedef struct {
    double ref, speed, current, voltage, load, late;
} Sample;
static Sample data[STEPS];

static int save(void)
{
    FILE *f = fopen("trace.csv", "w");
    if (!f) return 0;
    fprintf(f, "time_s,target_rad_s,speed_rad_s,current_A,voltage_V,load_Nm,late_us\n");
    for (int i = 0; i < STEPS; ++i) {
        Sample s = data[i];
        fprintf(f, "%.3f,%.6f,%.9f,%.9f,%.9f,%.3f,%.3f\n",
                i*DT, s.ref, s.speed, s.current, s.voltage, s.load, s.late);
    }
    int ok = !ferror(f);
    return fclose(f) == 0 && ok;
}

static int compare_delay(const void *a, const void *b)
{
    double x = *(const double *)a, y = *(const double *)b;
    return (x > y) - (x < y);
}

static void timing(void)
{
    static double delays[STEPS];
    double squares = 0;
    for (int i = 0; i < STEPS; ++i) {
        delays[i] = data[i].late;
        if (i) {
            double jitter = delays[i] - delays[i-1];
            squares += jitter*jitter;
        }
    }
    qsort(delays, STEPS, sizeof(double), compare_delay);
    printf("Start delay p50 %.2f us | p99 %.2f us | period jitter RMS %.2f us\n",
           delays[STEPS/2-1], delays[STEPS*99/100-1], sqrt(squares/(STEPS-1)));
}

int main(int argc, char **argv)
{
    PID p = defaults();
    Motor m = {0};
    int realtime = argc > 1 && !strcmp(argv[1], "--realtime");
    int live = argc > 1 && !strcmp(argv[1], "--live");
    realtime |= live;
    int first = 1 + realtime;
    if (argc != first) {
        if (argc != first + 3) goto usage;
        double *gains[] = {&p.kp, &p.ki, &p.kd};
        for (int j = 0; j < 3; ++j) {
            char *end;
            double v = strtod(argv[first+j], &end);
            if (*end || end == argv[first+j] || !isfinite(v) || v < 0 || v > 1000)
                goto usage;
            *gains[j] = v;
        }
    }

    double peak = 0, iae = 0, worst = 0, start = now();
    int missed = 0;
    for (int i = 0; i < STEPS; ++i) {
        double release = start + i*DT;
        if (realtime) wait_until(release);
        double late = realtime ? (now() - release)*1e6 : 0;
        double ref = i < 200 ? 0 : (i < 4000 ? 100 : 60);
        double load = i >= 2000 && i < 3000 ? 0.3 : 0;
        double u = update(&p, ref, m.speed);
        data[i] = (Sample){ref, m.speed, m.current, u, load, late};
        if (i < 2000 && m.speed > peak) peak = m.speed;
        if (late > worst) worst = late;
        iae += fabs(ref - m.speed)*DT;
        advance(&m, u, load);
        if (live && i%100 == 0) {
            printf("\r%4.1fs  ref %3.0f  speed %7.2f rad/s  drive %+6.2f V  misses %d   ",
                   i*DT, ref, data[i].speed, u, missed);
            fflush(stdout);
        }
        if (realtime && now() > release + DT) ++missed;
    }
    if (realtime) {
        wait_until(start + STEPS*DT);
        printf("\nElapsed %.6f s | max start delay %.2f us | missed deadlines %d/%d\n",
               now()-start, worst, missed, STEPS);
        timing();
    }
    printf("First overshoot %.3f%% | IAE %.5f rad | final abs error %.8f rad/s\n",
           fmax(0, peak-100), iae, fabs(60-m.speed));
    if (!save()) {
        fputs("Cannot write trace.csv\n", stderr);
        return 1;
    }
    return 0;
usage:
    fprintf(stderr, "Usage: %s [--realtime|--live] [Kp Ki Kd] (each 0..1000)\n", argv[0]);
    return 2;
}
