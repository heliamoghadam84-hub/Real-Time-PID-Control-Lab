# DC motor control lab · C11

Compare P, PI and PID speed control under actuator saturation, changing loads and sensor noise. All simulation, timing, tuning and benchmark trials run in C. Python independently checks the numerical solution and generates the comparison figure.

![Load rejection and tracking versus control effort](benchmark.png)

## Findings

| Controller | Kp / Ki / Kd | Clean IAE (rad) | Mean noisy IAE (rad) | Mean noisy RMS ΔV (V) | Largest pole magnitude |
|---|---|---:|---:|---:|---:|
| Original PID | 0.8 / 5 / 0.01 | 19.256 | 19.346 | 0.990 | 0.9918 |
| P | 4 / 0 / 0 | 29.292 | 29.300 | 1.991 | 0.9530 |
| PI | 2.2 / 41 / 0 | 15.482 | 15.767 | 1.184 | 0.9689 |
| PID | 2.2 / 38 / 0.002 | 15.521 | 15.787 | 1.265 | 0.9636 |

The tuned PID reduces clean integrated absolute error by 19.4% versus the original. With noise, its mean RMS voltage increment rises by about 28%. PI gives the lowest average test cost here. The original controller produces smoother commands. These conclusions apply to this model and experiment.

## Reproduce the study

On Linux with GCC, Make and Python 3 in a virtual environment:

```sh
make test
python3 -m pip install numpy scipy matplotlib
make report
./sim --live 2.2 38 0.002
./sim --realtime 2.2 38 0.002
```

On Windows with MinGW-w64 and Python, build sim.exe as described below, then run in PowerShell:

```powershell
gcc -std=c11 -O2 study.c control.c -lm -o study.exe
cmd /c ".\study.exe > comparison.csv"
python -m pip install numpy scipy matplotlib
python validate.py
.\sim.exe --live 2.2 38 0.002
```

The live terminal refreshes every 100 ms. Use --realtime for timing measurements without display overhead. The default gains remain the original baseline. The report overwrites comparison.csv, summary.csv, benchmark.png and trace.csv, leaving the baseline trace. The standalone study executable writes CSV to standard output.

### Tuning and held-out evaluation

1. **study.c** searches Kp from 0.2 to 4 by 0.2, Ki from 2 to 74 by 3 for PI/PID, and Kd from 0.002 to 0.026 by 0.004 for PID. Missing terms are zero. The 4,020 candidates each run twice at 0.30 N m, once clean and once with bounded uniform sensor noise of ±0.4 rad/s (seed 2).
2. Minimize summed training cost per family. Each trial scores IAE + 2 × RMS voltage increment + 0.5 × first overshoot in percentage points. The weights express a design preference across different units. RMS includes transitions and uses zero initial voltage. A boundary winner such as P does not establish a global optimum.
3. **comparison.csv** records a nominal check and 30 paired noisy trials per controller. Seeds 101–130 use ±0.6 rad/s noise with ten trials each at 0.2, 0.3 and 0.4 N m. Only the sensor is noisy. Metrics use true speed. The reference schedule is shared with training.
4. **validate.py** compares all clean traces against a separate closed-loop implementation using matrix exponentiation for exact plant propagation under held inputs. Maximum speed discrepancy was below 0.000003 rad/s. It checks IAE consistency and spectral radius below one for the unsaturated discrete linear model. This local test cannot certify global stability with clipping. **verify_motor.m** optionally replays the logged inputs in MATLAB and has not been run here.
5. **timing.txt** records a Linux run with tuned PID. Period jitter is the RMS difference of consecutive start delays. The p50 and p99 values are nearest-rank start delays. Timing varies by machine and load. No hardware was connected.

## Baseline experiment

A 1 kHz sampled controller drives a simulated DC motor through a bidirectional ±24 V supply. Run six seconds of simulated time as fast as possible or pace the same experiment against a monotonic clock. The simulator and tests use C11 with no third-party libraries.

![Speed tracking and voltage during a load pulse](response.png)

## Run

From the extracted project directory with GCC on Windows (MinGW-w64, PowerShell):

```powershell
gcc -std=c11 -O2 -Wall -Wextra main.c control.c -lm -o sim.exe
.\sim.exe
.\sim.exe --realtime
gcc -std=c11 -O2 test.c control.c -lm -o tests.exe
.\tests.exe
```

On Linux with GCC and Make:

```sh
make test
./sim --realtime
./sim 0.8 0 0
./sim --realtime 0.8 5 0.01
```

Optional gains are Kp, Ki and Kd in that order, each from 0 to 1000. The parser bounds do not guarantee stability. Try proportional control alone and compare final error with the default PID. Each successful run overwrites **trace.csv** in the working directory. Close the CSV in Excel before rerunning.

## Experiment

| Time (s) | Target (rad/s) | Opposing torque (N m) |
|---|---:|---:|
| 0–0.2 | 0 | 0 |
| 0.2–2 | 100 | 0 |
| 2–3 | 100 | 0.30 |
| 3–4 | 100 | 0 |
| 4–6 | 60 | 0 |

Original default run from rest, with no sensor noise:

| Measurement | Result |
|---|---:|
| First step overshoot before load | 1.011% |
| First step settling time within ±2% until load | 367 ms |
| Minimum speed under load | 97.619 rad/s |
| Maximum speed after unloading | 102.381 rad/s |
| Integral of absolute error over 6 s | 19.25585 rad |
| Absolute error at 6 s | 0.00000026 rad/s |

The initial voltage saturates. Adding torque slows the shaft until the controller raises the drive from about 12 to 15 V. Removing torque briefly accelerates the shaft while the integral term adjusts.

## Implementation

- **control.h / control.c** expose independent controller and motor state. Use defaults() and a zero-initialized Motor to reset.
- **main.c** schedules releases, records samples in memory and writes CSV after the loop. Each row holds the state before integration and the command applied for the next millisecond. The last row is at 5.999 s. The terminal reports the integrated state at 6 s.
- **test.c** checks saturation in both directions, anti-windup, derivative filtering, equilibrium, transient bounds and recovery. The tests allow a 2 rad/s upward excursion before unloading and 3 rad/s afterward. The workflow also checks CSV length and rejects invalid gains.

### Plant

With current i and angular velocity w, the continuous model is

```text
di/dt = (V - R i - Ke w) / L
dw/dt = (Kt i - b w - load) / J
```

Illustrative SI parameters: R = 1 ohm, L = 10 mH, Ke = 0.1 V s/rad, Kt = 0.1 N m/A, J = 0.005 kg m² and b = 0.002 N m s/rad. Fourth-order Runge–Kutta integrates with constant voltage and load per step. At 100 rad/s under 0.3 N m, equilibrium requires 5 A and 15 V. No current limit, switching dynamics or hardware interface is modeled.

### Controller

For h = 0.001 s and filter time constant 0.010 s:

```text
e = target - w
slope += h / (0.010 + h) * ((w - previous_w) / h - slope)
raw = 0.8 e + integral - 0.01 slope
voltage = clamp(raw, -24, 24)
integral += 5 h e    # only when error does not drive saturation further
```

The first derivative sample is zero. Differentiating measured speed avoids a derivative spike on target changes. These are the original manual gains for the baseline.

### Timing limits

Soft real-time simulation only. Absolute releases avoid cumulative drift. Late steps run immediately with fixed simulation time increments. This preserves numerical reproducibility even if the host falls behind. Windows uses a busy wait and can occupy one CPU core. POSIX uses short sleeps followed by polling.

The late_us column measures start delay relative to scheduled release (zero in fast mode). A miss means the step finished after its next release. One Linux workspace run took 6.000043 s with 108 misses in 6000 steps and 7481 µs maximum start delay. Total duration alone cannot establish deadline compliance. Measure again on your machine. Windows execution has not been verified.
