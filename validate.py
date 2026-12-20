"""Independent exact zero-order-hold reference and local stability check."""
import csv
import subprocess
from pathlib import Path
import numpy as np
from scipy.linalg import expm
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

# Augment current and speed with constant voltage and load inputs.
h = 0.001
F = expm(h*np.array([[-100, -10, 100, 0], [20, -.4, 0, -200],
                     [0, 0, 0, 0], [0, 0, 0, 0]]))


def radius(kp, ki, kd):
    # State: current, speed, integral, previous speed, filtered derivative.
    def step(x):
        i, w, acc, old, slope = x
        slope = (0.01*slope + w-old)/(0.01+h)
        u = -kp*w + acc - kd*slope
        motor = F[:2] @ [i, w, u, 0]
        return [*motor, acc-h*ki*w if ki else 0, w, slope]
    return max(abs(np.linalg.eigvals(np.array([step(v) for v in np.eye(5)]).T)))


def check(gains):
    subprocess.run([str(Path('sim.exe' if Path('sim.exe').exists() else 'sim').resolve()),
                    *map(str, gains)], check=True, stdout=subprocess.DEVNULL)
    trace = np.loadtxt('trace.csv', delimiter=',', skiprows=1)
    assert trace.shape == (6000, 7)
    kp, ki, kd = gains
    i = w = acc = old = slope = 0.
    speeds = []
    for t, target, _, _, _, load, _ in trace:
        speeds.append(w)
        slope = (0.01*slope + w-old)/0.011
        old = w
        e = target-w
        raw = kp*e + acc - kd*slope
        u = min(24, max(-24, raw))
        if abs(raw) < 24 or raw*e <= 0:
            acc += h*ki*e
        i, w = F[:2] @ [i, w, u, load]
    err = max(abs(trace[:, 2]-speeds))
    assert err < 0.001 and max(abs(trace[:, 4])) <= 24
    return trace, err


with open('comparison.csv') as file:
    rows = list(csv.DictReader(file))
fig, (ax, bx) = plt.subplots(1, 2, figsize=(11, 4), layout='constrained')
ax.axvspan(2, 3, color='#f4dba3', alpha=.5)
summary = []
for name, color in zip(['P', 'PI', 'PID', 'Original'],
                       ['#8463bc', '#db7334', '#007d73', '#344564']):
    group = [r for r in rows if r['controller'] == name]
    assert [int(r['seed']) for r in group] == list(range(100, 131))
    gains = [float(group[0][key]) for key in ('kp', 'ki', 'kd')]
    rho = radius(*gains)
    assert rho < 1
    trace, error = check(gains)
    iae = h*sum(abs(trace[:, 1]-trace[:, 2]))
    assert abs(iae-float(group[0]['iae'])) < 1e-6
    ax.plot(trace[:, 0], trace[:, 2], label=name, color=color, lw=1.6)
    values = np.array([[float(r[key]) for key in ('iae', 'delta_v_rms', 'cost')]
                       for r in group[1:]])
    bx.scatter(values[:, 0], values[:, 1], color=color, s=22, alpha=.65)
    summary.append([name, rho, error, iae, *values.mean(axis=0)])
with open('summary.csv', 'w', newline='') as file:
    writer = csv.writer(file)
    writer.writerow(['controller','pole_radius','max_zoh_error','clean_iae',
                     'mean_noisy_iae','mean_noisy_delta_v_rms','mean_noisy_cost'])
    writer.writerows(summary)
ax.set(xlim=(1.9, 3.6), title='Load pulse  /  clean sensor',
       xlabel='Time (s)', ylabel='Speed (rad/s)')
ax.legend(ncol=2, fontsize=8)
bx.set(title='30 noisy trials per controller', xlabel='Integrated absolute error (rad)',
       ylabel='RMS voltage increment (V)')
for axis in (ax, bx):
    axis.grid(alpha=.2)
    axis.spines[['top','right']].set_visible(False)
fig.savefig('benchmark.png', dpi=160)
