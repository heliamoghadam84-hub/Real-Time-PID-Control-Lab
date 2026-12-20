#include "control.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

int main(void)
{
    PID p = defaults();
    for (int i = 0; i < 5000; ++i)
        assert(update(&p, 300, 0) == 24);
    assert(p.integral == 0);
    assert(update(&p, -300, 0) == -24);
    assert(p.integral == 0);
    assert(fabs(update(&p, 10, 0) - 8) < 1e-10);
    assert(p.slope == 0);
    update(&p, 10, 1);
    assert(p.slope > 0 && p.slope < 1000);

    Motor m = {5, 100};
    advance(&m, 15, 0.3);
    assert(fabs(m.speed-100) < 1e-10 && fabs(m.current-5) < 1e-10);

    p = defaults();
    m = (Motor){0};
    for (int i = 0; i < STEPS; ++i) {
        double target = i < 4000 ? 100 : 60;
        double u = update(&p, target, m.speed);
        assert(fabs(u) <= 24);
        advance(&m, u, i >= 2000 && i < 3000 ? 0.3 : 0);
        assert(isfinite(m.speed) && m.speed < (i < 3000 ? 102 : 103));
        if (i == 1999 || i == 2999 || i == 3999 || i == 5999)
            assert(fabs(target-m.speed) < 0.01);
    }
    puts("Controller, equilibrium and tracking tests passed.");
}
