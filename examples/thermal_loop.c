/*
 * thermal_loop.c - end-to-end demo: relay-autotune a simulated heater,
 * then run the closed loop with the Tyreus-Luyben tuning, the
 * conservative choice for a lag-plus-dead-time plant like this one.
 * The plant is a first-order lag (tau = 30 s, gain 1.2 C per % output)
 * plus 10 s of dead time, like a small oven or soldering station.
 * Developer: Zeraig Amine. MIT license.
 */
#include "pid.h"

#include <stdio.h>
#include <string.h>

#define DT 0.5f
#define DELAY_STEPS 20 /* 10 s dead time */

typedef struct {
    float pv;
    float delay[DELAY_STEPS];
    int head;
} plant_t;

static float plant_step(plant_t *p, float u)
{
    float delayed = p->delay[p->head];
    p->delay[p->head] = u;
    p->head = (p->head + 1) % DELAY_STEPS;
    p->pv += (DT / 30.0f) * ((20.0f + 1.2f * delayed) - p->pv);
    return p->pv;
}

int main(void)
{
    plant_t plant;
    pid_tune_config_t tc;
    pid_tuner_t tuner;
    pid_tune_status_t st = PID_TUNE_RUNNING;
    pid_config_t cfg;
    pid_t pid;
    int i, steps = 0;
    float peak = 0.0f;

    memset(&plant, 0, sizeof(plant));
    plant.pv = 20.0f;

    memset(&tc, 0, sizeof(tc));
    tc.setpoint = 50.0f; tc.bias = 25.0f; tc.relay_amplitude = 15.0f;
    tc.hysteresis = 0.2f; tc.dt = DT;
    tc.out_min = 0.0f; tc.out_max = 100.0f;
    tc.direction = PID_DIRECT; tc.min_periods = 3; tc.max_samples = 4000;
    pid_tuner_init(&tuner, &tc);
    while (st == PID_TUNE_RUNNING && steps < 4000) {
        float u = 0.0f;
        st = pid_tuner_update(&tuner, plant.pv, &u);
        plant_step(&plant, u);
        steps++;
    }
    if (st != PID_TUNE_DONE) {
        printf("autotune failed, status %d\n", (int)st);
        return 1;
    }
    printf("relay autotune: Ku=%.3f  Tu=%.1f s  cycle amplitude=%.2f C\n",
           (double)tuner.ultimate_gain, (double)tuner.ultimate_period,
           (double)tuner.cycle_amplitude);
    printf("  ziegler-nichols kp=%.3f ki=%.4f kd=%.3f\n",
           (double)tuner.ziegler_nichols.kp,
           (double)tuner.ziegler_nichols.ki,
           (double)tuner.ziegler_nichols.kd);
    printf("  tyreus-luyben   kp=%.3f ki=%.4f kd=%.3f\n",
           (double)tuner.tyreus_luyben.kp,
           (double)tuner.tyreus_luyben.ki,
           (double)tuner.tyreus_luyben.kd);
    printf("  no-overshoot    kp=%.3f ki=%.4f kd=%.3f\n",
           (double)tuner.no_overshoot.kp,
           (double)tuner.no_overshoot.ki,
           (double)tuner.no_overshoot.kd);

    /* Closed loop from cold with the Tyreus-Luyben tuning. */
    memset(&plant, 0, sizeof(plant));
    plant.pv = 20.0f;
    pid_config_defaults(&cfg);
    cfg.kp = tuner.tyreus_luyben.kp;
    cfg.ki = tuner.tyreus_luyben.ki;
    cfg.kd = tuner.tyreus_luyben.kd;
    cfg.dt = DT; cfg.out_min = 0.0f; cfg.out_max = 100.0f;
    cfg.deriv_tau = 1.0f;
    pid_init(&pid, &cfg);

    printf("\nclosed loop, setpoint 50 C:\n");
    for (i = 0; i < 1200; i++) {
        float u = 0.0f;
        pid_update(&pid, 50.0f, plant.pv, 0.0f, &u);
        plant_step(&plant, u);
        if (plant.pv > peak) peak = plant.pv;
        if (i % 120 == 0)
            printf("  t=%5.0f s  pv=%6.2f C  output=%5.1f %%\n",
                   (double)(i * DT), (double)plant.pv, (double)u);
    }
    printf("  final pv=%.2f C  peak=%.2f C  overshoot=%.2f C\n",
           (double)plant.pv, (double)peak, (double)(peak - 50.0f));
    return 0;
}
