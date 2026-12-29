/* Host tests for pid.c. Developer: Zeraig Amine. */
#include "pid.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static int checks = 0, failures = 0;
#define CHECK(cond, name) do { \
    checks++; \
    if (!(cond)) { failures++; printf("FAIL: %s (line %d)\n", name, __LINE__); } \
} while (0)
#define NEAR(a, b, tol) (fabs((double)(a) - (double)(b)) <= (tol))

static pid_config_t base_cfg(void)
{
    pid_config_t c;
    pid_config_defaults(&c);
    c.out_min = -1000.0f; c.out_max = 1000.0f;
    return c;
}

int main(void)
{
    pid_t pid, pid2;
    pid_config_t cfg;
    float out = 0.0f;
    int i;

    /* --- validation --- */
    cfg = base_cfg();
    CHECK(pid_init(NULL, &cfg) == PID_ERR_NULL, "null pid");
    cfg = base_cfg();
    CHECK(pid_init(&pid, NULL) == PID_ERR_NULL, "null cfg");
    cfg.dt = 0.0f;
    CHECK(pid_init(&pid, &cfg) == PID_ERR_CONFIG, "dt zero rejected");
    cfg = base_cfg(); cfg.out_min = 10.0f; cfg.out_max = 10.0f;
    CHECK(pid_init(&pid, &cfg) == PID_ERR_CONFIG, "empty output range");
    cfg = base_cfg(); cfg.setpoint_weight_b = 1.5f;
    CHECK(pid_init(&pid, &cfg) == PID_ERR_CONFIG, "weight b range");
    cfg = base_cfg(); cfg.anti_windup = PID_AW_BACK_CALC; cfg.tracking_time = 0.0f;
    CHECK(pid_init(&pid, &cfg) == PID_ERR_CONFIG, "back-calc needs Tt");
    cfg = base_cfg(); cfg.integral_min = 5.0f; cfg.integral_max = -5.0f;
    CHECK(pid_init(&pid, &cfg) == PID_ERR_CONFIG, "integral limits order");
    memset(&pid, 0, sizeof(pid));
    CHECK(pid_update(&pid, 1, 0, 0, &out) == PID_ERR_NOT_INIT, "not init");
    cfg = base_cfg();
    CHECK(pid_init(&pid, &cfg) == PID_OK, "init ok");
    CHECK(pid_update(&pid, NAN, 0, 0, &out) == PID_ERR_INPUT, "NaN setpoint");
    CHECK(pid_update(&pid, 1, INFINITY, 0, &out) == PID_ERR_INPUT, "inf pv");
    CHECK(strcmp(pid_version(), "1.0.0") == 0, "version");

    /* --- proportional only --- */
    cfg = base_cfg(); cfg.kp = 2.0f;
    pid_init(&pid, &cfg);
    pid_update(&pid, 10, 4, 0, &out);
    CHECK(NEAR(out, 12.0, 1e-4), "P term kp*e");
    /* setpoint weight b=0: P on measurement only, no setpoint kick */
    cfg.setpoint_weight_b = 0.0f;
    pid_init(&pid, &cfg);
    pid_update(&pid, 10, 4, 0, &out);
    CHECK(NEAR(out, -8.0, 1e-4), "P on measurement b=0");

    /* --- integral accumulates in output units, ki per second --- */
    cfg = base_cfg(); cfg.kp = 0; cfg.ki = 0.5f; cfg.dt = 0.1f;
    pid_init(&pid, &cfg);
    for (i = 0; i < 10; i++) pid_update(&pid, 10, 0, 0, &out);
    CHECK(NEAR(out, 5.0, 1e-3), "I after 1s of e=10, ki=0.5");

    /* --- derivative on measurement: setpoint step causes no kick --- */
    cfg = base_cfg(); cfg.kp = 0; cfg.kd = 1.0f; cfg.dt = 0.1f;
    pid_init(&pid, &cfg);
    pid_update(&pid, 0, 0, 0, &out);
    pid_update(&pid, 100, 0, 0, &out);   /* setpoint jumps, pv still */
    CHECK(NEAR(out, 0.0, 1e-4), "no derivative kick on setpoint step");
    pid_update(&pid, 100, 1, 0, &out);   /* pv moves +1 in 0.1s */
    CHECK(NEAR(out, -10.0, 1e-3), "D opposes measurement rise");

    /* --- derivative filter softens a measurement spike --- */
    cfg.deriv_tau = 0.1f;                /* alpha = 0.5 */
    pid_init(&pid, &cfg);
    pid_update(&pid, 0, 0, 0, &out);
    pid_update(&pid, 0, 1, 0, &out);
    CHECK(NEAR(out, -5.0, 1e-3), "filtered derivative alpha=0.5");

    /* --- saturation + clamping anti-windup --- */
    cfg = base_cfg(); cfg.kp = 0; cfg.ki = 1.0f; cfg.dt = 1.0f;
    cfg.out_min = 0; cfg.out_max = 10;
    pid_init(&pid, &cfg);
    for (i = 0; i < 20; i++) pid_update(&pid, 100, 0, 0, &out);
    CHECK(NEAR(out, 10.0, 1e-4), "output saturated at max");
    CHECK(pid.integral <= 10.0f + 1e-4f, "clamping stops integral growth");
    pid_update(&pid, 0, 100, 0, &out);   /* error reverses hard */
    CHECK(out < 10.0f, "recovers immediately after saturation");

    /* --- back-calculation anti-windup pulls integral to the limit --- */
    cfg.anti_windup = PID_AW_BACK_CALC; cfg.tracking_time = 1.0f;
    pid_init(&pid, &cfg);
    for (i = 0; i < 50; i++) pid_update(&pid, 100, 0, 0, &out);
    CHECK(NEAR(out, 10.0, 1e-4), "back-calc saturated output");
    CHECK(pid.integral < 20.0f, "back-calc bounds integral");
    pid_update(&pid, 0, 100, 0, &out);
    CHECK(out < 10.0f, "back-calc recovers");

    /* --- no anti-windup really does wind up (documented behaviour) --- */
    cfg.anti_windup = PID_AW_NONE;
    pid_init(&pid, &cfg);
    for (i = 0; i < 20; i++) pid_update(&pid, 100, 0, 0, &out);
    CHECK(pid.integral > 1000.0f, "AW none winds up as documented");

    /* --- integral hard limits --- */
    cfg = base_cfg(); cfg.kp = 0; cfg.ki = 1; cfg.dt = 1;
    cfg.integral_min = -3; cfg.integral_max = 3;
    pid_init(&pid, &cfg);
    for (i = 0; i < 10; i++) pid_update(&pid, 100, 0, 0, &out);
    CHECK(NEAR(pid.integral, 3.0, 1e-4), "integral clamped to limit");

    /* --- deadband silences P and I, D still active --- */
    cfg = base_cfg(); cfg.kp = 10; cfg.ki = 10; cfg.dt = 0.1f;
    cfg.deadband = 0.5f;
    pid_init(&pid, &cfg);
    pid_update(&pid, 10, 9.8f, 0, &out);
    CHECK(NEAR(out, 0.0, 1e-4), "inside deadband output zero");
    pid_update(&pid, 10, 9.0f, 0, &out);
    CHECK(out > 0.0f, "outside deadband acts");

    /* --- slew rate limits output movement per second --- */
    cfg = base_cfg(); cfg.kp = 100; cfg.dt = 0.1f; cfg.slew_rate = 10;
    pid_init(&pid, &cfg);
    pid_update(&pid, 0, 0, 0, &out);     /* establish prev_output = 0 */
    pid_update(&pid, 100, 0, 0, &out);
    CHECK(NEAR(out, 1.0, 1e-4), "slew 10/s over 0.1s = 1");

    /* --- feedforward adds directly --- */
    cfg = base_cfg(); cfg.kp = 0; cfg.feedforward_gain = 2.0f;
    pid_init(&pid, &cfg);
    pid_update(&pid, 0, 0, 7, &out);
    CHECK(NEAR(out, 14.0, 1e-4), "feedforward gain");

    /* --- reverse action (cooling) --- */
    cfg = base_cfg(); cfg.kp = 2; cfg.direction = PID_REVERSE;
    pid_init(&pid, &cfg);
    pid_update(&pid, 20, 25, 0, &out);   /* too hot -> cool harder */
    CHECK(NEAR(out, 10.0, 1e-4), "reverse action sign");
    pid_update(&pid, 20, 15, 0, &out);
    CHECK(NEAR(out, -10.0, 1e-4), "reverse action below setpoint");

    /* --- manual mode with bumpless return to auto --- */
    cfg = base_cfg(); cfg.kp = 1; cfg.ki = 0.1f; cfg.dt = 0.1f;
    cfg.out_min = 0; cfg.out_max = 100;
    pid_init(&pid, &cfg);
    pid_set_mode(&pid, PID_MANUAL, 42.0f);
    pid_update(&pid, 50, 30, 0, &out);
    CHECK(NEAR(out, 42.0, 1e-4), "manual output held");
    pid_set_mode(&pid, PID_AUTO, 0);
    pid_update(&pid, 50, 30, 0, &out);
    CHECK(NEAR(out, 42.0, 0.5), "bumpless manual->auto transfer");

    /* --- retuning does not jump the output (integral kept) --- */
    cfg = base_cfg(); cfg.kp = 0; cfg.ki = 1; cfg.dt = 1;
    pid_init(&pid, &cfg);
    pid_update(&pid, 5, 0, 0, &out);
    CHECK(pid_set_tunings(&pid, 0, 2, 0) == PID_OK, "set tunings ok");
    CHECK(NEAR(pid.integral, 5.0, 1e-4), "integral preserved on retune");
    CHECK(pid_set_tunings(&pid, NAN, 0, 0) == PID_ERR_CONFIG,
          "NaN tuning rejected");

    /* --- reset clears state, keeps config --- */
    pid_reset(&pid);
    CHECK(NEAR(pid.integral, 0.0, 1e-6), "reset clears integral");
    pid_update(&pid, 5, 0, 0, &out);
    CHECK(NEAR(out, 10.0, 1e-4), "config kept after reset (ki=2)");

    /* --- two instances are fully independent (no globals) --- */
    cfg = base_cfg(); cfg.kp = 0; cfg.ki = 1; cfg.dt = 1;
    pid_init(&pid, &cfg); pid_init(&pid2, &cfg);
    pid_update(&pid, 10, 0, 0, &out);
    pid_update(&pid2, 1, 0, 0, &out);
    CHECK(NEAR(pid.integral, 10.0, 1e-4) && NEAR(pid2.integral, 1.0, 1e-4),
          "independent instances");

    /* --- closed loop: first-order plant reaches setpoint --- */
    {
        float pv = 20.0f;                 /* plant: tau=30s, gain 1.2 C/% */
        cfg = base_cfg(); cfg.kp = 3; cfg.ki = 0.08f; cfg.kd = 2;
        cfg.dt = 0.5f; cfg.out_min = 0; cfg.out_max = 100;
        cfg.deriv_tau = 1.0f;
        pid_init(&pid, &cfg);
        for (i = 0; i < 1200; i++) {
            pid_update(&pid, 60, pv, 0, &out);
            pv += (0.5f / 30.0f) * ((20.0f + 1.2f * out) - pv);
        }
        CHECK(NEAR(pv, 60.0, 0.5), "closed loop settles at setpoint");
    }

    /* --- relay autotuner on a simulated lag + dead-time plant --- */
    {
        pid_tune_config_t tc;
        pid_tuner_t tuner;
        pid_tune_status_t st = PID_TUNE_RUNNING;
        float pv = 20.0f, delay[20] = {0};
        int head = 0, steps = 0;
        memset(&tc, 0, sizeof(tc));
        tc.setpoint = 50; tc.bias = 25; tc.relay_amplitude = 15;
        tc.hysteresis = 0.2f; tc.dt = 0.5f;
        tc.out_min = 0; tc.out_max = 100;
        tc.direction = PID_DIRECT; tc.min_periods = 3; tc.max_samples = 4000;
        CHECK(pid_tuner_init(&tuner, &tc) == PID_TUNE_RUNNING,
              "tuner init");
        while (st == PID_TUNE_RUNNING && steps < 4000) {
            float u = 0, delayed;
            st = pid_tuner_update(&tuner, pv, &u);
            delayed = delay[head]; delay[head] = u;
            head = (head + 1) % 20;       /* 10 s dead time */
            pv += (0.5f / 30.0f) * ((20.0f + 1.2f * delayed) - pv);
            steps++;
        }
        CHECK(st == PID_TUNE_DONE, "autotune completes on lag plant");
        CHECK(tuner.ultimate_period > 20.0f &&
              tuner.ultimate_period < 200.0f, "Tu in plausible range");
        CHECK(tuner.ultimate_gain > 0.5f && tuner.ultimate_gain < 20.0f,
              "Ku in plausible range");
        CHECK(tuner.ziegler_nichols.kp > tuner.no_overshoot.kp,
              "ZN more aggressive than no-overshoot");
        CHECK(tuner.tyreus_luyben.ki < tuner.ziegler_nichols.ki,
              "TL gentler integral than ZN");
        printf("autotune: Ku=%.3f Tu=%.1fs a=%.2f ZN kp=%.3f ki=%.4f kd=%.3f\n",
               (double)tuner.ultimate_gain, (double)tuner.ultimate_period,
               (double)tuner.cycle_amplitude,
               (double)tuner.ziegler_nichols.kp,
               (double)tuner.ziegler_nichols.ki,
               (double)tuner.ziegler_nichols.kd);

        /* the ZN tuning from autotune actually controls the same plant */
        cfg = base_cfg();
        cfg.kp = tuner.no_overshoot.kp; cfg.ki = tuner.no_overshoot.ki;
        cfg.kd = tuner.no_overshoot.kd; cfg.dt = 0.5f;
        cfg.out_min = 0; cfg.out_max = 100; cfg.deriv_tau = 1.0f;
        pid_init(&pid, &cfg);
        pv = 20.0f; memset(delay, 0, sizeof(delay)); head = 0;
        for (i = 0; i < 2400; i++) {
            float delayed;
            pid_update(&pid, 50, pv, 0, &out);
            delayed = delay[head]; delay[head] = out;
            head = (head + 1) % 20;
            pv += (0.5f / 30.0f) * ((20.0f + 1.2f * delayed) - pv);
        }
        CHECK(NEAR(pv, 50.0, 1.0), "autotuned gains control the plant");
    }

    /* --- autotuner validation and timeout --- */
    {
        pid_tune_config_t tc;
        pid_tuner_t tuner;
        pid_tune_status_t st = PID_TUNE_RUNNING;
        memset(&tc, 0, sizeof(tc));
        tc.setpoint = 50; tc.bias = 95; tc.relay_amplitude = 15; /* over max */
        tc.dt = 0.5f; tc.out_min = 0; tc.out_max = 100;
        tc.min_periods = 3; tc.max_samples = 100;
        CHECK(pid_tuner_init(&tuner, &tc) == PID_TUNE_ERR_CONFIG,
              "relay beyond output limits rejected");
        tc.bias = 25; tc.min_periods = 1;
        CHECK(pid_tuner_init(&tuner, &tc) == PID_TUNE_ERR_CONFIG,
              "min_periods < 2 rejected");
        tc.min_periods = 3; tc.max_samples = 50;
        pid_tuner_init(&tuner, &tc);
        for (i = 0; i < 60 && st == PID_TUNE_RUNNING; i++) {
            float u;
            st = pid_tuner_update(&tuner, 10.0f, &u); /* pv never crosses */
        }
        CHECK(st == PID_TUNE_TIMEOUT, "no limit cycle -> timeout");
        CHECK(pid_tuner_update(&tuner, NAN, &out) == PID_TUNE_ERR_INPUT,
              "tuner NaN measurement");
    }

    printf("%d checks, %d failures\n", checks, failures);
    return failures ? 1 : 0;
}
