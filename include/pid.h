/*
 * pid.h - Portable discrete PID controller with relay autotuning.
 *
 * Pure C99, no dynamic allocation, no globals: every controller lives in a
 * caller-owned pid_t, so several independent loops can run side by side on
 * STM32, ESP32, Arduino-class boards or a host PC.
 *
 * Parallel form:  u = Kp*e + Ki*integral(e dt) + Kd*d/dt + Kff*feedforward
 * Ki is per second and Kd is in seconds; both are independent of the sample
 * period, so retuning the loop rate does not silently change the gains.
 *
 * Developer: Zeraig Amine
 * License: MIT (see LICENSE)
 */
#ifndef PID_H
#define PID_H

#ifdef __cplusplus
extern "C" {
#endif

/* Define PID_USE_DOUBLE before including to compute in double precision.
 * The default float keeps the code cheap on MCUs without a double FPU. */
#ifdef PID_USE_DOUBLE
typedef double pid_real_t;
#else
typedef float pid_real_t;
#endif

typedef enum {
    PID_OK = 0,
    PID_ERR_NULL,       /* NULL pointer argument                       */
    PID_ERR_CONFIG,     /* invalid configuration value                 */
    PID_ERR_NOT_INIT,   /* update called before a successful init      */
    PID_ERR_INPUT       /* non-finite setpoint / measurement / input   */
} pid_status_t;

/* Direct: output rises when the measurement is below the setpoint (heating,
 * filling, speeding up). Reverse: output rises when the measurement is
 * above the setpoint (cooling, draining). */
typedef enum { PID_DIRECT = 0, PID_REVERSE = 1 } pid_direction_t;

typedef enum {
    PID_AW_NONE = 0,        /* integral always accumulates (not advised) */
    PID_AW_CLAMPING,        /* stop integrating while saturated deeper   */
    PID_AW_BACK_CALC        /* pull the integral toward the saturated u  */
} pid_anti_windup_t;

typedef enum { PID_MANUAL = 0, PID_AUTO = 1 } pid_mode_t;

typedef struct {
    pid_real_t kp;              /* proportional gain                        */
    pid_real_t ki;              /* integral gain, per second                */
    pid_real_t kd;              /* derivative gain, seconds                 */
    pid_real_t dt;              /* sample period, seconds (> 0)             */
    pid_real_t out_min;         /* output saturation limits                 */
    pid_real_t out_max;
    pid_real_t deriv_tau;       /* derivative low-pass time constant, s;
                                   0 disables filtering                     */
    pid_real_t setpoint_weight_b; /* proportional setpoint weight, 0..1
                                     (1 = classic, 0 = P on measurement) */
    pid_real_t setpoint_weight_c; /* derivative setpoint weight, 0..1
                                     (0 = derivative on measurement)      */
    pid_anti_windup_t anti_windup;
    pid_real_t tracking_time;   /* back-calculation time constant Tt, s;
                                   required > 0 for PID_AW_BACK_CALC        */
    pid_real_t integral_min;    /* hard limits on the integral term itself;
                                   set both to 0 to disable                 */
    pid_real_t integral_max;
    pid_real_t deadband;        /* |error| <= deadband counts as zero for
                                   P and I (D still damps movement)         */
    pid_real_t slew_rate;       /* max output change per second; 0 = off    */
    pid_real_t feedforward_gain;/* multiplies the feedforward input         */
    pid_direction_t direction;
} pid_config_t;

typedef struct {
    pid_config_t cfg;
    pid_mode_t mode;
    pid_real_t integral;        /* integral term, in output units           */
    pid_real_t prev_deriv_input;
    pid_real_t deriv_filtered;  /* filtered derivative of the D input, /s   */
    pid_real_t prev_output;
    pid_real_t manual_output;
    /* Last computed terms, exposed for logging and tuning displays. */
    pid_real_t term_p;
    pid_real_t term_i;
    pid_real_t term_d;
    pid_real_t term_ff;
    pid_real_t last_error;
    int initialized;
    int has_prev;               /* prev_deriv_input / prev_output are valid */
} pid_t;

/* Fill cfg with safe defaults: Kp=1, Ki=Kd=0, dt=0.1 s, output 0..100,
 * derivative on measurement with tau=0, clamping anti-windup, direct. */
void pid_config_defaults(pid_config_t *cfg);

/* Validate cfg and initialise pid in AUTO mode with zero state. */
pid_status_t pid_init(pid_t *pid, const pid_config_t *cfg);

/* Zero the integral, derivative filter and output history. Keeps config
 * and mode. Call after a long stop so stale state cannot kick the plant. */
pid_status_t pid_reset(pid_t *pid);

/* Change gains without a bump: the integral term (output units) is kept,
 * so the output does not jump when Kp/Ki/Kd change. */
pid_status_t pid_set_tunings(pid_t *pid, pid_real_t kp, pid_real_t ki,
                             pid_real_t kd);

/* Switch AUTO/MANUAL. While in MANUAL, pid_update returns manual_output
 * (clamped and slew-limited) and continuously tracks the integral, so
 * switching back to AUTO is bumpless. */
pid_status_t pid_set_mode(pid_t *pid, pid_mode_t mode,
                          pid_real_t manual_output);

/* One control step. feedforward is an external disturbance estimate in
 * engineering units (pass 0 when unused). On error, *output is untouched. */
pid_status_t pid_update(pid_t *pid, pid_real_t setpoint,
                        pid_real_t measurement, pid_real_t feedforward,
                        pid_real_t *output);

/* ------------------------------------------------------------------ */
/* Relay-feedback autotuning (Astrom-Hagglund).                        */
/*                                                                     */
/* The tuner drives the plant with a relay around a bias output and    */
/* measures the resulting limit cycle: ultimate gain Ku = 4d/(pi*a)    */
/* and ultimate period Tu. From those it proposes three tunings.       */
/* The caller owns the loop timing and applies the returned output to  */
/* the actuator each sample; nothing here touches hardware.            */
/* ------------------------------------------------------------------ */

typedef enum {
    PID_TUNE_RUNNING = 0,
    PID_TUNE_DONE,
    PID_TUNE_TIMEOUT,       /* no stable limit cycle within the budget  */
    PID_TUNE_ERR_NULL,
    PID_TUNE_ERR_CONFIG,
    PID_TUNE_ERR_INPUT
} pid_tune_status_t;

typedef struct {
    pid_real_t setpoint;
    pid_real_t bias;            /* centre output the relay switches around */
    pid_real_t relay_amplitude; /* d: output = bias +/- d                  */
    pid_real_t hysteresis;      /* noise band around the setpoint          */
    pid_real_t dt;              /* sample period, seconds                  */
    pid_real_t out_min;
    pid_real_t out_max;
    pid_direction_t direction;
    unsigned min_periods;       /* full limit cycles to measure (>= 2)     */
    unsigned max_samples;       /* timeout budget in samples               */
} pid_tune_config_t;

typedef struct {
    pid_real_t kp, ki, kd;      /* parallel form, Ki per s, Kd in s        */
} pid_tuning_t;

typedef struct {
    pid_tune_config_t cfg;
    pid_real_t output;          /* current relay output                    */
    pid_real_t time;            /* elapsed seconds                         */
    pid_real_t last_switch_time;
    pid_real_t period_sum;
    pid_real_t amplitude_sum;
    pid_real_t peak_max;
    pid_real_t peak_min;
    unsigned periods;
    unsigned samples;
    int relay_high;             /* 1 when output = bias + d                */
    int started;
    int have_switch;
    int first_cycle_done;       /* start-up cycle measured and discarded   */
    pid_tune_status_t status;
    /* Results, valid when status == PID_TUNE_DONE. */
    pid_real_t ultimate_gain;   /* Ku                                      */
    pid_real_t ultimate_period; /* Tu, seconds                             */
    pid_real_t cycle_amplitude; /* a, measurement units                    */
    pid_tuning_t ziegler_nichols; /* classic, aggressive                   */
    pid_tuning_t tyreus_luyben;   /* conservative, for lag-dominant plants */
    pid_tuning_t no_overshoot;    /* gentle, minimal overshoot             */
} pid_tuner_t;

pid_tune_status_t pid_tuner_init(pid_tuner_t *tuner,
                                 const pid_tune_config_t *cfg);

/* Feed one measurement; *output receives the relay output to apply.
 * Returns PID_TUNE_RUNNING until enough cycles are measured. */
pid_tune_status_t pid_tuner_update(pid_tuner_t *tuner,
                                   pid_real_t measurement,
                                   pid_real_t *output);

const char *pid_version(void);

#ifdef __cplusplus
}
#endif
#endif /* PID_H */
