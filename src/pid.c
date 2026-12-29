/* pid.c - see pid.h. Developer: Zeraig Amine. MIT license. */
#include "pid.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define PID_PI ((pid_real_t)3.14159265358979323846)

static int finite_r(pid_real_t x) { return isfinite((double)x); }

static pid_real_t clamp_r(pid_real_t x, pid_real_t lo, pid_real_t hi)
{
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

const char *pid_version(void) { return "1.0.0"; }

void pid_config_defaults(pid_config_t *cfg)
{
    if (cfg == NULL) return;
    memset(cfg, 0, sizeof(*cfg));
    cfg->kp = (pid_real_t)1.0;
    cfg->ki = (pid_real_t)0.0;
    cfg->kd = (pid_real_t)0.0;
    cfg->dt = (pid_real_t)0.1;
    cfg->out_min = (pid_real_t)0.0;
    cfg->out_max = (pid_real_t)100.0;
    cfg->deriv_tau = (pid_real_t)0.0;
    cfg->setpoint_weight_b = (pid_real_t)1.0;
    cfg->setpoint_weight_c = (pid_real_t)0.0;
    cfg->anti_windup = PID_AW_CLAMPING;
    cfg->tracking_time = (pid_real_t)0.0;
    cfg->integral_min = (pid_real_t)0.0;
    cfg->integral_max = (pid_real_t)0.0;
    cfg->deadband = (pid_real_t)0.0;
    cfg->slew_rate = (pid_real_t)0.0;
    cfg->feedforward_gain = (pid_real_t)0.0;
    cfg->direction = PID_DIRECT;
}

static pid_status_t validate_config(const pid_config_t *cfg)
{
    if (!finite_r(cfg->kp) || !finite_r(cfg->ki) || !finite_r(cfg->kd) ||
        !finite_r(cfg->dt) || !finite_r(cfg->out_min) ||
        !finite_r(cfg->out_max) || !finite_r(cfg->deriv_tau) ||
        !finite_r(cfg->setpoint_weight_b) ||
        !finite_r(cfg->setpoint_weight_c) ||
        !finite_r(cfg->tracking_time) || !finite_r(cfg->integral_min) ||
        !finite_r(cfg->integral_max) || !finite_r(cfg->deadband) ||
        !finite_r(cfg->slew_rate) || !finite_r(cfg->feedforward_gain))
        return PID_ERR_CONFIG;
    if (cfg->dt <= (pid_real_t)0.0) return PID_ERR_CONFIG;
    if (cfg->out_min >= cfg->out_max) return PID_ERR_CONFIG;
    if (cfg->deriv_tau < (pid_real_t)0.0) return PID_ERR_CONFIG;
    if (cfg->setpoint_weight_b < (pid_real_t)0.0 ||
        cfg->setpoint_weight_b > (pid_real_t)1.0)
        return PID_ERR_CONFIG;
    if (cfg->setpoint_weight_c < (pid_real_t)0.0 ||
        cfg->setpoint_weight_c > (pid_real_t)1.0)
        return PID_ERR_CONFIG;
    if (cfg->deadband < (pid_real_t)0.0) return PID_ERR_CONFIG;
    if (cfg->slew_rate < (pid_real_t)0.0) return PID_ERR_CONFIG;
    if (cfg->anti_windup != PID_AW_NONE &&
        cfg->anti_windup != PID_AW_CLAMPING &&
        cfg->anti_windup != PID_AW_BACK_CALC)
        return PID_ERR_CONFIG;
    if (cfg->anti_windup == PID_AW_BACK_CALC &&
        cfg->tracking_time <= (pid_real_t)0.0)
        return PID_ERR_CONFIG;
    /* Integral limits are enabled only when they form a real interval;
     * 0/0 means disabled. A half-set pair is a configuration mistake. */
    if ((cfg->integral_min != (pid_real_t)0.0 ||
         cfg->integral_max != (pid_real_t)0.0) &&
        cfg->integral_min >= cfg->integral_max)
        return PID_ERR_CONFIG;
    if (cfg->direction != PID_DIRECT && cfg->direction != PID_REVERSE)
        return PID_ERR_CONFIG;
    return PID_OK;
}

pid_status_t pid_init(pid_t *pid, const pid_config_t *cfg)
{
    pid_status_t st;
    if (pid == NULL || cfg == NULL) return PID_ERR_NULL;
    st = validate_config(cfg);
    if (st != PID_OK) return st;
    memset(pid, 0, sizeof(*pid));
    pid->cfg = *cfg;
    pid->mode = PID_AUTO;
    pid->initialized = 1;
    return PID_OK;
}

pid_status_t pid_reset(pid_t *pid)
{
    if (pid == NULL) return PID_ERR_NULL;
    if (!pid->initialized) return PID_ERR_NOT_INIT;
    pid->integral = (pid_real_t)0.0;
    pid->prev_deriv_input = (pid_real_t)0.0;
    pid->deriv_filtered = (pid_real_t)0.0;
    pid->prev_output = (pid_real_t)0.0;
    pid->term_p = pid->term_i = pid->term_d = pid->term_ff = (pid_real_t)0.0;
    pid->last_error = (pid_real_t)0.0;
    pid->has_prev = 0;
    return PID_OK;
}

pid_status_t pid_set_tunings(pid_t *pid, pid_real_t kp, pid_real_t ki,
                             pid_real_t kd)
{
    if (pid == NULL) return PID_ERR_NULL;
    if (!pid->initialized) return PID_ERR_NOT_INIT;
    if (!finite_r(kp) || !finite_r(ki) || !finite_r(kd))
        return PID_ERR_CONFIG;
    pid->cfg.kp = kp;
    pid->cfg.ki = ki;
    pid->cfg.kd = kd;
    return PID_OK;
}

pid_status_t pid_set_mode(pid_t *pid, pid_mode_t mode,
                          pid_real_t manual_output)
{
    if (pid == NULL) return PID_ERR_NULL;
    if (!pid->initialized) return PID_ERR_NOT_INIT;
    if (mode != PID_AUTO && mode != PID_MANUAL) return PID_ERR_CONFIG;
    if (!finite_r(manual_output)) return PID_ERR_CONFIG;
    pid->mode = mode;
    pid->manual_output = manual_output;
    return PID_OK;
}

pid_status_t pid_update(pid_t *pid, pid_real_t setpoint,
                        pid_real_t measurement, pid_real_t feedforward,
                        pid_real_t *output)
{
    const pid_config_t *c;
    pid_real_t sign, error, error_eff, deriv_input, raw_deriv;
    pid_real_t p, d, ff, integral_new, u_unsat, u;

    if (pid == NULL || output == NULL) return PID_ERR_NULL;
    if (!pid->initialized) return PID_ERR_NOT_INIT;
    if (!finite_r(setpoint) || !finite_r(measurement) ||
        !finite_r(feedforward))
        return PID_ERR_INPUT;
    c = &pid->cfg;
    sign = (c->direction == PID_REVERSE) ? (pid_real_t)-1.0 : (pid_real_t)1.0;

    error = sign * (setpoint - measurement);
    error_eff = error;
    if (error_eff <= c->deadband && error_eff >= -c->deadband)
        error_eff = (pid_real_t)0.0;

    /* Proportional with setpoint weighting: b=1 is classic error action,
     * b=0 puts P on the measurement only, removing setpoint kick. Inside
     * the deadband the P term is silenced with the integral. */
    if (error_eff == (pid_real_t)0.0 && c->deadband > (pid_real_t)0.0) {
        p = (pid_real_t)0.0;
    } else {
        p = c->kp * sign * (c->setpoint_weight_b * setpoint - measurement);
    }

    /* Derivative on (weighted) measurement, first-order filtered:
     * D(s) = Kd * s / (tau*s + 1). No kick on the first sample. */
    deriv_input = sign * (c->setpoint_weight_c * setpoint - measurement);
    if (!pid->has_prev) {
        pid->prev_deriv_input = deriv_input;
        pid->deriv_filtered = (pid_real_t)0.0;
        raw_deriv = (pid_real_t)0.0;
    } else {
        raw_deriv = (deriv_input - pid->prev_deriv_input) / c->dt;
        if (c->deriv_tau > (pid_real_t)0.0) {
            pid_real_t alpha = c->dt / (c->deriv_tau + c->dt);
            pid->deriv_filtered += alpha * (raw_deriv - pid->deriv_filtered);
        } else {
            pid->deriv_filtered = raw_deriv;
        }
    }
    pid->prev_deriv_input = deriv_input;
    d = c->kd * pid->deriv_filtered;
    ff = c->feedforward_gain * feedforward;

    if (pid->mode == PID_MANUAL) {
        u = clamp_r(pid->manual_output, c->out_min, c->out_max);
        if (c->slew_rate > (pid_real_t)0.0 && pid->has_prev) {
            pid_real_t step = c->slew_rate * c->dt;
            u = clamp_r(u, pid->prev_output - step, pid->prev_output + step);
            u = clamp_r(u, c->out_min, c->out_max);
        }
        /* Track the integral so AUTO resumes from exactly this output. */
        pid->integral = u - p - d - ff;
        if (c->integral_min != (pid_real_t)0.0 ||
            c->integral_max != (pid_real_t)0.0)
            pid->integral = clamp_r(pid->integral, c->integral_min,
                                    c->integral_max);
        pid->term_p = p;
        pid->term_i = pid->integral;
        pid->term_d = d;
        pid->term_ff = ff;
        pid->last_error = error;
        pid->prev_output = u;
        pid->has_prev = 1;
        *output = u;
        return PID_OK;
    }

    integral_new = pid->integral + c->ki * error_eff * c->dt;
    if (c->integral_min != (pid_real_t)0.0 ||
        c->integral_max != (pid_real_t)0.0)
        integral_new = clamp_r(integral_new, c->integral_min,
                               c->integral_max);

    u_unsat = p + integral_new + d + ff;
    u = clamp_r(u_unsat, c->out_min, c->out_max);

    /* Anti-windup decides what the integral keeps after saturation. */
    if (u != u_unsat) {
        if (c->anti_windup == PID_AW_CLAMPING) {
            /* Freeze integration only when the error pushes deeper into
             * saturation; integrating back out is always allowed. */
            int pushing_deeper =
                (u_unsat > c->out_max && error_eff > (pid_real_t)0.0) ||
                (u_unsat < c->out_min && error_eff < (pid_real_t)0.0);
            if (pushing_deeper) {
                /* Keep only as much integral as puts the output exactly
                 * on the limit: freezing at the old value would leave
                 * the output short of the limit forever when one
                 * integral step overshoots it. */
                pid_real_t at_limit = u - p - d - ff;
                if (u_unsat > c->out_max)
                    integral_new = at_limit < pid->integral ? pid->integral
                                                            : at_limit;
                else
                    integral_new = at_limit > pid->integral ? pid->integral
                                                            : at_limit;
                u_unsat = p + integral_new + d + ff;
                u = clamp_r(u_unsat, c->out_min, c->out_max);
            }
        } else if (c->anti_windup == PID_AW_BACK_CALC) {
            integral_new += (c->dt / c->tracking_time) * (u - u_unsat);
            if (c->integral_min != (pid_real_t)0.0 ||
                c->integral_max != (pid_real_t)0.0)
                integral_new = clamp_r(integral_new, c->integral_min,
                                       c->integral_max);
        }
    }
    pid->integral = integral_new;

    /* Slew limiting last, so the actuator never sees a faster move than
     * configured even when saturation releases. */
    if (c->slew_rate > (pid_real_t)0.0 && pid->has_prev) {
        pid_real_t step = c->slew_rate * c->dt;
        u = clamp_r(u, pid->prev_output - step, pid->prev_output + step);
        u = clamp_r(u, c->out_min, c->out_max);
    }

    pid->term_p = p;
    pid->term_i = pid->integral;
    pid->term_d = d;
    pid->term_ff = ff;
    pid->last_error = error;
    pid->prev_output = u;
    pid->has_prev = 1;
    *output = u;
    return PID_OK;
}

/* ------------------------- relay autotuner ------------------------- */

pid_tune_status_t pid_tuner_init(pid_tuner_t *tuner,
                                 const pid_tune_config_t *cfg)
{
    if (tuner == NULL || cfg == NULL) return PID_TUNE_ERR_NULL;
    if (!finite_r(cfg->setpoint) || !finite_r(cfg->bias) ||
        !finite_r(cfg->relay_amplitude) || !finite_r(cfg->hysteresis) ||
        !finite_r(cfg->dt) || !finite_r(cfg->out_min) ||
        !finite_r(cfg->out_max))
        return PID_TUNE_ERR_CONFIG;
    if (cfg->dt <= (pid_real_t)0.0 || cfg->relay_amplitude <= (pid_real_t)0.0 ||
        cfg->hysteresis < (pid_real_t)0.0 || cfg->out_min >= cfg->out_max ||
        cfg->min_periods < 2u || cfg->max_samples == 0u)
        return PID_TUNE_ERR_CONFIG;
    if (cfg->bias - cfg->relay_amplitude < cfg->out_min ||
        cfg->bias + cfg->relay_amplitude > cfg->out_max)
        return PID_TUNE_ERR_CONFIG;
    if (cfg->direction != PID_DIRECT && cfg->direction != PID_REVERSE)
        return PID_TUNE_ERR_CONFIG;
    memset(tuner, 0, sizeof(*tuner));
    tuner->cfg = *cfg;
    tuner->status = PID_TUNE_RUNNING;
    tuner->output = cfg->bias + cfg->relay_amplitude;
    tuner->relay_high = 1;
    return PID_TUNE_RUNNING;
}

static void tuner_finish(pid_tuner_t *t)
{
    pid_real_t ku, tu;
    t->ultimate_period = t->period_sum / (pid_real_t)t->periods;
    t->cycle_amplitude = t->amplitude_sum / (pid_real_t)t->periods;
    tu = t->ultimate_period;
    if (t->cycle_amplitude <= (pid_real_t)0.0 || tu <= (pid_real_t)0.0) {
        t->status = PID_TUNE_TIMEOUT;
        return;
    }
    ku = (pid_real_t)4.0 * t->cfg.relay_amplitude /
         (PID_PI * t->cycle_amplitude);
    t->ultimate_gain = ku;

    /* Ziegler-Nichols ultimate-gain PID: Kp=0.6Ku, Ti=Tu/2, Td=Tu/8. */
    t->ziegler_nichols.kp = (pid_real_t)0.6 * ku;
    t->ziegler_nichols.ki = t->ziegler_nichols.kp / ((pid_real_t)0.5 * tu);
    t->ziegler_nichols.kd = t->ziegler_nichols.kp * (pid_real_t)0.125 * tu;

    /* Tyreus-Luyben PID: Kp=Ku/2.2, Ti=2.2Tu, Td=Tu/6.3. */
    t->tyreus_luyben.kp = ku / (pid_real_t)2.2;
    t->tyreus_luyben.ki = t->tyreus_luyben.kp / ((pid_real_t)2.2 * tu);
    t->tyreus_luyben.kd = t->tyreus_luyben.kp * tu / (pid_real_t)6.3;

    /* No-overshoot (Ziegler-Nichols variant): Kp=0.2Ku, Ti=Tu/2, Td=Tu/3. */
    t->no_overshoot.kp = (pid_real_t)0.2 * ku;
    t->no_overshoot.ki = t->no_overshoot.kp / ((pid_real_t)0.5 * tu);
    t->no_overshoot.kd = t->no_overshoot.kp * tu / (pid_real_t)3.0;

    t->status = PID_TUNE_DONE;
}

pid_tune_status_t pid_tuner_update(pid_tuner_t *tuner,
                                   pid_real_t measurement,
                                   pid_real_t *output)
{
    pid_real_t sign, error;
    int want_high;

    if (tuner == NULL || output == NULL) return PID_TUNE_ERR_NULL;
    if (!finite_r(measurement)) return PID_TUNE_ERR_INPUT;
    if (tuner->status != PID_TUNE_RUNNING) {
        *output = tuner->cfg.bias;
        return tuner->status;
    }

    if (!tuner->started) {
        tuner->started = 1;
        tuner->peak_max = measurement;
        tuner->peak_min = measurement;
    }
    if (measurement > tuner->peak_max) tuner->peak_max = measurement;
    if (measurement < tuner->peak_min) tuner->peak_min = measurement;

    sign = (tuner->cfg.direction == PID_REVERSE) ? (pid_real_t)-1.0
                                                 : (pid_real_t)1.0;
    error = sign * (tuner->cfg.setpoint - measurement);

    /* Relay with hysteresis: switch only outside the noise band, so sensor
     * noise near the setpoint cannot chatter the actuator. */
    want_high = tuner->relay_high;
    if (error > tuner->cfg.hysteresis) want_high = 1;
    else if (error < -tuner->cfg.hysteresis) want_high = 0;

    if (want_high != tuner->relay_high) {
        /* A rising switch (low -> high) closes one full limit cycle. The
         * first cycle is discarded: it still carries the start-up
         * transient and would bias Ku and Tu. */
        if (want_high && tuner->have_switch) {
            pid_real_t period = tuner->time - tuner->last_switch_time;
            pid_real_t amplitude =
                (tuner->peak_max - tuner->peak_min) * (pid_real_t)0.5;
            if (period > (pid_real_t)0.0 &&
                amplitude > (pid_real_t)0.0) {
                if (!tuner->first_cycle_done) {
                    tuner->first_cycle_done = 1;
                } else {
                    tuner->period_sum += period;
                    tuner->amplitude_sum += amplitude;
                    tuner->periods++;
                }
            }
            tuner->peak_max = measurement;
            tuner->peak_min = measurement;
        }
        if (want_high) {
            tuner->last_switch_time = tuner->time;
            tuner->have_switch = 1;
        }
        tuner->relay_high = want_high;
        tuner->output = tuner->cfg.bias +
                        (want_high ? tuner->cfg.relay_amplitude
                                   : -tuner->cfg.relay_amplitude);
    }

    tuner->time += tuner->cfg.dt;
    tuner->samples++;

    if (tuner->periods >= tuner->cfg.min_periods &&
        tuner->amplitude_sum > (pid_real_t)0.0) {
        tuner_finish(tuner);
        *output = tuner->cfg.bias;
        return tuner->status;
    }
    if (tuner->samples >= tuner->cfg.max_samples) {
        tuner->status = PID_TUNE_TIMEOUT;
        *output = tuner->cfg.bias;
        return tuner->status;
    }
    *output = tuner->output;
    return PID_TUNE_RUNNING;
}
