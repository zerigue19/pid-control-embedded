# pid-control-embedded

A portable discrete **PID controller with relay-feedback autotuning** in pure
C99, for STM32, ESP32, Arduino-class boards and host tools. No dynamic
allocation, no globals, no vendor SDK: each loop is a caller-owned `pid_t`,
so a heater loop, a motor loop and a level loop run side by side without
interfering.

By **Zeraig Amine**. MIT license.

## Why this one

Most embedded PID snippets are a five-line formula that winds up the first
time the actuator saturates, kicks on every setpoint change, and leaves
tuning to trial and error. This library implements the parts that matter on
real hardware:

- **Parallel form with physical units** — `Ki` is per second and `Kd` is in
  seconds, independent of the sample period. Changing the loop rate does
  not silently change the tuning.
- **Three anti-windup strategies** — none, conditional integration
  (clamping, keeping exactly enough integral to sit on the limit), and
  back-calculation with a tracking time constant `Tt`.
- **Derivative on measurement** with a first-order filter
  (`Kd·s/(τs+1)`), so setpoint steps never kick the output and sensor noise
  is damped. Setpoint weights `b` and `c` are configurable.
- **Bumpless manual/auto transfer** — in manual mode the integral tracks
  the manual output, so returning to auto continues from the same output.
  Retuning gains mid-run also keeps the integral, so no bump.
- **Output slew-rate limiting, deadband, integral hard limits, feedforward
  input, direct/reverse action** (heating vs cooling).
- **Relay autotuning (Åström–Hägglund)** — drives the plant with a relay
  around a bias output, measures the limit cycle (first cycle discarded,
  hysteresis against noise chatter), and reports ultimate gain `Ku`,
  ultimate period `Tu`, plus three ready tunings: Ziegler–Nichols,
  Tyreus–Luyben and no-overshoot.
- **Strict validation** — bad configs and non-finite inputs return error
  codes and never touch the output. `float` by default for MCUs without a
  double FPU; define `PID_USE_DOUBLE` for double precision.

## Build and test

```sh
make test      # 52 host checks, gcc -Wall -Wextra -Werror + ASan/UBSan
make example   # autotune a simulated heater, then run the closed loop
```

Or with CMake: `cmake -S . -B build && cmake --build build && ctest --test-dir build`.

Real output of `make example` (simulated plant: first-order lag τ=30 s,
gain 1.2 °C/%, 10 s dead time — like a small oven):

```text
relay autotune: Ku=3.522  Tu=37.0 s  cycle amplitude=5.42 C
  ziegler-nichols kp=2.113 ki=0.1142 kd=9.775
  tyreus-luyben   kp=1.601 ki=0.0197 kd=9.403
  no-overshoot    kp=0.704 ki=0.0381 kd=8.689

closed loop, setpoint 50 C:
  t=    0 s  pv= 20.00 C  output= 48.3 %
  t=   60 s  pv= 45.25 C  output= 23.2 %
  t=  120 s  pv= 47.49 C  output= 23.6 %
  t=  180 s  pv= 48.59 C  output= 24.2 %
  t=  300 s  pv= 49.55 C  output= 24.8 %
  t=  540 s  pv= 49.96 C  output= 25.0 %
  final pv=49.97 C  peak=49.97 C  overshoot=-0.03 C
```

The Tyreus–Luyben tuning is used for the closed loop: on a lag-plus-dead-time
plant it settles with no overshoot, where Ziegler–Nichols would ring.

## Quick start

```c
#include "pid.h"

pid_config_t cfg;
pid_config_defaults(&cfg);
cfg.kp = 1.6f; cfg.ki = 0.02f; cfg.kd = 9.4f;
cfg.dt = 0.5f;                 /* call pid_update every 500 ms */
cfg.out_min = 0.0f; cfg.out_max = 100.0f;   /* heater PWM percent */
cfg.deriv_tau = 1.0f;          /* derivative filter, seconds */

pid_t pid;
if (pid_init(&pid, &cfg) != PID_OK) { /* bad config */ }

/* in your periodic task: */
float output;
if (pid_update(&pid, setpoint_c, measured_c, 0.0f, &output) == PID_OK)
    heater_pwm_set(output);
```

Autotuning a real plant (run once at commissioning, near the working
setpoint, with the process in a safe state):

```c
pid_tune_config_t tc = {0};
tc.setpoint = 50.0f; tc.bias = 25.0f; tc.relay_amplitude = 15.0f;
tc.hysteresis = 0.2f; tc.dt = 0.5f;
tc.out_min = 0.0f; tc.out_max = 100.0f;
tc.min_periods = 3; tc.max_samples = 4000;

pid_tuner_t tuner;
pid_tuner_init(&tuner, &tc);
pid_tune_status_t st = PID_TUNE_RUNNING;
while (st == PID_TUNE_RUNNING) {
    float u;
    st = pid_tuner_update(&tuner, read_temperature(), &u);
    heater_pwm_set(u);
    wait_one_sample_period();
}
if (st == PID_TUNE_DONE) {
    cfg.kp = tuner.tyreus_luyben.kp;
    cfg.ki = tuner.tyreus_luyben.ki;
    cfg.kd = tuner.tyreus_luyben.kd;
}
```

## Board integration (documentation, not a hardware test)

The core is hardware-free; the board layer owns sensing, timing and the
actuator. Typical wiring:

- **STM32 (HAL):** call `pid_update` from a timer interrupt or an RTOS task
  every `dt`; read the sensor over I2C/SPI/ADC; write the output to a PWM
  channel (`__HAL_TIM_SET_COMPARE`) or a DAC.
- **ESP32 (ESP-IDF):** a FreeRTOS task with `vTaskDelayUntil` at period
  `dt`; output to LEDC PWM or MCPWM for motors/heaters.
- **Arduino:** copy `include/pid.h` and `src/pid.c` into the sketch folder
  (rename `pid.c` to `pid.cpp` is not needed — it compiles as C), call from
  `loop()` gated by `millis()`, output with `analogWrite`.

## API summary

| Function | Purpose |
|---|---|
| `pid_config_defaults` | Safe defaults (Kp=1, dt=0.1 s, 0..100, clamping AW) |
| `pid_init` / `pid_reset` | Validate + initialise / clear state, keep config |
| `pid_update` | One control step (setpoint, measurement, feedforward) |
| `pid_set_tunings` | Change gains bumplessly |
| `pid_set_mode` | Manual/auto with integral tracking |
| `pid_tuner_init` / `pid_tuner_update` | Relay autotuning state machine |

`pid.term_p / term_i / term_d / term_ff` expose the last term values for
logging and tuning displays.

## Limits, stated plainly

- **Host-tested only.** The 52 checks run on a PC against simulated plants
  (first-order lag, dead time). No STM32/ESP32/Arduino hardware was tested;
  the board notes above are integration documentation.
- The controller assumes a **fixed sample period** `dt`. Jitter in the call
  timing appears directly in the integral and derivative terms.
- Relay autotuning assumes the plant actually limit-cycles around the
  setpoint and that swinging the output by ±`relay_amplitude` is safe for
  the process. It reports `PID_TUNE_TIMEOUT` instead of guessing when no
  stable cycle appears. Autotuned gains are a starting point, not a
  guarantee — verify on the real plant, starting with Tyreus–Luyben.
- No cascade, ratio, or gain-scheduling logic; compose those from multiple
  `pid_t` instances in your application.
- CI (`.github/workflows/ci.yml`) builds with gcc (sanitizers) and clang
  and runs the tests plus the example.

## License

MIT — see [LICENSE](LICENSE). Developer: **Zeraig Amine**.
