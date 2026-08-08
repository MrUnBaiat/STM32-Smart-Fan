# STM32 Smart Fan Controller

A temperature-controlled cooling system built on the **STM32G071RBTx**, with a
TFT dashboard, current-based stall detection, and a user-configurable target
temperature.

## What it does

A thermistor measures ambient temperature. A PID controller compares that
against a target the user sets with a joystick, and drives a DC fan through a
MOSFET at whatever duty cycle holds the target. An INA219 watches motor current
and cuts power if the rotor jams. An ILI9341 panel shows the measured and target
temperatures.

### Hardware
---
| Component | Pin | Peripheral |
| :--- | :--- | :--- |
| Fan PWM | PA8 | TIM1_CH1 |
| NTC thermistor | PA0 | ADC1_IN0 (rank 1) |
| Joystick axis | PA4 | ADC1_IN4 (rank 2) |
| Joystick button | PC3 | GPIO EXTI |
| LCD CS / DC / RST | PC11 / PC12 / PC10 | GPIO out |
| LCD SPI | PA2 / PA5 / PA6 | SPI1 |
| Current sensor | PA9 / PA10 | I2C1 |

## Control design

### The problem with the original approach

The first version picked one of three fixed duty cycles based on how far the
temperature was from target: 50 %, 75 %, or 100 %. That works, but it hunts —
the fan jumps between speeds as the temperature crosses a threshold, overshoots,
crosses back, and jumps again. There is no way to hold a target; only to
oscillate around it.

### Error convention

```
error = T_measured − T_setpoint
```

Positive error means too hot, which calls for more cooling. Output is fan duty
in percent, clamped to 0–100.

The important consequence: **the actuator is one-sided.** A fan removes heat but
cannot add it. If ambient sits above the setpoint, the loop saturates at 100 %
indefinitely — which is exactly the condition that destroys a naive integrator.

### Structure

A parallel-form PID with three deliberate departures from the textbook:

**1. Derivative acts on the measurement, not the error.** With `d/dt(error)`, a
setpoint change produces an instantaneous spike. Using `d/dt(T_measured)`
instead means nudging the joystick cannot kick the fan.

**2. The derivative is low-pass filtered.** A raw difference on a noisy 12-bit
thermistor reading is mostly noise amplification. Filter time constant is
`(Kd/Kp)/N` with `N = 5`.

**3. Anti-windup by conditional integration, not back-calculation.** The
integral only accumulates when doing so would not push the output deeper into a
limit it is already against, and is clamped to the output range regardless.

That third choice is worth explaining, because the textbook answer is wrong
here. Back-calculation rewinds the integrator so that `P + I + D` lands exactly
on the clamp — which assumes the *integrator* caused the saturation. On this
plant it usually doesn't: with `Kp = 15 %/°C`, a 10 °C deviation makes the
proportional term alone worth 150 % of the entire output range. Back-calculating
against that drives the integrator onto the **opposite** rail. Sitting 10 °C
below setpoint with the fan stopped would park the integrator at 100 %, and the
fan would slam to full speed the instant the room warmed back to target.

This was caught by the host simulation before it ever reached hardware.

### Actuator compensation

A 2-wire DC motor is not the ideal linear actuator a PID assumes:

- it will not turn at all below some minimum duty;
- the duty needed to **start** it from rest is well above the duty needed to
  **keep** it turning, because static friction exceeds kinetic friction;
- stepping the duty abruptly is audible and mechanically harsh.

Rather than contaminate the controller with these, `fan_driver.c` owns them: a
full-power break-away pulse on start, a two-threshold on/off hysteresis band, and
a slew limit on every change. The PID sees a clean 0–100 % actuator.

### PWM frequency

CubeMX generated `PSC = 63, ARR = 19999` against a 16 MHz timer clock — **12.5 Hz**.
Far too slow for a DC motor: the rotor visibly pulses, and it aliases the current
sensor, whose 532 µs conversion lands at random in either the ON or OFF phase of
an 80 ms period. That is why the original calibration table held current values
that *decreased* as speed increased.

`Fan_Init()` reprograms the timer to `PSC = 0, ARR = 639` → **25 kHz**: above
audibility, and short enough that one INA219 conversion spans about thirteen
periods and averages naturally.

This is done at run time rather than in the `.ioc` deliberately.

### Tuning

| Parameter | Value | Reasoning |
| :--- | :--- | :--- |
| `Kp` | 15 %/°C | 2 °C error → 30 % duty; ~6.7 °C → saturation |
| `Ki` | 0.25 %/(°C·s) | `Kp/Ti` with `Ti = 60 s` |
| `Kd` | 0 | Commissioned as PI; D supported but unused |
| `N` | 5 | Derivative filter coefficient |
| Deadband | 0.2 °C | Stops hunting on ADC quantisation noise |
| Sample time | 500 ms | Thermal constants are tens of seconds |
| Slew limit | 40 %/s | Full range in 2.5 s |

`Kd = 0` is intentional. On a slow thermal plant with a noisy sensor, derivative
action is usually more trouble than it is worth. The module supports it fully;
it should not be reached for until PI is tuned and a real overshoot problem has
been measured.

The deadband produces a steady-state offset of exactly 0.2 °C. That is the
trade: a fixed small offset in exchange for no hunting. Set
`APP_PID_DEADBAND_C` to 0 to remove it.

## ⚠️ Calibration constants are estimates, not measurements

The following constants in `Core/Inc/app_config.h` are **reasoned estimates based on typical
small DC fans and a simulated thermal plant**:

| Constant | Current value | How to obtain the real one |
| :--- | :--- | :--- |
| `APP_FAN_DUTY_MIN_RUN_PCT` | 22 % | Spin the fan at 100 %, step down in 5 % increments, note where it stalls. Add 5 %. |
| `APP_FAN_DUTY_STOP_PCT` | 16 % | Set below the above with a margin, to give hysteresis. |
| `APP_FAN_KICKSTART_MS` | 250 ms | From standstill, find the shortest full-power pulse that reliably starts the rotor. |
| `APP_CURRENT_SLOPE_MA_PER_PCT` | 1.6 | Measure current at 30 % and 100 % duty: `slope = (I₁₀₀ − I₃₀)/70` |
| `APP_CURRENT_OFFSET_MA` | 0.0 | `offset = I₃₀ − slope × 30` |
| `APP_CURRENT_INVERTED` | 1 | The shunt appears to be wired backwards (readings were negative). Verify, or swap the leads and set to 0. |

The PID gains in the table above are **starting points**, validated against a
simulated first-order thermal plant, not against this hardware. Expect to tune
them.

### No double-precision, and why it's checked

The Cortex-M0+ has no FPU. Single-precision operations are emulated cheaply, but
a single stray `double` literal pulls in a second and far larger emulation
library. The original `getTeperature()` called `pow()` three times — `pow()`
takes and returns `double`. It is now Horner's method in `float`:

```c
float t = C3;
t = t * x + C2;
t = t * x + C1;
t = t * x + C0;
```

Same mathematics, three multiplies and three adds, no soft-double library.
`arm-none-eabi-nm` on the final image confirms zero `__aeabi_d*` symbols.

---

## Architecture

```
Core/Inc, Core/Src
├── app_config.h      Every tuning constant in the project, in one file
├── app_main.c/h      Cooperative scheduler; the only header main.c includes
├── app_pid.c/h       Discrete PID. No HAL dependency — runs on a PC
├── adc_reader.c/h    Deterministic dual-channel acquisition, median filtered
├── temp_sensor.c/h   ADC counts → °C, with range validation and an IIR filter
├── fan_driver.c/h    PWM, kickstart, hysteresis, slew limiting
├── fan_monitor.c/h   INA219 supervision and stall detection
├── ui_input.c/h      Button debounce, mode switching, joystick auto-repeat
└── ui_display.c/h    ILI9341 rendering with per-digit dirty tracking
```

---

## Notes on the CubeMX project

The `.ioc` is unmodified from the original. Two settings it produces are
overridden at run time instead, both for the same reason — so the project file
and the code it generates never disagree:

- **TIM1 timing**, reprogrammed in `Fan_Init()` (see PWM frequency above).
- **EXTI2_3 interrupt priority**, lowered in `App_Init()`. CubeMX assigns both
  EXTI2_3 and SysTick priority 0. The Cortex-M0+ has no sub-priority field, so
  equal priority means neither preempts the other. SysTick has a single pending
  bit, so every tick elapsing during a long interrupt handler is lost rather than
  deferred — and `HAL_GetTick()` falls permanently behind. Since the scheduler
  and the PID's `dt` both derive from that counter, this matters.


## Credits & Acknowledgements
* **ILI9341 Driver:** Adapted from the work by [martnak](https://github.com/martnak/STM32-ILI9341).
* **INA219 Driver:** Authored by Piotr Smolen.