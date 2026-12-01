# 003 Step Response Identification Design

## Plant Model

Voltage-driven DC-motor approximation of six-step drive with duty $d$
(0..1) and bus voltage $V_{bus}$, line-to-line $R$ and $k_t$:

$$
J\dot\omega = k_t\,\frac{V_{bus}\,d - k_e\omega}{R} - B\,\omega
$$

Linearised around an operating point ($B$ includes $\partial T_{fluid}/\partial\omega$):

$$
K = \frac{k_t V_{bus}}{R\,B_{tot}}, \qquad \tau = \frac{J}{B_{tot}}, \qquad
B_{tot} = B + \frac{k_t k_e}{R}
$$

so

$$
J = \frac{\tau\,k_t V_{bus}}{R\,K}, \qquad B = \frac{k_t V_{bus}}{R\,K} - \frac{k_t k_e}{R}
$$

with $K$ in rad/s per unit duty. The damping terms cancel in $\tau/K$, so $J$
does not depend on knowing the fluid drag. Errors in $R$ and $k_t$ propagate
directly to $J$; the GUI states the convention (line-to-line).

## Firmware

- Main-loop state machine (`step_response_process`): `STARTING` (SPWM startup
  from `IDLE`, 15 s timeout) -> `MOVING` (slew-limited reference reaches the
  target) -> `SETTLING` (`settle_ms`) -> `CAPTURING` -> `DONE`/`ABORTED`.
- At the end of `SETTLING` the main loop latches `u0 = bldc_get_pwm()` and
  `u1 = clamp(u0 + delta * ARR / 10000, 5 % ARR, ARR)` and raises `isr_active`.
- `pi_control()` first calls `step_response_isr_tick()`. While `isr_active` it
  returns the held compare value and the PI is skipped. Every `sample_div` ticks
  the ISR stores `speed_sensor_get_speed_rpm()`; after sample `pre_samples - 1`
  it switches the held value to `u1`, so the step happens at an exact sample
  boundary. The hook runs before `speed_sensor_is_ready()` so the capture is not
  gated by sensor readiness.
- On completion or user abort the main loop calls
  `motor_control_prepare_closed_loop()` (integral seeded from the held duty,
  reference resynchronised) before clearing `isr_active`. When the state machine
  already took the motor over (`MOTOR_LOST`) the flag is just cleared.
- INA219 readings are averaged while holding `u0` (or over the last readings of
  the settle phase when `pre_samples = 0`) and over the last quarter of the
  capture, giving $V_{bus}$ for the $J$ formula and a check for bus sag.
- While active the same opcode whitelist as `LOAD_SWEEP` applies; this also
  makes the two experiments mutually exclusive and keeps `PWM_FREQ` from
  rescaling `TIM1` under the held compare value.
- RAM: 256 x `uint16` = 512 B. Flash: about +2.4 KB (Debug).

## GUI

- `StepResponseAnalysis.Fit()` minimises the squared error of
  $\omega_0 + \Delta\omega\,(1 - e^{-(t-\theta)/\tau})$. For fixed $(\theta,\tau)$
  the offset and amplitude are linear and solved in closed form; $\tau$ is
  searched on a 60-point log grid (period/4 .. 5 x capture span) and refined by
  golden section; $\theta$ on a grid of period/4 up to min(25 % span, 20
  periods), optionally disabled.
- `Tau63()` gives a model-free check from the 63.2 % crossing.
- `SuggestPi()`: $K_p = \tau/(K\,\tau_{cl})$, $K_i = 1/(K\,\tau_{cl})$ with $K$ in
  RPM per canonical count (ARR 2000), matching `rpm_pi_step`.

## Decisions

- Open loop instead of fitting a closed-loop response: the step input is known
  exactly and the controller does not have to be modelled.
- Speed only on the 2 ms grid; duty is known by construction ($u_0$, $u_1$) and
  bus V/I is averaged at the two plateaus instead of sampled (INA219 updates every
  20 ms).
- Step capped at 20 %: larger steps excite the quadratic fluid drag (the plant is
  no longer first order), risk stir-bar decoupling and can lose BEMF lock on a
  down step. 5-10 % is recommended.
- Stir-bar inertia: $J \approx mL^2/12 \approx 10^{-7}$ kg m$^2$ for a 2 g, 25 mm
  bar, about 100 times below the rotor and magnet carrier, i.e. inside the
  measurement noise. Tests with and without the bar mainly expose the change in
  drag ($B$), which is what matters for tuning.
