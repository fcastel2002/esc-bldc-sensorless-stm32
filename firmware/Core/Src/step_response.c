/*
 * step_response.c
 *
 * Open-loop duty step test. The main loop (step_response_process) drives the
 * operating point and latches u0/u1; the 2 ms control ISR (step_response_isr_tick)
 * applies the held duty, switches u0 -> u1 at the step sample and records the
 * speed. ISR-shared state: isr_active, isr_pwm, isr_u1, sample_count, samples[].
 */

#include "step_response.h"

#include "hard_config.h"
#include "motor_control.h"
#include "power_monitor.h"
#include "speed_sensor.h"
#include "startup.h"
#include "state_machine.h"

#include <string.h>

#pragma GCC optimize("Os")

typedef struct {
  uint32_t n;
  uint32_t sum_mv;
  int64_t  sum_ua;
} PowerAccumulator;

static uint16_t samples[STEP_RESPONSE_CAPACITY];
static volatile uint16_t sample_count = 0U;

static volatile bool     isr_active = false;
static volatile uint16_t isr_pwm = 0U;
static volatile uint16_t isr_u1 = 0U;
static volatile uint8_t  isr_div_count = 0U;

static StepResponseConfig cfg;
static uint8_t  state = STEP_RESPONSE_STATE_IDLE;
static uint8_t  abort_reason = STEP_RESPONSE_ABORT_NONE;
static uint32_t start_tick = 0U;
static uint32_t phase_tick = 0U;
static uint32_t elapsed_ms = 0U;
static uint16_t restart_snapshot = 0U;
static uint16_t u0_e4 = 0U;
static uint16_t u1_e4 = 0U;
static uint32_t last_power_tick = 0U;
static PowerAccumulator power_before;
static PowerAccumulator power_after;

static uint16_t counts_to_e4(uint32_t counts, uint32_t arr)
{
  if (arr == 0U) return 0U;
  uint32_t e4 = (counts * 10000U + arr / 2U) / arr;
  return e4 > 10000U ? 10000U : (uint16_t)e4;
}

static void accumulate(PowerAccumulator* acc, const PowerMonitorSnapshot* power)
{
  acc->n++;
  acc->sum_mv += power->bus_mv;
  acc->sum_ua += power->current_ua;
}

static void mean(const PowerAccumulator* acc, uint16_t* mv, int16_t* ma_x10)
{
  if (acc->n == 0U) {
    *mv = 0U;
    *ma_x10 = 0;
    return;
  }
  *mv = (uint16_t)(acc->sum_mv / acc->n);
  int64_t ma_x10_mean = acc->sum_ua / (int64_t)acc->n / 100;
  *ma_x10 = ma_x10_mean > INT16_MAX ? INT16_MAX
          : ma_x10_mean < INT16_MIN ? INT16_MIN : (int16_t)ma_x10_mean;
}

static void track_power(void)
{
  PowerMonitorSnapshot power;
  power_monitor_get_snapshot(&power);
  if ((power.flags & POWER_FLAG_VALID) == 0U || power.sample_tick == last_power_tick) return;
  last_power_tick = power.sample_tick;

  if (state == STEP_RESPONSE_STATE_SETTLING) {
    /* Keep only the last few readings of the settle phase as the "before" level. */
    if (power_before.n >= 16U) memset(&power_before, 0, sizeof(power_before));
    accumulate(&power_before, &power);
  } else if (state == STEP_RESPONSE_STATE_CAPTURING) {
    uint16_t index = sample_count;
    if (index < cfg.pre_samples) {
      accumulate(&power_before, &power);
    } else if (index >= (STEP_RESPONSE_CAPACITY * 3U) / 4U) {
      accumulate(&power_after, &power);
    }
  }
}

/* Hand the loop back to the PI with the integral seeded from the held duty. */
static void release_open_loop(void)
{
  if (!isr_active) return;
  motor_control_prepare_closed_loop();
  isr_active = false;
}

static void finish(StepResponseAbortReason reason)
{
  release_open_loop();
  abort_reason = reason;
  state = reason == STEP_RESPONSE_ABORT_NONE ? STEP_RESPONSE_STATE_DONE
                                             : STEP_RESPONSE_STATE_ABORTED;
  elapsed_ms = HAL_GetTick() - start_tick;

  bool stop = reason == STEP_RESPONSE_ABORT_MOTOR_LOST ||
              reason == STEP_RESPONSE_ABORT_STARTUP_TIMEOUT ||
              (reason == STEP_RESPONSE_ABORT_NONE &&
               (cfg.options & STEP_RESPONSE_OPT_STOP_AT_END) != 0U);
  if (stop && app_state != IDLE) {
    stop_motor(0);
  }
}

static void begin_capture(void)
{
  uint32_t arr = TIM1->ARR;
  uint16_t u0 = bldc_get_pwm();
  int32_t delta = ((int32_t)cfg.delta_e4 * (int32_t)arr) / 10000;
  int32_t minimum = (int32_t)((STEP_RESPONSE_MIN_DUTY_E4 * arr) / 10000U);
  int32_t u1 = (int32_t)u0 + delta;
  if (u1 < minimum) u1 = minimum;
  if (u1 > (int32_t)arr) u1 = (int32_t)arr;

  u0_e4 = counts_to_e4(u0, arr);
  u1_e4 = counts_to_e4((uint32_t)u1, arr);
  memset(&power_after, 0, sizeof(power_after));
  if (cfg.pre_samples != 0U) memset(&power_before, 0, sizeof(power_before));

  sample_count = 0U;
  isr_div_count = 0U;
  isr_u1 = (uint16_t)u1;
  isr_pwm = cfg.pre_samples == 0U ? (uint16_t)u1 : u0;
  isr_active = true;
  state = STEP_RESPONSE_STATE_CAPTURING;
}

bool step_response_is_active(void)
{
  return state >= STEP_RESPONSE_STATE_STARTING && state <= STEP_RESPONSE_STATE_CAPTURING;
}

StepResponseStartResult step_response_start(const StepResponseConfig* config)
{
  if (config == NULL) return STEP_RESPONSE_START_UNKNOWN_PARAM;
  if (config->target_rpm < get_min_speed()) return STEP_RESPONSE_START_UNDERLIMIT;
  if (config->target_rpm > get_max_speed()) return STEP_RESPONSE_START_OVERLIMIT;
  int32_t magnitude = config->delta_e4 < 0 ? -(int32_t)config->delta_e4 : config->delta_e4;
  if (magnitude < (int32_t)STEP_RESPONSE_MIN_DELTA_E4 || config->sample_div == 0U) {
    return STEP_RESPONSE_START_UNDERLIMIT;
  }
  if (magnitude > (int32_t)STEP_RESPONSE_MAX_DELTA_E4 ||
      config->sample_div > STEP_RESPONSE_MAX_SAMPLE_DIV ||
      config->pre_samples > STEP_RESPONSE_MAX_PRE_SAMPLES ||
      config->settle_ms > STEP_RESPONSE_MAX_SETTLE_MS) {
    return STEP_RESPONSE_START_OVERLIMIT;
  }
  if (step_response_is_active() || (app_state != IDLE && app_state != CLOSEDLOOP)) {
    return STEP_RESPONSE_START_INVALID_STATE;
  }

  cfg = *config;
  cfg.options &= STEP_RESPONSE_OPT_STOP_AT_END;
  sample_count = 0U;
  u0_e4 = 0U;
  u1_e4 = 0U;
  abort_reason = STEP_RESPONSE_ABORT_NONE;
  memset(&power_before, 0, sizeof(power_before));
  memset(&power_after, 0, sizeof(power_after));
  start_tick = HAL_GetTick();
  phase_tick = start_tick;
  elapsed_ms = 0U;
  speed_setpoint_rpm = cfg.target_rpm;

  if (app_state == IDLE) {
    foc_startup();
    state = STEP_RESPONSE_STATE_STARTING;
  } else {
    restart_snapshot = motor_restart_count;
    state = STEP_RESPONSE_STATE_MOVING;
  }
  return STEP_RESPONSE_START_OK;
}

void step_response_abort(StepResponseAbortReason reason)
{
  if (step_response_is_active()) {
    finish(reason);
  }
}

void step_response_process(void)
{
  if (!step_response_is_active()) return;

  uint32_t now = HAL_GetTick();
  if (state >= STEP_RESPONSE_STATE_MOVING &&
      (app_state != CLOSEDLOOP || motor_restart_count != restart_snapshot)) {
    isr_active = false; /* The state machine already took the motor over. */
    finish(STEP_RESPONSE_ABORT_MOTOR_LOST);
    return;
  }
  track_power();

  switch (state) {
  case STEP_RESPONSE_STATE_STARTING:
    if (app_state == CLOSEDLOOP) {
      restart_snapshot = motor_restart_count;
      state = STEP_RESPONSE_STATE_MOVING;
    } else if ((uint32_t)(now - phase_tick) > STEP_RESPONSE_STARTUP_TIMEOUT_MS) {
      finish(STEP_RESPONSE_ABORT_STARTUP_TIMEOUT);
    }
    break;

  case STEP_RESPONSE_STATE_MOVING:
    if (motor_control_reference_at_target()) {
      phase_tick = now;
      memset(&power_before, 0, sizeof(power_before));
      state = STEP_RESPONSE_STATE_SETTLING;
    }
    break;

  case STEP_RESPONSE_STATE_SETTLING:
    if ((uint32_t)(now - phase_tick) >= cfg.settle_ms) begin_capture();
    break;

  case STEP_RESPONSE_STATE_CAPTURING:
    if (sample_count >= STEP_RESPONSE_CAPACITY) finish(STEP_RESPONSE_ABORT_NONE);
    break;

  default:
    break;
  }
}

bool step_response_isr_tick(uint16_t* pwm)
{
  if (!isr_active) return false;

  uint16_t index = sample_count;
  if (index < STEP_RESPONSE_CAPACITY && ++isr_div_count >= cfg.sample_div) {
    isr_div_count = 0U;
    samples[index] = speed_sensor_get_speed_rpm();
    index++;
    sample_count = index;
    if (index == cfg.pre_samples) isr_pwm = isr_u1;
  }
  *pwm = isr_pwm;
  return true;
}

void step_response_get_status(StepResponseStatus* status)
{
  if (status == NULL) return;
  status->state = state;
  status->abort_reason = abort_reason;
  status->config = cfg;
  status->sample_count = sample_count;
  status->u0_e4 = u0_e4;
  status->u1_e4 = u1_e4;
  mean(&power_before, &status->bus_mv_before, &status->bus_ma_x10_before);
  mean(&power_after, &status->bus_mv_after, &status->bus_ma_x10_after);
  status->elapsed_ms = step_response_is_active() ? HAL_GetTick() - start_tick : elapsed_ms;
}

bool step_response_get_sample(uint16_t index, uint16_t* rpm)
{
  if (rpm == NULL || index >= sample_count || step_response_is_active()) return false;
  *rpm = samples[index];
  return true;
}
