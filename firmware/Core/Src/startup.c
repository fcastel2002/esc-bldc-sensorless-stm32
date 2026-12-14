/*
 * startup.c
 *
 *  Created on: Jan 10, 2025
 *      Author: francisco
 */

#include "startup.h"

#include "bldc_driver.h"
#include "hard_config.h"

#define Q15_MAX 32760U
#define SINE_TIMER_PSC 35U
#define SINE_PHASE_STEP 3U

volatile uint16_t zero_crossings = 0;

bool ready_for_update_pwm = true;
bool finished_foc_startup = false;

static uint16_t phase_counter = 0;
static uint32_t startup_start_tick = 0;
static uint32_t sine_drive_last_command_tick = 0;
static uint32_t step_test_last_command_tick = 0;
static SineDriveSettings manual_settings = {0};

/* One electrical period of (sin(x) * 0.5 + 0.5) * Q15_MAX, x = 2*pi*i/SIN_TABLE_SIZE.
 * Precomputed so the firmware does not link sinf() (about 4.8 KB of libm).
 * Regenerate with: int((math.sin(2*math.pi*i/359)*0.5+0.5)*32760). */
static const uint16_t sine_table[SIN_TABLE_SIZE] = {
  16380, 16666, 16953, 17239, 17525, 17811, 18096, 18381, 18665, 18949,
  19232, 19514, 19794, 20074, 20353, 20630, 20907, 21181, 21455, 21727,
  21997, 22265, 22532, 22797, 23059, 23320, 23579, 23835, 24089, 24341,
  24590, 24837, 25081, 25323, 25562, 25797, 26031, 26261, 26488, 26712,
  26933, 27150, 27365, 27576, 27783, 27987, 28188, 28385, 28578, 28767,
  28953, 29135, 29313, 29487, 29656, 29822, 29984, 30142, 30295, 30444,
  30589, 30729, 30865, 30997, 31124, 31247, 31365, 31478, 31587, 31691,
  31791, 31885, 31975, 32061, 32141, 32217, 32287, 32353, 32414, 32470,
  32522, 32568, 32609, 32645, 32677, 32703, 32724, 32741, 32752, 32758,
  32759, 32756, 32747, 32733, 32714, 32690, 32662, 32628, 32589, 32545,
  32497, 32443, 32384, 32321, 32253, 32180, 32101, 32019, 31931, 31839,
  31741, 31640, 31533, 31422, 31306, 31186, 31061, 30932, 30798, 30660,
  30517, 30370, 30219, 30063, 29904, 29740, 29572, 29400, 29224, 29044,
  28861, 28673, 28482, 28287, 28088, 27886, 27680, 27471, 27258, 27042,
  26823, 26600, 26375, 26146, 25914, 25680, 25442, 25202, 24959, 24714,
  24466, 24215, 23962, 23707, 23450, 23190, 22928, 22664, 22399, 22131,
  21862, 21591, 21318, 21044, 20769, 20492, 20214, 19934, 19654, 19373,
  19090, 18807, 18523, 18239, 17954, 17668, 17382, 17096, 16809, 16523,
  16236, 15950, 15663, 15377, 15091, 14805, 14520, 14236, 13952, 13669,
  13386, 13105, 12825, 12545, 12267, 11990, 11715, 11441, 11168, 10897,
  10628, 10360, 10095,  9831,  9569,  9309,  9052,  8797,  8544,  8293,
   8045,  7800,  7557,  7317,  7079,  6845,  6613,  6384,  6159,  5936,
   5717,  5501,  5288,  5079,  4873,  4671,  4472,  4277,  4086,  3898,
   3715,  3535,  3359,  3187,  3019,  2855,  2696,  2540,  2389,  2242,
   2099,  1961,  1827,  1698,  1573,  1453,  1337,  1226,  1119,  1018,
    920,   828,   740,   658,   579,   506,   438,   375,   316,   262,
    214,   170,   131,    97,    69,    45,    26,    12,     3,     0,
      1,     7,    18,    35,    56,    82,   114,   150,   191,   237,
    289,   345,   406,   472,   542,   618,   698,   784,   874,   968,
   1068,  1172,  1281,  1394,  1512,  1635,  1762,  1894,  2030,  2170,
   2315,  2464,  2617,  2775,  2937,  3103,  3272,  3446,  3624,  3806,
   3992,  4181,  4374,  4571,  4772,  4976,  5183,  5394,  5609,  5826,
   6047,  6271,  6498,  6728,  6962,  7197,  7436,  7678,  7922,  8169,
   8418,  8670,  8924,  9180,  9439,  9700,  9962, 10227, 10494, 10762,
  11032, 11304, 11578, 11852, 12129, 12406, 12685, 12965, 13245, 13527,
  13810, 14094, 14378, 14663, 14948, 15234, 15520, 15806, 16093,
};

/* Phases V and W read the same table 120 and 240 degrees behind U. 359 is not a
 * multiple of 3, so the offsets are rounded (0.33 degree error, irrelevant for
 * the open-loop startup). The direction swaps V and W. */
#define SINE_OFFSET_120 120U
#define SINE_OFFSET_240 239U

static uint16_t sine_offset_V = SINE_OFFSET_120;
static uint16_t sine_offset_W = SINE_OFFSET_240;

static void generate_sine_tables(uint8_t selected_direction)
{
  sine_offset_V = selected_direction == 0U ? SINE_OFFSET_120 : SINE_OFFSET_240;
  sine_offset_W = selected_direction == 0U ? SINE_OFFSET_240 : SINE_OFFSET_120;
}

static uint16_t sine_at(uint16_t phase, uint16_t lag)
{
  uint16_t index = phase >= lag ? (uint16_t)(phase - lag)
                                : (uint16_t)(phase + SIN_TABLE_SIZE - lag);
  return sine_table[index];
}

static uint32_t sine_timer_clock_hz(void)
{
  uint32_t timer_clock_hz = HAL_RCC_GetPCLK1Freq();
  if ((RCC->CFGR & RCC_CFGR_PPRE1) != RCC_CFGR_PPRE1_DIV1) {
    timer_clock_hz *= 2U;
  }
  return timer_clock_hz;
}

static uint16_t timer_arr_from_frequency(uint32_t frequency_millihz)
{
  uint64_t counter_hz = sine_timer_clock_hz() / (SINE_TIMER_PSC + 1U);
  uint64_t denominator = (uint64_t)frequency_millihz * SIN_TABLE_SIZE;
  uint64_t ticks = (counter_hz * SINE_PHASE_STEP * 1000U + denominator / 2U) /
                   denominator;
  if (ticks < 2U) ticks = 2U;
  if (ticks > 65536U) ticks = 65536U;
  return (uint16_t)(ticks - 1U);
}

static uint32_t frequency_from_timer_arr(uint16_t timer_arr)
{
  uint64_t counter_hz = sine_timer_clock_hz() / (SINE_TIMER_PSC + 1U);
  uint64_t denominator = (uint64_t)SIN_TABLE_SIZE * ((uint32_t)timer_arr + 1U);
  return (uint32_t)((counter_hz * SINE_PHASE_STEP * 1000U + denominator / 2U) /
                    denominator);
}

static uint32_t interpolate_u32(uint32_t initial, uint32_t final, uint32_t progress_permille)
{
  int64_t delta = (int64_t)final - (int64_t)initial;
  return (uint32_t)((int64_t)initial + delta * progress_permille / 1000);
}

static uint16_t interpolate_u16(uint16_t initial, uint16_t final, uint32_t progress_permille)
{
  int32_t delta = (int32_t)final - (int32_t)initial;
  return (uint16_t)((int32_t)initial + delta * (int32_t)progress_permille / 1000);
}

static uint32_t configure_sine_frequency(uint32_t frequency_millihz)
{
  uint16_t timer_arr = timer_arr_from_frequency(frequency_millihz);
  TIM4->ARR = timer_arr;
  return frequency_from_timer_arr(timer_arr);
}

static void configure_sine_timer(uint32_t frequency_millihz)
{
  HAL_TIM_OC_Stop_IT(&htim4, TIM_CHANNEL_1);
  HAL_TIM_Base_Stop_IT(&htim4);
  TIM4->PSC = SINE_TIMER_PSC;
  TIM4->ARR = timer_arr_from_frequency(frequency_millihz);
  TIM4->CNT = 0U;
  TIM4->EGR = TIM_EGR_UG;
  __HAL_TIM_CLEAR_FLAG(&htim4, TIM_FLAG_UPDATE | TIM_FLAG_CC1);
  __HAL_TIM_ENABLE_IT(&htim4, TIM_IT_UPDATE);
}

static void enable_sine_output(void)
{
  PWM_STOP();
  PWM_INIT();
  GPIOB->ODR |= EN_U | EN_V;
  GPIOA->ODR |= EN_W;
  floating_U = false;
  floating_V = false;
  floating_W = false;
  HAL_TIM_Base_Start_IT(&htim4);
}

static void write_sine_pwm(uint16_t amplitude_permille)
{
  phase_counter += SINE_PHASE_STEP;
  if (phase_counter >= SIN_TABLE_SIZE) phase_counter -= SIN_TABLE_SIZE;

  uint32_t pwm_arr = TIM1->ARR;
  uint64_t divisor = (uint64_t)Q15_MAX * 1000U;
  uint16_t du = (uint16_t)(((uint64_t)sine_table[phase_counter] *
                            amplitude_permille * pwm_arr) /
                           divisor);
  uint16_t dv = (uint16_t)(((uint64_t)sine_at(phase_counter, sine_offset_V) *
                            amplitude_permille * pwm_arr) /
                           divisor);
  uint16_t dw = (uint16_t)(((uint64_t)sine_at(phase_counter, sine_offset_W) *
                            amplitude_permille * pwm_arr) /
                           divisor);

  if (du > pwm_arr) du = (uint16_t)pwm_arr;
  if (dv > pwm_arr) dv = (uint16_t)pwm_arr;
  if (dw > pwm_arr) dw = (uint16_t)pwm_arr;
  __HAL_TIM_SET_COMPARE(&htim1, IN_U, du);
  __HAL_TIM_SET_COMPARE(&htim1, IN_V, dv);
  __HAL_TIM_SET_COMPARE(&htim1, IN_W, dw);
}

void foc_startup(void)
{
  motor_control_reset_runtime();
  phase_counter = 0U;
  startup_start_tick = HAL_GetTick();
  generate_sine_tables(direction);
  configure_sine_timer(get_startup_initial_frequency());
  app_state = FOC_STARTUP;
  enable_sine_output();
}

bool sine_drive_start_or_update(uint32_t frequency_millihz,
                                uint16_t amplitude_permille,
                                SineDriveSettings* applied)
{
  if (frequency_millihz < ESC_MIN_SINE_FREQUENCY_MILLIHZ ||
      frequency_millihz > ESC_MAX_SINE_FREQUENCY_MILLIHZ ||
      amplitude_permille > ESC_MAX_SINE_AMPLITUDE_PERMILLE ||
      (app_state != IDLE && app_state != SINE_DRIVE)) {
    return false;
  }

  uint32_t command_tick = HAL_GetTick();
  if (app_state == IDLE) {
    motor_control_reset_runtime();
    phase_counter = 0U;
    generate_sine_tables(direction);
    manual_settings.frequency_millihz = frequency_millihz;
    manual_settings.amplitude_permille = amplitude_permille;
    configure_sine_timer(frequency_millihz);
    app_state = SINE_DRIVE;
    enable_sine_output();
  } else {
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    manual_settings.frequency_millihz = frequency_millihz;
    manual_settings.amplitude_permille = amplitude_permille;
    configure_sine_frequency(frequency_millihz);
    if (primask == 0U) __enable_irq();
  }

  sine_drive_last_command_tick = command_tick;
  manual_settings.frequency_millihz =
      frequency_from_timer_arr((uint16_t)TIM4->ARR);
  if (applied != NULL) *applied = manual_settings;
  return true;
}

void sine_drive_stop(void)
{
  HAL_TIM_Base_Stop_IT(&htim4);
  PWM_STOP();
  bldc_set_pwm(0U);
  bldc_disable_power_stage();
  manual_settings = (SineDriveSettings){0};
  phase_counter = 0U;
}

void sine_drive_check_watchdog(void)
{
  if (app_state == SINE_DRIVE &&
      (uint32_t)(HAL_GetTick() - sine_drive_last_command_tick) > SINE_DRIVE_WATCHDOG_MS) {
    sine_drive_stop();
    motor_control_reset_runtime();
    app_state = IDLE;
  }
}

bool sine_drive_is_active(void)
{
  return app_state == SINE_DRIVE;
}

bool step_test_apply(uint8_t step, uint16_t duty_permille)
{
  if (step >= NUM_POS || duty_permille > ESC_MAX_STEP_TEST_DUTY_PERMILLE ||
      (app_state != IDLE && app_state != STEP_TEST)) {
    return false;
  }

  if (app_state == IDLE) {
    motor_control_reset_runtime();
    PWM_STOP();
    PWM_INIT();
    app_state = STEP_TEST;
  }

  // Fuera de RUNNING/CLOSEDLOOP el handler de cruce por cero no conmuta,
  // asi que el paso queda fijo hasta la proxima orden.
  bldc_apply_step((int8_t)step, (uint16_t)((TIM1->ARR * duty_permille) / 1000U));
  step_test_last_command_tick = HAL_GetTick();
  return true;
}

void step_test_stop(void)
{
  PWM_STOP();
  bldc_set_pwm(0U);
  bldc_disable_power_stage();
}

void step_test_check_watchdog(void)
{
  if (app_state == STEP_TEST &&
      (uint32_t)(HAL_GetTick() - step_test_last_command_tick) > SINE_DRIVE_WATCHDOG_MS) {
    step_test_stop();
    motor_control_reset_runtime();
    app_state = IDLE;
  }
}

bool step_test_is_active(void)
{
  return app_state == STEP_TEST;
}

void update_pwm_startup_foc(void)
{
  if (app_state == SINE_DRIVE) {
    write_sine_pwm(manual_settings.amplitude_permille);
    return;
  }

  if (app_state != FOC_STARTUP) return;

  uint32_t duration_ms = get_startup_duration();
  uint32_t elapsed_ms = HAL_GetTick() - startup_start_tick;
  uint32_t progress_permille = elapsed_ms >= duration_ms
      ? 1000U
      : elapsed_ms * 1000U / duration_ms;
  uint32_t frequency_millihz = interpolate_u32(
      get_startup_initial_frequency(),
      get_startup_final_frequency(),
      progress_permille);
  uint16_t amplitude_permille = interpolate_u16(
      get_startup_initial_amplitude(),
      get_startup_final_amplitude(),
      progress_permille);

  configure_sine_frequency(frequency_millihz);
  write_sine_pwm(amplitude_permille);
  if (progress_permille < 1000U) return;

  /* Espera hasta el inicio del proximo sector de 60 grados (<= 18 ms a 9.28 Hz,
   * con tope de 150 ms) para transferir a six-step con el paso alineado a la
   * fase electrica actual y la fase flotante garantizada en su lado pre-cruce. */
  uint16_t shifted = (uint16_t)(phase_counter + 30U);
  if (shifted >= SIN_TABLE_SIZE) shifted -= SIN_TABLE_SIZE;
  if ((shifted % 60U) >= SINE_PHASE_STEP && elapsed_ms < duration_ms + 150U) return;

  uint8_t sector = (uint8_t)(shifted / 60U);
  if (sector >= NUM_POS) sector = 0U;
  static const int8_t handoff_step_fwd[NUM_POS] = {
      POS_WV, POS_UV, POS_UW, POS_VW, POS_VU, POS_WU,
  };
  static const int8_t handoff_step_rev[NUM_POS] = {
      POS_VW, POS_UW, POS_UV, POS_WV, POS_WU, POS_VU,
  };
  int8_t initial_step = (direction == 0U) ? handoff_step_fwd[sector] : handoff_step_rev[sector];

  HAL_TIM_Base_Stop_IT(&htim4);
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  uint16_t handoff_pwm = (uint16_t)(((uint32_t)max_pwm * get_startup_handoff_duty()) / 1000U);
  PWM_INIT();
  bldc_apply_step(initial_step, handoff_pwm);
  __HAL_TIM_CLEAR_FLAG(&htim2,
                       TIM_FLAG_CC1 | TIM_FLAG_CC2 | TIM_FLAG_CC3 |
                           TIM_FLAG_CC1OF | TIM_FLAG_CC2OF | TIM_FLAG_CC3OF);
  motor_control_arm_zc_blanking();
  app_state = RUNNING;
  phase_counter = 0U;
  if (primask == 0U) __enable_irq();
}
