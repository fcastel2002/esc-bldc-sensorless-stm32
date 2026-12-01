/*
 * zc_sampler.c
 *
 * Cruce por cero por muestreo sincronizado al PWM.
 *
 * TIM1 corre en center-aligned mode 1 con PWM1 activo en alto: la salida esta
 * en ON mientras CNT < CCRx, asi que el centro del tramo ON es CNT = 0. En
 * CMS = 01 el flag CC4IF de un canal en modo output solo se activa contando
 * hacia abajo, por lo que CCR4 = 1 interrumpe un tick antes de CNT = 0: justo
 * en el medio del ON, lejos de los dos flancos de conmutacion de los MOSFET.
 *
 * En cada interrupcion se lee el nivel de los tres comparadores (PA0, PA1,
 * PB10) y, para la fase flotante, se busca el cambio de nivel esperado:
 * primero hay que ver el nivel "pre cruce" y despues ZC_SAMPLE_CONFIRM
 * muestras seguidas en el nivel "post cruce". El instante reportado es el de
 * la primera muestra post cruce.
 */

#include "zc_sampler.h"
#include "motor_control.h"
#include <string.h>
#include "state_machine.h"

static volatile ZcRunDiag run_diag;

void zc_run_diag_reset(void)
{
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  memset((void*)&run_diag, 0, sizeof(run_diag));
  if (primask == 0U) __enable_irq();
}

void zc_run_diag_get(ZcRunDiag* out)
{
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  memcpy(out, (const void*)&run_diag, sizeof(*out));
  if (primask == 0U) __enable_irq();
}

static inline void sat_inc(volatile uint16_t* v)
{
  if (*v != UINT16_MAX) (*v)++;
}

void zc_run_diag_count_event(void) { sat_inc(&run_diag.zc_events); }

void zc_run_diag_record_w_check(const uint16_t* periods, uint8_t rising_mask, uint8_t ok)
{
  for (uint8_t i = 0; i < ZC_DIAG_W_PERIODS; i++) run_diag.w_periods[i] = periods[i];
  run_diag.w_rising_mask = rising_mask;
  sat_inc(ok ? &run_diag.checks_ok : &run_diag.checks_fail);
}

#if ESC_ZC_SAMPLED

typedef struct {
  uint8_t  seen_pre;   /* ya se vio el nivel previo al cruce */
  uint8_t  post_count; /* muestras seguidas en el nivel posterior */
  uint16_t first_post; /* TIM2->CNT de la primera muestra posterior */
} ZcDetector;

static ZcDetector detector[3];      /* indexado por canal de hardware 0..2 */
static uint8_t    hw_of_phase[3];   /* PHASE_U/V/W -> canal de hardware */
static int8_t     last_step = -1;
static uint8_t    last_active = 0U;

/* Codigo de fase que espera zero_crossing_handler(): W=1, U=2, V=3. */
static const uint8_t handler_code[3] = {
    [PHASE_U] = 2U,
    [PHASE_V] = 3U,
    [PHASE_W] = 1U,
};

static void reset_detectors(void)
{
  for (uint8_t i = 0; i < 3U; i++) {
    detector[i].seen_pre   = 0U;
    detector[i].post_count = 0U;
  }
}

/* Bit 0 = PA0 (TIM2_CH1), bit 1 = PA1 (TIM2_CH2), bit 2 = PB10 (TIM2_CH3). */
static inline uint8_t read_comparators(void)
{
  uint32_t a = GPIOA->IDR;
  uint32_t b = GPIOB->IDR;
  return (uint8_t)((a & 0x3U) | ((b >> 8) & 0x4U));
}

/* bldc_driver.c programa la polaridad de captura de TIM2 segun el flanco que
 * se espera en la fase flotante. Se reutiliza: CCxP = 1 (flanco descendente)
 * significa que despues del cruce el comparador queda en 0. */
static inline uint8_t expected_post_level(uint8_t hw)
{
  return ((TIM2->CCER >> (4U * hw + 1U)) & 1U) ? 0U : 1U;
}

void zc_sampler_init(void)
{
  TIM1->CCR4 = 1U;
  TIM1->SR   = ~TIM_SR_CC4IF;
  TIM1->DIER |= TIM_DIER_CC4IE;
  HAL_NVIC_SetPriority(TIM1_CC_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(TIM1_CC_IRQn);
}

void TIM1_CC_IRQHandler(void)
{
  TIM1->SR = ~TIM_SR_CC4IF;

  /* Las tres lecturas van juntas, al principio, para que la muestra quede en
   * el mismo instante del periodo PWM. */
  uint8_t  pins = read_comparators();
  uint16_t now  = (uint16_t)TIM2->CNT;

  uint8_t active = (app_state == RUNNING || app_state == CLOSEDLOOP) ? 1U : 0U;
  if (!active) {
    last_active = 0U;
    return;
  }

  int8_t step = bldc_get_commutation_step();
  if (!last_active || step != last_step) {
    /* Entrada a RUNNING o nueva conmutacion: cambia la fase flotante y el
     * flanco esperado, la historia anterior ya no vale. */
    get_zc_channel_map(&hw_of_phase[PHASE_U], &hw_of_phase[PHASE_V], &hw_of_phase[PHASE_W]);
    reset_detectors();
    last_step   = step;
    last_active = 1U;
  }

  /* Ventana de blanking tras la conmutacion (desmagnetizacion): se descartan
   * las muestras y se exige volver a ver el nivel previo al cruce. */
  if (motor_control_zc_blanked(now)) {
    reset_detectors();
    return;
  }

  const bool floating[3] = {
      [PHASE_U] = floating_U,
      [PHASE_V] = floating_V,
      [PHASE_W] = floating_W,
  };

  for (uint8_t phase = 0; phase < 3U; phase++) {
    if (!floating[phase]) continue;

    uint8_t     hw    = hw_of_phase[phase];
    ZcDetector* d     = &detector[hw];
    uint8_t     level = (pins >> hw) & 1U;

    if (level != expected_post_level(hw)) {
      if (d->post_count != 0U) sat_inc(&run_diag.glitches); /* volvio antes de confirmar */
      d->seen_pre   = 1U; /* todavia antes del cruce (o fue un glitch) */
      d->post_count = 0U;
      continue;
    }
    if (!d->seen_pre) continue; /* nivel viejo: no hubo cambio todavia */

    if (d->post_count == 0U) d->first_post = now;
    if (++d->post_count < ZC_SAMPLE_CONFIRM) continue;

    /* Cruce confirmado: conmuta y mide velocidad igual que el camino por
     * input capture. La conmutacion cambia el paso, asi que en la proxima
     * muestra se reinician los detectores. */
    uint16_t zc_timestamp = d->first_post;
    reset_detectors();
    zero_crossing_handler(handler_code[phase], zc_timestamp);
    return;
  }
}

#else

void zc_sampler_init(void) {}

#endif /* ESC_ZC_SAMPLED */
