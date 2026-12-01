/*
 * zc_sampler.h
 *
 * Deteccion de cruce por cero sincronizada al PWM: TIM1_CH4 dispara una
 * interrupcion en el centro del tramo ON y ahi se lee el nivel de los
 * comparadores de BEMF (una muestra limpia por periodo de PWM).
 */

#ifndef INC_ZC_SAMPLER_H_
#define INC_ZC_SAMPLER_H_

#include <stdint.h>

/* 1 = cruce por cero por muestreo sincronizado (TIM1_CC4).
 * 0 = cruce por cero por flanco (input capture de TIM2, comportamiento historico).
 * Se fija desde CMake con -DESC_ZC_SAMPLED=ON/OFF. */
#ifndef ESC_ZC_SAMPLED
#define ESC_ZC_SAMPLED 1
#endif

/* Muestras consecutivas en el nivel "post cruce" necesarias para confirmar. */
#ifndef ZC_SAMPLE_CONFIRM
#define ZC_SAMPLE_CONFIRM 2U
#endif

void zc_sampler_init(void);

/* Diagnostico de cruce por cero por corrida (se reinicia con RUN). Viaja al
 * final de GET_STATUS (bytes 31..49). */
#define ZC_DIAG_W_PERIODS 4U

typedef struct {
  uint16_t zc_events;    /* cruces aceptados por zero_crossing_handler */
  uint16_t glitches;     /* rachas post-cruce que volvieron antes de confirmar (solo muestreo) */
  uint16_t checks_ok;    /* chequeos de consistencia de W aprobados */
  uint16_t checks_fail;  /* chequeos de consistencia de W rechazados */
  uint16_t w_periods[ZC_DIAG_W_PERIODS]; /* intervalos de W del ultimo chequeo, ticks TIM2, mas viejo primero */
  uint8_t  w_rising_mask; /* bit i = el intervalo i termina en un cruce de subida de W */
} ZcRunDiag;

void zc_run_diag_reset(void);
void zc_run_diag_get(ZcRunDiag* out);
void zc_run_diag_count_event(void);
void zc_run_diag_record_w_check(const uint16_t* periods, uint8_t rising_mask, uint8_t ok);

#endif /* INC_ZC_SAMPLER_H_ */
