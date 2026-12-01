/*
 * step_response.h
 *
 * Open-loop duty step test for plant identification. The motor is brought to
 * an operating point in closed loop; then the RPM PI is bypassed, the duty is
 * held at its settled value u0 for a few samples and stepped to u1 = u0 + delta
 * while six-step BEMF commutation keeps running. The measured speed is stored
 * in a RAM table the host reads back to fit a first-order model (K, tau).
 * Afterwards the PI resumes bumplessly from the held duty.
 */

#ifndef INC_STEP_RESPONSE_H_
#define INC_STEP_RESPONSE_H_

#include <stdbool.h>
#include <stdint.h>

#define STEP_RESPONSE_CAPACITY 256U
#define STEP_RESPONSE_MAX_DELTA_E4 2000U /**< |delta| up to 20 % duty. */
#define STEP_RESPONSE_MIN_DELTA_E4 50U   /**< At least 0.5 % duty. */
#define STEP_RESPONSE_MAX_SAMPLE_DIV 50U /**< Sample period up to 100 ms. */
#define STEP_RESPONSE_MAX_PRE_SAMPLES 64U
#define STEP_RESPONSE_MAX_SETTLE_MS 30000U
#define STEP_RESPONSE_MIN_DUTY_E4 500U   /**< u1 is clamped to 5 %..100 % duty. */
#define STEP_RESPONSE_STARTUP_TIMEOUT_MS 15000U

/** Stop the motor when the capture completes normally. */
#define STEP_RESPONSE_OPT_STOP_AT_END 0x01U

typedef enum {
  STEP_RESPONSE_STATE_IDLE = 0,
  STEP_RESPONSE_STATE_STARTING = 1,
  STEP_RESPONSE_STATE_MOVING = 2,
  STEP_RESPONSE_STATE_SETTLING = 3,
  STEP_RESPONSE_STATE_CAPTURING = 4,
  STEP_RESPONSE_STATE_DONE = 5,
  STEP_RESPONSE_STATE_ABORTED = 6,
} StepResponseState;

typedef enum {
  STEP_RESPONSE_ABORT_NONE = 0,
  STEP_RESPONSE_ABORT_USER = 1,
  STEP_RESPONSE_ABORT_MOTOR_LOST = 2,      /**< Left CLOSEDLOOP or auto-restarted. */
  STEP_RESPONSE_ABORT_STARTUP_TIMEOUT = 3,
  STEP_RESPONSE_ABORT_STOPPED = 4,         /**< STOP or ESTOP command. */
} StepResponseAbortReason;

typedef enum {
  STEP_RESPONSE_START_OK = 0,
  STEP_RESPONSE_START_UNKNOWN_PARAM,
  STEP_RESPONSE_START_UNDERLIMIT,
  STEP_RESPONSE_START_OVERLIMIT,
  STEP_RESPONSE_START_INVALID_STATE,
} StepResponseStartResult;

typedef struct {
  uint16_t target_rpm;    /**< Closed-loop operating point before the step. */
  int16_t  delta_e4;      /**< Duty step, 1/10000 (signed). */
  uint16_t settle_ms;     /**< Wait at the operating point before capturing. */
  uint8_t  sample_div;    /**< Sample period = 2 ms * sample_div. */
  uint8_t  pre_samples;   /**< Samples held at u0 before the step. */
  uint8_t  options;       /**< STEP_RESPONSE_OPT_* bits. */
} StepResponseConfig;

typedef struct {
  uint8_t            state;        /**< StepResponseState. */
  uint8_t            abort_reason; /**< StepResponseAbortReason. */
  StepResponseConfig config;
  uint16_t           sample_count;
  uint16_t           u0_e4;        /**< Held duty before the step, 1/10000. */
  uint16_t           u1_e4;        /**< Held duty after the step, 1/10000. */
  uint16_t           bus_mv_before;
  uint16_t           bus_mv_after;
  int16_t            bus_ma_x10_before; /**< Mean bus current, 0.1 mA. */
  int16_t            bus_ma_x10_after;
  uint32_t           elapsed_ms;
} StepResponseStatus;

StepResponseStartResult step_response_start(const StepResponseConfig* config);
void step_response_abort(StepResponseAbortReason reason);
bool step_response_is_active(void);
/** Main-loop state machine. */
void step_response_process(void);
/**
 * Called from the 2 ms control ISR before the PI. Returns true while the PI must
 * be bypassed, with the duty (TIM1 compare counts) to apply in *pwm.
 */
bool step_response_isr_tick(uint16_t* pwm);
void step_response_get_status(StepResponseStatus* status);
bool step_response_get_sample(uint16_t index, uint16_t* rpm);

#endif /* INC_STEP_RESPONSE_H_ */
