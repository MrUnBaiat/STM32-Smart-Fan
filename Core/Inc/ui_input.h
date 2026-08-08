/**
  ******************************************************************************
  * @file    ui_input.h
  * @brief   Joystick axis, push-button, operating mode and setpoint.
  *
  *          Deliberately free of any HAL dependency: the millisecond timestamp
  *          and the raw joystick counts are passed in, so the whole input
  *          state machine -- debounce, auto-repeat, setpoint limits -- can be
  *          exercised on a host with no hardware.
  *
  *          The button interrupt does nothing but set a flag. The original
  *          firmware performed a full-screen SPI redraw inside the EXTI
  *          handler (roughly 150 ms at 8 Mbit/s) which, at the priority CubeMX
  *          assigns, blocked SysTick for the duration and could preempt a
  *          transfer already in progress in the main loop.
  ******************************************************************************
  */

#ifndef UI_INPUT_H
#define UI_INPUT_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Operating mode. Named for what they do, rather than the original
 *  eState 0/1 whose two branches were commented "exited" and "idle". */
typedef enum
{
    UI_MODE_MONITOR = 0,   /**< Displaying the measured temperature.        */
    UI_MODE_SETUP          /**< Editing the target temperature.             */
} ui_mode_t;

/** @brief Reset to UI_MODE_MONITOR with the default setpoint. */
void Ui_Input_Init(void);

/**
 * @brief Record a button press. Safe to call from an ISR.
 *
 * Sets a flag and returns. All interpretation -- debounce, mode toggle,
 * redraw -- happens later in Ui_Input_Task() at main-context priority.
 */
void Ui_ButtonIsr(void);

/**
 * @brief Advance the input state machine.
 * @param now_ms        Millisecond timestamp.
 * @param joystick_raw  Latest raw 12-bit joystick reading.
 *
 * Call every APP_TASK_INPUT_PERIOD_MS.
 */
void Ui_Input_Task(uint32_t now_ms, uint16_t joystick_raw);

/** @brief Current operating mode. */
ui_mode_t Ui_GetMode(void);

/** @brief Target temperature in degrees Celsius. */
float Ui_GetSetpointC(void);

/**
 * @brief Whether the mode changed since this was last called.
 *
 * Consume-on-read: returns true once per change. Lets the display module
 * schedule a full redraw without polling or being called from the ISR.
 */
bool Ui_ConsumeModeChanged(void);

/** @brief Whether the setpoint changed since this was last called.
 *         Consume-on-read, as above. */
bool Ui_ConsumeSetpointChanged(void);

#ifdef __cplusplus
}
#endif

#endif /* UI_INPUT_H */