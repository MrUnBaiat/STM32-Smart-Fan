/**
  ******************************************************************************
  * @file    app_main.h
  * @brief   Application entry points and cooperative scheduler.
  *
  *          This is the only application header main.c needs to include. The
  *          USER CODE blocks in main.c reduce to three calls: App_Init(),
  *          App_Task(), and App_ButtonIsr() from the EXTI callback.
  ******************************************************************************
  */

#ifndef APP_MAIN_H
#define APP_MAIN_H

#include "main.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Initialise every application module and start control.
 *
 * Call once from the USER CODE BEGIN 2 block, after the MX_*_Init() calls.
 *
 * @param hadc ADC1 handle (thermistor and joystick).
 * @param hi2c I2C1 handle (INA219).
 * @param htim TIM1 handle (fan PWM).
 */
void App_Init(ADC_HandleTypeDef *hadc, I2C_HandleTypeDef *hi2c, TIM_HandleTypeDef *htim);

/**
 * @brief Run one pass of the scheduler. Call from the main loop.
 *
 * Never blocks for longer than a single ADC burst (roughly 65 us). There is no
 * HAL_Delay anywhere in the application path: the original loop's fixed 2 s
 * delay meant the temperature sample interval was "2 s plus however long the
 * rest of the iteration took", and a PID's integral and derivative gains are
 * only meaningful against a known, repeatable interval.
 */
void App_Task(void);

/**
 * @brief Notify the application of a button press. Safe to call from an ISR.
 */
void App_ButtonIsr(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_MAIN_H */