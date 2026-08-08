/**
  ******************************************************************************
  * @file    ui_display.h
  * @brief   ILI9341 rendering for the Smart Fan dashboard.
  *
  *          Called only from main context, never from an interrupt. All SPI
  *          traffic on this display is synchronous and a full-screen clear
  *          takes roughly 150 ms at 8 Mbit/s, so doing it from an ISR both
  *          starved the system tick and risked preempting a transfer already
  *          in progress.
  *
  *          Rendering is dirty-tracked per digit: only characters whose value
  *          actually changed are rewritten, which keeps a routine refresh to a
  *          few kilobytes instead of 150.
  ******************************************************************************
  */

#ifndef UI_DISPLAY_H
#define UI_DISPLAY_H

#include "ui_input.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Initialise the panel and paint the first frame. */
void Display_Init(void);

/**
 * @brief Publish the measured temperature. Cheap; does not touch the bus.
 * @param celsius Filtered temperature.
 */
void Display_SetTemperature(float celsius);

/** @brief Publish the target temperature. Cheap; does not touch the bus. */
void Display_SetSetpoint(float celsius);

/**
 * @brief Publish a fault indication.
 * @param fault True to show the reading as untrustworthy.
 */
void Display_SetFault(bool fault);

/**
 * @brief Redraw whatever changed. Call every APP_TASK_DISPLAY_PERIOD_MS.
 *
 * Performs a full screen repaint when the mode has changed, otherwise updates
 * only the individual digits whose values differ from what is on the glass.
 */
void Display_Task(void);

#ifdef __cplusplus
}
#endif

#endif /* UI_DISPLAY_H */