/*
 * header library for keyboard uart functions
 */

#ifndef KEYBOARD_UART_H
#define KEYBOARD_UART_H

#include "stm32l4xx_hal.h"
#include "stm32l4xx_hal_uart.h"
#include <stdint.h>

#define KEYBOARD_NOTE_COUNT 128U

extern volatile uint8_t keyboardActiveNotes[KEYBOARD_NOTE_COUNT];
extern volatile uint8_t keyboardNoteVelocities[KEYBOARD_NOTE_COUNT];

HAL_StatusTypeDef KeyboardUART_Start(UART_HandleTypeDef *huart);
void KeyboardUART_Stop(void);
void KeyboardUART_IRQHandler(void);

#endif
