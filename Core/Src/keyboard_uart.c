/*
 * contains all the functions used for receiving the keypresses
 */

#include "keyboard_uart.h"
#include <stddef.h>

#define KEYBOARD_NOTE_ON  0x90U
#define KEYBOARD_NOTE_OFF 0x80U

volatile uint8_t keyboardActiveNotes[KEYBOARD_NOTE_COUNT] = {0};
volatile uint8_t keyboardNoteVelocities[KEYBOARD_NOTE_COUNT] = {0};

static UART_HandleTypeDef *keyboardUart = NULL;
static uint8_t receivedByte;
static uint8_t message[3];
static uint8_t messageIndex = 0U;

HAL_StatusTypeDef KeyboardUART_Start(UART_HandleTypeDef *huart)
{
    if (huart == NULL)
        return HAL_ERROR;

    keyboardUart = huart;
    messageIndex = 0U;

    for (uint16_t i = 0; i < KEYBOARD_NOTE_COUNT; i++)
    {
        keyboardActiveNotes[i] = 0U;
        keyboardNoteVelocities[i] = 0U;
    }

    HAL_NVIC_SetPriority(USART1_IRQn, 5U, 0U);
    HAL_NVIC_EnableIRQ(USART1_IRQn);

    return HAL_UART_Receive_IT(keyboardUart, &receivedByte, 1U);
}

void KeyboardUART_Stop(void)
{
    if (keyboardUart == NULL)
        return;

    HAL_NVIC_DisableIRQ(USART1_IRQn);
    HAL_UART_AbortReceive(keyboardUart);

    keyboardUart = NULL;
    messageIndex = 0U;
}

void KeyboardUART_IRQHandler(void)
{
    if (keyboardUart != NULL)
    {
        HAL_UART_IRQHandler(keyboardUart);
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (keyboardUart == NULL || huart != keyboardUart)
        return;

    uint8_t byte = receivedByte;

    if (messageIndex == 0U)
    {
        if (byte == KEYBOARD_NOTE_ON ||
            byte == KEYBOARD_NOTE_OFF)
        {
            message[0] = byte;
            messageIndex = 1U;
        }
    }
    else if (messageIndex == 1U)
    {
        if (byte < KEYBOARD_NOTE_COUNT)
        {
            message[1] = byte;
            messageIndex = 2U;
        }
        else
        {
            messageIndex = 0U;
        }
    }
    else
    {
        if (byte < 128U)
        {
            uint8_t note = message[1];

            if (message[0] == KEYBOARD_NOTE_ON &&
                byte != 0U)
            {
                keyboardActiveNotes[note] = 1U;
                keyboardNoteVelocities[note] = byte;
            }
            else
            {
                keyboardActiveNotes[note] = 0U;
                keyboardNoteVelocities[note] = 0U;
            }
        }

        messageIndex = 0U;
    }

    HAL_UART_Receive_IT(keyboardUart, &receivedByte, 1U);

}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (keyboardUart == NULL || huart != keyboardUart)
        return;

    messageIndex = 0U;

    HAL_UART_Receive_IT(keyboardUart, &receivedByte, 1U);
}
