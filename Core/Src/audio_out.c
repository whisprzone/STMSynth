/*
 * audio_out.c
 *
 *  Created on: 26 Oct 2026
 *      Author: penis
 */


#include "audio_out.h"
#include "main.h"
#include "synth.h"
#include <string.h>
#define BUF_HALF 256

static DAC_HandleTypeDef hdac1;
static TIM_HandleTypeDef tim6;
static DMA_HandleTypeDef hdma_dac1;
static uint16_t dmaBuf[2 * BUF_HALF];

void HAL_DAC_MspInit(DAC_HandleTypeDef *hdac){
	GPIO_InitTypeDef gpio = {0};

	__HAL_RCC_DAC1_CLK_ENABLE();
	__HAL_RCC_GPIOA_CLK_ENABLE();
	__HAL_RCC_DMAMUX1_CLK_ENABLE();
	__HAL_RCC_DMA1_CLK_ENABLE();

	gpio.Pin = GPIO_PIN_4;
	gpio.Mode = GPIO_MODE_ANALOG;
	gpio.Pull = GPIO_NOPULL;
	HAL_GPIO_Init(GPIOA, &gpio);

	hdma_dac1.Instance = DMA1_Channel3;
	hdma_dac1.Init.Direction = DMA_MEMORY_TO_PERIPH;
	hdma_dac1.Init.Request = DMA_REQUEST_DAC1_CH1;
	hdma_dac1.Init.PeriphInc = DMA_PINC_DISABLE;
	hdma_dac1.Init.MemInc = DMA_MINC_ENABLE;
	hdma_dac1.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
	hdma_dac1.Init.MemDataAlignment = DMA_MDATAALIGN_HALFWORD;
	hdma_dac1.Init.Mode = DMA_CIRCULAR;
	hdma_dac1.Init.Priority = DMA_PRIORITY_HIGH;
	HAL_DMA_Init(&hdma_dac1);
	__HAL_LINKDMA(hdac, DMA_Handle1, hdma_dac1);
	HAL_NVIC_SetPriority(DMA1_Channel3_IRQn, 6, 0);
	HAL_NVIC_EnableIRQ(DMA1_Channel3_IRQn);
}

void HAL_TIM_Base_MspInit(TIM_HandleTypeDef *htim) {
	if (htim->Instance == TIM6){
		__HAL_RCC_TIM6_CLK_ENABLE();
	}
}
void DMA1_Channel3_IRQHandler(void) {
	HAL_DMA_IRQHandler(&hdma_dac1);
}

void HAL_DAC_ConvHalfCpltCallbackCh1(DAC_HandleTypeDef *hdac) {
	Synth_Render(&dmaBuf[0], BUF_HALF);
}

void HAL_DAC_ConvCpltCallbackCh1(DAC_HandleTypeDef *hdac) {
	Synth_Render(&dmaBuf[BUF_HALF], BUF_HALF);
}
void AudioOut_Init(void){
	Synth_Render(&dmaBuf[0], BUF_HALF);
	Synth_Render(&dmaBuf[BUF_HALF], BUF_HALF);


	hdac1.Instance = DAC1;


	// dac config stuff
	DAC_ChannelConfTypeDef sConfig = {0};
	sConfig.DAC_Trigger = DAC_TRIGGER_T6_TRGO;
	sConfig.DAC_OutputBuffer = DAC_OUTPUTBUFFER_ENABLE;
	if (HAL_DAC_Init(&hdac1) != HAL_OK ||
		HAL_DAC_ConfigChannel(&hdac1, &sConfig, DAC_CHANNEL_1) != HAL_OK) {
		Error_Handler();
	}

	//timer config stuff
	tim6.Instance = TIM6;
	tim6.Init.Prescaler = 0;
	tim6.Init.Period = 2499;
	tim6.Init.CounterMode = TIM_COUNTERMODE_UP;
	HAL_TIM_Base_Init(&tim6);
	TIM_MasterConfigTypeDef tConfig = {0};
	tConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
	tConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
	HAL_TIMEx_MasterConfigSynchronization(&tim6, &tConfig);
	//starting everything
	HAL_DAC_Start_DMA(&hdac1, DAC_CHANNEL_1, (uint32_t *)dmaBuf, 2 * BUF_HALF, DAC_ALIGN_12B_R);


	if (HAL_TIM_Base_Start(&tim6) != HAL_OK) {
		Error_Handler();
	}

}
