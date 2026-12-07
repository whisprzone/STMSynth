/*
 * knobs.c
 *
 *  Created on: 7 Nov 2026
 *      Author: penis Man
 */


#include "knobs.h"
#include "main.h"
#include "synth.h"

static ADC_HandleTypeDef hadc1;
static const uint32_t knobChannel[4] = {ADC_CHANNEL_14, ADC_CHANNEL_13, ADC_CHANNEL_4, ADC_CHANNEL_3};
volatile uint16_t knobRaw[4];   // not static, so the debugger can find it easily

float MapTime(uint16_t raw, uint16_t minMs, uint16_t maxMs){
	float ms = minMs * powf((float) maxMs / minMs, raw / 4095.0f);
	return ms;
}

void HAL_ADC_MspInit(ADC_HandleTypeDef *hadc){
	GPIO_InitTypeDef gpio = {0};

	__HAL_RCC_ADC_CLK_ENABLE();
	__HAL_RCC_GPIOC_CLK_ENABLE();

	// configure all pins for PC2, PC3, PC4 and PC5
	gpio.Pin = GPIO_PIN_2 | GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5;
	gpio.Mode = GPIO_MODE_ANALOG_ADC_CONTROL;
	gpio.Pull = GPIO_NOPULL;
	HAL_GPIO_Init(GPIOC, &gpio);


}

void Knobs_Init(void){
	// configure clock for ADC
	RCC_PeriphCLKInitTypeDef clkConfig = {0};
	clkConfig.PeriphClockSelection = RCC_PERIPHCLK_ADC;
	clkConfig.AdcClockSelection = RCC_ADCCLKSOURCE_SYSCLK;
	HAL_RCCEx_PeriphCLKConfig(&clkConfig);
	// hadc1 instantiation
	hadc1.Instance = ADC1;
	hadc1.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV4;
	hadc1.Init.Resolution = ADC_RESOLUTION_12B;
	hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
	hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
	hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
	hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
	hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
	hadc1.Init.Overrun = ADC_OVR_DATA_OVERWRITTEN;
	hadc1.Init.LowPowerAutoWait = DISABLE;
	hadc1.Init.ContinuousConvMode = DISABLE;
	hadc1.Init.NbrOfConversion = 1;
	hadc1.Init.DiscontinuousConvMode = DISABLE;
	hadc1.Init.OversamplingMode = DISABLE;
	hadc1.Init.DMAContinuousRequests = DISABLE;
	if (HAL_ADC_Init(&hadc1) != HAL_OK ||
		HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED) != HAL_OK){
		Error_Handler();
	}

}



static uint16_t ReadChannel(uint32_t channel){
	ADC_ChannelConfTypeDef channelConfig = {0};
	channelConfig.Channel = channel;
	channelConfig.Rank = ADC_REGULAR_RANK_1;
	channelConfig.SamplingTime = ADC_SAMPLETIME_47CYCLES_5;
	channelConfig.SingleDiff = ADC_SINGLE_ENDED;
	channelConfig.OffsetNumber = ADC_OFFSET_NONE;
	channelConfig.Offset = 0;
	HAL_ADC_ConfigChannel(&hadc1, &channelConfig);
	HAL_ADC_Start(&hadc1);
	HAL_ADC_PollForConversion(&hadc1, 10);
	uint16_t value = 4095 - HAL_ADC_GetValue(&hadc1);
	HAL_ADC_Stop(&hadc1);
	return value;
}

void Knobs_Update(void){
	static int lastApplied[4] = {-1000, -1000, -1000, -1000};
	uint16_t changed = 0;
	for (int i = 0; i < 4; i++){
		knobRaw[i] = ReadChannel(knobChannel[i]);
		if (abs(knobRaw[i] - lastApplied[i]) > 8) {
			changed = 1;
			lastApplied[i] = knobRaw[i];
		}
	}
	if (changed == 1){
		Synth_SetADSR(MapTime(knobRaw[0], 2, 2000),
					  MapTime(knobRaw[1], 5, 2000),
					  knobRaw[2] / 4095.0f,
					  MapTime(knobRaw[3], 5, 3000));
	}
}
