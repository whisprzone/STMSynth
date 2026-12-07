/*
 * synth.h
 *
 *  Created on: 3 Nov 2026
 *      Author: penis
 */

#ifndef SRC_SYNTH_H_
#define SRC_SYNTH_H_

#include <stdio.h>
#include <math.h>
#include "stm32l4xx_hal.h"
#include <stdint.h>

void Synth_Init(void);
void Synth_NoteOn(uint8_t note, uint8_t velocity);
void Synth_NoteOff(uint8_t note);
void Synth_SetWaveform(uint8_t wave);
void Synth_Render(uint16_t *buf, uint16_t count);
void Synth_AllOff(void);
void Synth_SetADSR(float attackMs, float decayMs, float sustain, float releaseMs);

#endif /* SRC_SYNTH_H_ */
