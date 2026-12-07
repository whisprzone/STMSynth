/*
 * synth.c
 *
 *  Created on: 3 Nov 2026
 *      Author: penis
 */

#include "synth.h"
#include "main.h"
#include "knobs.h"
#define NUM_VOICES 8
#define TABLE_BITS 8
#define TABLE_SIZE (1 << TABLE_BITS)


typedef struct {
	enum Stage {
		IDLE,
		ATTACK,
		DECAY,
		SUSTAIN,
		RELEASE
	} stage;
	uint8_t note;
	uint32_t phase;
	uint32_t increment;
	uint8_t velocity;
	float level;
} Voice;

static uint8_t currentWave;
static int16_t waveforms[4][TABLE_SIZE];
static uint32_t noteIncrement[128];
static Voice allVoices[NUM_VOICES]; //an array of structs
static float attackStep;
static float decayStep;
static float releaseStep;
static float sustainLevel;




void Synth_Init(void){

	currentWave = 0;
	for (uint16_t counter = 0; counter < TABLE_SIZE; counter++){
		//this function fills in the table with 4 waveforms
		//  waveforms[0]: sine wave
		waveforms[0][counter] = 2047 * sinf((2 * M_PI * counter) / TABLE_SIZE);

		//  waveforms[1]: sawtooth wave
		waveforms[1][counter] = -2047 + (4094 * counter) / TABLE_SIZE;

		//  waveforms[2]: triangle wave
		if (counter <= (TABLE_SIZE / 4)){
			waveforms[2][counter] = (2047 * 4 * counter) / TABLE_SIZE;
		} else if (counter <= (3 * (TABLE_SIZE / 4))){
			waveforms[2][counter] = 2047 - (2047 * 4 * (counter - TABLE_SIZE / 4)) / TABLE_SIZE;
		} else  {
			waveforms[2][counter] = -2047 + ((counter - (3 * (TABLE_SIZE / 4))) * 4 * 2047) / TABLE_SIZE;
		}

		//  waveforms[3]: square wave
		waveforms[3][counter] = (counter < (TABLE_SIZE / 2)) ? 2047 : -2047;
	}

	//calculates the step size for each note
	//converts MIDI identifier to freq
	//converts freq to step size
	//phase is a 32 bit unsigned integer where 2^32 is 1 cycle while there are 32000 samples per second
	//so the step size is (freq * 2^32)/32000 samples
	for (uint16_t note = 0; note < 128; note++){
		float frequency = 440 * powf(2.0f, (note - 69) / 12.0f); //converts MIDI identifier to frequency
		uint32_t increment = (frequency * 4294967296.0f) / 32000;
		noteIncrement[note] = increment;
	}

	//set default ADSR values
	Synth_SetADSR(1000, 100, 0.6f, 2000);

}


void Synth_SetWaveform(uint8_t wave){
	//
	if (wave <= 3){
		currentWave = wave;
	}
}


void Synth_NoteOn(uint8_t note, uint8_t velocity){
	//assigns the note to one of the 8 voices and initializes it

	if (note > 127) return;

	//loop through all 8 voices, check is any voice is already playing the note we want to initialize
	for (uint8_t alreadyActive = 0; alreadyActive < NUM_VOICES; alreadyActive++){
		if (allVoices[alreadyActive].stage != RELEASE
			&& allVoices[alreadyActive].stage != IDLE
			&& allVoices[alreadyActive].note == note) return;
	}

	//loops through all 8 voices, finds an IDLE one, initialize the note to the voice
	for (uint8_t activeCheck = 0; activeCheck < NUM_VOICES; activeCheck++){
		if (allVoices[activeCheck].stage == IDLE){
			allVoices[activeCheck].note = note;
			allVoices[activeCheck].velocity = velocity;
			allVoices[activeCheck].increment = noteIncrement[note];
			allVoices[activeCheck].phase = 0;
			allVoices[activeCheck].level = 0;
			allVoices[activeCheck].stage = ATTACK;
			break;
		}
	}
}


void Synth_NoteOff(uint8_t note){
	//turns a voice off
	//loops through all 8 voices, finds the voice for the note, RELEASE it
	for (uint8_t noteChecker = 0; noteChecker < NUM_VOICES; noteChecker++){
		if (allVoices[noteChecker].stage != RELEASE
			&& allVoices[noteChecker].stage != IDLE
			&& allVoices[noteChecker].note == note){
			allVoices[noteChecker].stage = RELEASE;
			break;
		}
	}
}


void Synth_Render(uint16_t *buf, uint16_t count) {
	// generates audio samples
	// number of samples generated is determined by count
	// samples are stored in buffer
	for (uint16_t sampleCounter = 0; sampleCounter < count; sampleCounter++){
		int32_t total = 0; //resets all audio samples to 0

		//gets the amplitude of each voice at current phase, multiplies it by ADSR envelope
		//sums all 8 voices together to produce polyphony
		for (uint8_t voice = 0; voice < NUM_VOICES; voice++){

			//tableValue is the amplitude of the wave at the current phase
			//>>(32-8) to convert it to an index from 0-255
			int16_t tableValue = waveforms[currentWave][allVoices[voice].phase >> (32 - TABLE_BITS)];

			//.increment determines the frequency of the note
			//the larger the increment, the faster we step through the table, the higher the note
			allVoices[voice].phase += allVoices[voice].increment;

			//creating the ADSR envelope
			if (allVoices[voice].stage == IDLE) continue; //skips inactive voices
			else if (allVoices[voice].stage == ATTACK) {
				//audio increases volume
				allVoices[voice].level += attackStep;

				if (allVoices[voice].level >= 1.0) {
					allVoices[voice].level = 1.0;
					allVoices[voice].stage = DECAY;
				}
			}
			else if (allVoices[voice].stage == DECAY) {
				//audio decreases volume
				allVoices[voice].level -= decayStep;

				if (allVoices[voice].level <= sustainLevel) {
					allVoices[voice].level = sustainLevel;
					allVoices[voice].stage = SUSTAIN;
				}
			}
			else if (allVoices[voice].stage == SUSTAIN) {
				//audio maintains volume
				allVoices[voice].level = sustainLevel;
			}
			else if (allVoices[voice].stage == RELEASE) {
				//audio fades out
				allVoices[voice].level -= releaseStep;

				if (allVoices[voice].level <= 0) {
					allVoices[voice].level = 0;
					allVoices[voice].stage = IDLE;
				}
			}

			//multiplies the amplitude of the wave at the current phase
			//with the ADSR envelope and volume scaling based on velocity
			total += (tableValue * allVoices[voice].level * allVoices[voice].velocity) / 127;


		}
		//adds offset of 2048 because total is -512 to 512 but DAC only accepts 0 to 4095
		//
		total = 2048 + total / 4;

		//prevent clipping
		if (total <= 0) buf[sampleCounter] = 0;
		else if (total >= 4095) buf[sampleCounter] = 4095;
		else buf[sampleCounter] = total;
	}
}

void Synth_AllOff(void){
	for (uint8_t voice = 0; voice < NUM_VOICES; voice++){
		allVoices[voice].stage = IDLE;
		allVoices[voice].level = 0;
	}

}

void Synth_SetADSR(float attackMs, float decayMs, float sustain, float releaseMs){
	attackStep = (attackMs != 0) ? (1.0f / (attackMs * 32)) : (1.0f / 32);
	decayStep = (decayMs != 0) ? ((1.0f - sustain) / (decayMs * 32)) : (1.0f - sustain) / 32;
	releaseStep = (releaseMs != 0) ? (1.0f / (releaseMs * 32)) : (1.0f / 32);
	sustainLevel = sustain;
}
