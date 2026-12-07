/**
 * @file main.c
 * @brief Drone telemetry, battle control and emergency rescue logic.
 */
#include "main.h"
#include "../../Drivers/BSP/B-L4S5I-IOT01/stm32l4s5i_iot01.h"
#include "../../Drivers/BSP/B-L4S5I-IOT01/stm32l4s5i_iot01_accelero.h"
#include "../../Drivers/BSP/B-L4S5I-IOT01/stm32l4s5i_iot01_gyro.h"
#include "../../Drivers/BSP/B-L4S5I-IOT01/stm32l4s5i_iot01_magneto.h"
#include "../../Drivers/BSP/B-L4S5I-IOT01/stm32l4s5i_iot01_tsensor.h"
#include "../../Drivers/BSP/B-L4S5I-IOT01/stm32l4s5i_iot01_psensor.h"
#include "../../Drivers/BSP/B-L4S5I-IOT01/stm32l4s5i_iot01_hsensor.h"
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "keyboard_uart.h"
#include "audio_out.h"
#include "synth.h"
#include "knobs.h"

#define DOUBLE_PRESS_WINDOW_MS 500U
#define BUTTON_DEBOUNCE_MS 50U
#define SENSOR_PERIOD_MS 1000U
#define EMERGENCY_CHECK_MS 100U
#define RESCUE_WINDOW_MS 10000U
#define INVERTED_CONFIRMATION_MS 500U
#define LASER_CHARGE_PER_PRESS 3U
#define LASER_ENERGY_PER_SHOT 5U
#define LASER_MAX_ENERGY 10U

typedef enum { STANDBY_MODE, BATTLE_MODE } DroneMode;
typedef struct {
    float temperature_celsius;
    float pressure_hectopascals;
    float relative_humidity_percent;
    float acceleration_z_meters_per_second_squared;
    float gyroscope_x_degrees_per_second;
    float gyroscope_y_degrees_per_second;
    float gyroscope_z_degrees_per_second;
    float magnetic_field_microteslas;
} DroneTelemetry;

static UART_HandleTypeDef commandCentreUart;
static DroneMode currentDroneMode = STANDBY_MODE;
static uint8_t emergencyActive = 0U; //boolean used to indicate whether Drone is in Last of EE2028 state
static uint8_t laserEnergyTenths = 0U;
static uint32_t emergencyStartMilliseconds = 0U;
static uint32_t lastTelemetryMilliseconds = 0U;
static uint32_t lastOrientationCheckMilliseconds = 0U;
static uint32_t lastLedToggleMilliseconds = 0U;
static uint32_t inversionStartMilliseconds = 0U; //used to ensure drone doesn't randomly switch to upside down due to noise
static uint32_t lastKnobChangeMilliseconds = 0U;
static uint8_t inversionTimerRunning = 0U;

static volatile uint32_t lastButtonInterruptMilliseconds = 0U;
static volatile uint32_t firstButtonPressMilliseconds = 0U;
static volatile uint8_t pendingButtonPresses = 0U;
static uint8_t systemTerminated = 0U;



static void SendMessage(const char *message)
{
    HAL_UART_Transmit(&commandCentreUart, (uint8_t *)message,
                      (uint16_t)strlen(message), 200U);
}


static void ChangeMode(DroneMode newMode)
{
    currentDroneMode = newMode;
    emergencyActive = 0U;
    inversionTimerRunning = 0U;
    lastLedToggleMilliseconds = HAL_GetTick();
    BSP_LED_On(LED2);

    if (newMode == STANDBY_MODE) {
        SendMessage("Entering STANDBY MODE\r\n");
    } else {
        SendMessage("Entering BATTLE MODE\r\n");
    }
}


static void HandleButtonPresses(uint8_t pressCount)
{
    char outputMessage[100];
    if (pressCount == 2U) {
    	//double press in standby -> battle
    	//double press in battle mode with emergency active -> wait for rescue, clear emergency mode
    	//double press in battle -> standby
        if (currentDroneMode == STANDBY_MODE) {
            ChangeMode(BATTLE_MODE);
        } else if (emergencyActive != 0U) {
            emergencyActive = 0U;
            inversionTimerRunning = 0U;
            SendMessage("Rescue successful. Returning to BATTLE MODE\r\n");
        } else {
            ChangeMode(STANDBY_MODE);
        }
    } else if ((pressCount == 1U) && (currentDroneMode == BATTLE_MODE) &&
               (emergencyActive == 0U)) {
    	//single press only matters if drone is in battle and emergency mode
        laserEnergyTenths += LASER_CHARGE_PER_PRESS;
        if (laserEnergyTenths >= LASER_ENERGY_PER_SHOT) {
            laserEnergyTenths -= LASER_ENERGY_PER_SHOT;
            snprintf(outputMessage, sizeof(outputMessage),
                     "Laser fired! Remaining charge: %u/10\r\n", laserEnergyTenths);
        } else {
            snprintf(outputMessage, sizeof(outputMessage),
                     "Laser charging: %u/10\r\n", laserEnergyTenths);
        }
        SendMessage(outputMessage);
    }
}

//the function called during an interrupt
void HAL_GPIO_EXTI_Callback(uint16_t gpioPin)
{
    if (gpioPin != USER_BUTTON_PIN)
        return;

    uint32_t currentMilliseconds = HAL_GetTick();

    // Record the button press
    if (pendingButtonPresses == 0U)
        firstButtonPressMilliseconds = currentMilliseconds;

    pendingButtonPresses++;
    lastButtonInterruptMilliseconds = currentMilliseconds;
}


static void ProcessButtonEvents(uint32_t currentMilliseconds) {
    uint8_t finalButtonPresses = 0U;

    __disable_irq(); //temporarily disables interrupts from interrupting this workflow

    if (pendingButtonPresses >= 2U) {
        // Two presses detected within the time window
        if (lastButtonInterruptMilliseconds - firstButtonPressMilliseconds < DOUBLE_PRESS_WINDOW_MS) {
            finalButtonPresses = 2U;
        }
        else {
            finalButtonPresses = 1U;
        }

        pendingButtonPresses = 0U;
    }
    else if (pendingButtonPresses == 1U && currentMilliseconds - firstButtonPressMilliseconds >= DOUBLE_PRESS_WINDOW_MS) {
        // Only one press detected after 500 ms
        finalButtonPresses = 1U;
        pendingButtonPresses = 0U;
    }

    __enable_irq();

    if (finalButtonPresses != 0U)
        HandleButtonPresses(finalButtonPresses);
}


static DroneTelemetry ReadTelemetry(void)
{
    DroneTelemetry telemetry;
    int16_t accelerationMilligravity[3] = {0};
    int16_t magneticFieldMilligauss[3] = {0};
    float angularVelocityMillidegreesPerSecond[3] = {0};
    BSP_ACCELERO_AccGetXYZ(accelerationMilligravity);
    BSP_GYRO_GetXYZ(angularVelocityMillidegreesPerSecond);
    BSP_MAGNETO_GetXYZ(magneticFieldMilligauss);

    telemetry.temperature_celsius = BSP_TSENSOR_ReadTemp();
    telemetry.pressure_hectopascals = BSP_PSENSOR_ReadPressure();
    telemetry.relative_humidity_percent = BSP_HSENSOR_ReadHumidity();
    telemetry.acceleration_z_meters_per_second_squared =
        accelerationMilligravity[2] * 0.00980665f;

    // LSM6DSL BSP gyroscope values are in millidegrees per second. //
    telemetry.gyroscope_x_degrees_per_second = angularVelocityMillidegreesPerSecond[0] / 1000.0f;
    telemetry.gyroscope_y_degrees_per_second = angularVelocityMillidegreesPerSecond[1] / 1000.0f;
    telemetry.gyroscope_z_degrees_per_second = angularVelocityMillidegreesPerSecond[2] / 1000.0f;

    // 1 milligauss equals 0.1 microtesla. //
    // calculates overall magnitude of magnetic field
    telemetry.magnetic_field_microteslas = 0.1f * sqrtf(
        (float)magneticFieldMilligauss[0] * magneticFieldMilligauss[0] +
        (float)magneticFieldMilligauss[1] * magneticFieldMilligauss[1] +
        (float)magneticFieldMilligauss[2] * magneticFieldMilligauss[2]);

    return telemetry;
}


static void SendStandbyTelemetry(const DroneTelemetry *telemetry) {
    char outputMessage[300];
    int used = 0;

    //snprintf (destination, maxSize, format, values) and returns the numbers of characters to be written

    // Check temperature
    if (telemetry->temperature_celsius < 0 || telemetry->temperature_celsius > 60) {
        used += snprintf(outputMessage + used, sizeof(outputMessage) - used,
                         "T: %.2f C outside limits\r\n",
                         telemetry->temperature_celsius);
    }

    // Check pressure
    if (telemetry->pressure_hectopascals < 800 || telemetry->pressure_hectopascals > 1100) {
        used += snprintf(outputMessage + used, sizeof(outputMessage) - used,
                         "P: %.2f hPa outside limits\r\n",
                         telemetry->pressure_hectopascals);
    }

    // Check humidity
    if (telemetry->relative_humidity_percent < 0 || telemetry->relative_humidity_percent > 100) {
        used += snprintf(outputMessage + used, sizeof(outputMessage) - used,
                         "H: %.2f %% outside limits\r\n",
                         telemetry->relative_humidity_percent);
    }

    // Check Z-axis acceleration, fabsf -> absolute
    if (fabsf(telemetry->acceleration_z_meters_per_second_squared) > 25) {
        used += snprintf(outputMessage + used, sizeof(outputMessage) - used,
                         "A(z): %.2f outside limits\r\n",
                         telemetry->acceleration_z_meters_per_second_squared);
    }

    // Check gyroscope, fabsf -> absolute
    if (fabsf(telemetry->gyroscope_x_degrees_per_second) > 250 ||
        fabsf(telemetry->gyroscope_y_degrees_per_second) > 250 ||
        fabsf(telemetry->gyroscope_z_degrees_per_second) > 250)
    {
        used += snprintf(outputMessage + used, sizeof(outputMessage) - used,
                         "G: outside limits\r\n");
    }

    // Check magnetic field
    if (telemetry->magnetic_field_microteslas < 10 || telemetry->magnetic_field_microteslas > 300) {
        used += snprintf(outputMessage + used, sizeof(outputMessage) - used,
                         "M: %.2f uT outside limits\r\n",
                         telemetry->magnetic_field_microteslas);
    }

    // If any sensor readings are exceeding limits, send warnings
    // else send normal readings
    if (used > 0) {
        SendMessage(outputMessage);
    } else {
        // Otherwise send all sensor readings
    	snprintf(outputMessage, sizeof(outputMessage),
    	         "T: %.2f C, P: %.2f hPa, H: %.2f %%, "
    	         "A: %.2f m/s^2, G: %.2f deg/s, M: %.2f uT\r\n",
    	         telemetry->temperature_celsius,
    	         telemetry->pressure_hectopascals,
    	         telemetry->relative_humidity_percent,
    	         telemetry->acceleration_z_meters_per_second_squared,
    	         telemetry->gyroscope_x_degrees_per_second,
    	         telemetry->magnetic_field_microteslas);

    	SendMessage(outputMessage);
    }
}


static void CheckDroneOrientation(uint32_t currentMilliseconds)
{
    int16_t accelerationMilligravity[3] = {0};
    BSP_ACCELERO_AccGetXYZ(accelerationMilligravity);

    //accelerationMilligravity[2] is z-axis acceleration, <-700 means upside down
    if (accelerationMilligravity[2] < -700) {
        if (inversionTimerRunning == 0U) {
            inversionStartMilliseconds = currentMilliseconds;
            inversionTimerRunning = 1U;
        } else if ((currentMilliseconds - inversionStartMilliseconds) >= INVERTED_CONFIRMATION_MS) {
        	//if drone has been upsidedown for more than 500ms -> drone enters emergency mode
            emergencyActive = 1U;
            emergencyStartMilliseconds = currentMilliseconds;
            inversionTimerRunning = 0U;
            SendMessage("Drone inverted! Awaiting rescue.\r\n");
        }
    //drone is not upside down
    } else {
        inversionTimerRunning = 0U;
    }
}


static void UpdateStatusLed(uint32_t currentMilliseconds)
{
    uint32_t halfPeriodMilliseconds;
    if (currentDroneMode == STANDBY_MODE) {
        BSP_LED_On(LED2);
        return;
    }
    halfPeriodMilliseconds = (emergencyActive != 0U) ? 250U : 500U;
    if ((currentMilliseconds - lastLedToggleMilliseconds) >= halfPeriodMilliseconds) {
        BSP_LED_Toggle(LED2);
        lastLedToggleMilliseconds = currentMilliseconds;
    }
}

void SystemClock_Config(void)
{
	RCC_OscInitTypeDef RCC_OscInitStruct = {0};
	RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

	/** Configure the main internal regulator output voltage
	*/
	__HAL_RCC_PWR_CLK_ENABLE();
	__HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

	/** Initializes the RCC Oscillators according to the specified parameters
	* in the RCC_OscInitTypeDef structure.
	*/
	RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_MSI;
	RCC_OscInitStruct.MSIState = RCC_MSI_ON;
	RCC_OscInitStruct.MSICalibrationValue = 0;
	RCC_OscInitStruct.MSIClockRange = RCC_MSIRANGE_6;
	RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
	RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_MSI;
	RCC_OscInitStruct.PLL.PLLM = 1;
	RCC_OscInitStruct.PLL.PLLN = 40;
	RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV7;
	RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
	RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
	if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
	{
		Error_Handler();
	}

	/** Initializes the CPU, AHB and APB buses clocks
	*/
	RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
								|RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
	RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
	RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
	RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
	RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

	if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
	{
		Error_Handler();
	}
}

int main(void)
{
	//---------------------------------------------------INIT---------------------------------------------------
    HAL_Init();
    SystemClock_Config();
    Synth_Init();
    AudioOut_Init();
    Knobs_Init();
    BSP_LED_Init(LED2);
    BSP_PB_Init(BUTTON_USER, BUTTON_MODE_EXTI);

    //UART init
    commandCentreUart.Instance = USART1;
    commandCentreUart.Init.BaudRate = 115200;
    commandCentreUart.Init.WordLength = UART_WORDLENGTH_8B;
    commandCentreUart.Init.StopBits = UART_STOPBITS_1;
    commandCentreUart.Init.Parity = UART_PARITY_NONE;
    commandCentreUart.Init.Mode = UART_MODE_TX_RX;
    commandCentreUart.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    commandCentreUart.Init.OverSampling = UART_OVERSAMPLING_16;
    BSP_COM_Init(COM1, &commandCentreUart);

    //sensors Init
    if (BSP_ACCELERO_Init() != 0 || BSP_GYRO_Init() != 0 ||
        BSP_MAGNETO_Init() != 0 || BSP_TSENSOR_Init() != 0 ||
        BSP_PSENSOR_Init() != 0 || BSP_HSENSOR_Init() != 0) {
        SendMessage("Sensor initialization failed.\r\n");
        Error_Handler();
    }

    //keyboard init
    if (KeyboardUART_Start(&commandCentreUart) != HAL_OK) {
        Error_Handler();
    }

    //---------------------------------------------------MAIN LOOP---------------------------------------------------
    ChangeMode(STANDBY_MODE);
    lastTelemetryMilliseconds = HAL_GetTick();
    lastOrientationCheckMilliseconds = HAL_GetTick();
    lastKnobChangeMilliseconds = HAL_GetTick();
    static uint8_t previous[128];
    //main loop runs until systemTeminated (when rescue timesout)
    while (systemTerminated == 0U) {
        uint32_t currentMilliseconds = HAL_GetTick();
        ProcessButtonEvents(currentMilliseconds);
        UpdateStatusLed(currentMilliseconds);
        if (emergencyActive != 0U &&
            (currentMilliseconds - emergencyStartMilliseconds) >= RESCUE_WINDOW_MS) {
            SendMessage("Rescue timeout. Drone communication terminated.\r\n");
            systemTerminated = 1U;
            break;
        }
        if (currentDroneMode == BATTLE_MODE && emergencyActive == 0U){
			for (uint8_t noteCount = 0; noteCount < 128; noteCount++){
				if (keyboardActiveNotes[noteCount] == 1 && previous[noteCount] == 0) {
					if (noteCount < 4) Synth_SetWaveform(noteCount);
					else Synth_NoteOn(noteCount, keyboardNoteVelocities[noteCount]);
				}
				if (keyboardActiveNotes[noteCount] == 0 && previous[noteCount] == 1) {
					Synth_NoteOff(noteCount);
				}
				previous[noteCount] = keyboardActiveNotes[noteCount];
			}

        }
        else {
        	Synth_AllOff();
        	 for (uint8_t resetCount = 0; resetCount < 128; resetCount++){
				previous[resetCount] = 0;
        	 }
        }
        if (currentDroneMode == BATTLE_MODE && emergencyActive == 0U &&
            (currentMilliseconds - lastOrientationCheckMilliseconds) >= EMERGENCY_CHECK_MS) {
            lastOrientationCheckMilliseconds = currentMilliseconds;
            CheckDroneOrientation(currentMilliseconds);

        }

        if ((currentMilliseconds - lastKnobChangeMilliseconds) >= 20){
        	lastKnobChangeMilliseconds = currentMilliseconds;
        	Knobs_Update();
        }
        if ((currentMilliseconds - lastTelemetryMilliseconds) >= SENSOR_PERIOD_MS) {
            lastTelemetryMilliseconds = currentMilliseconds;
            if (emergencyActive != 0U) {
                SendMessage("Drone Was Attacked!\r\n");
            } else if (currentDroneMode == STANDBY_MODE) {
                DroneTelemetry latestTelemetry = ReadTelemetry();
                SendStandbyTelemetry(&latestTelemetry);
            }
        }

    }

	//--------------------------------------------------DEINIT--------------------------------------------------
    KeyboardUART_Stop();
    HAL_UART_DeInit(&commandCentreUart);
    BSP_COM_DeInit(COM1, &commandCentreUart);
    BSP_LED_Off(LED2);
    Synth_AllOff();

    __disable_irq();
    while (1) { __WFI(); }
}

void Error_Handler(void)
{
    __disable_irq();
    while (1) { }
}
