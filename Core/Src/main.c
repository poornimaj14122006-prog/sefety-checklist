
#include "main.h"
#include "cmsis_os.h"
#include <stdio.h>
#include <string.h>
#include <stdint.h>

/* Peripheral handles */
ADC_HandleTypeDef hadc1;
UART_HandleTypeDef huart2;

/* Sensor message */
typedef struct
{
    uint16_t adc_raw;
    uint8_t pot_pct;
    uint32_t timestamp_ms;
} SensorMsg_t;

/* RTOS handles */
static osThreadId_t heartbeatHandle;
static osThreadId_t sensorHandle;
static osThreadId_t telemetryAlarmHandle;
static osThreadId_t emergencyHandle;

static osMessageQueueId_t sensorQueueHandle;
static osMutexId_t uartMutexHandle;
static osSemaphoreId_t estopSemHandle;

/* Shared state */
static volatile uint8_t g_system_muted = 0U;
static volatile uint8_t alarmActive = 0U;

/* Task attributes */
static const osThreadAttr_t heartbeat_attr = {
    .name = "Heartbeat",
    .stack_size = 256 * 4,
    .priority = osPriorityLow
};

static const osThreadAttr_t sensor_attr = {
    .name = "SensorProducer",
    .stack_size = 512 * 4,
    .priority = osPriorityNormal
};

static const osThreadAttr_t telem_attr = {
    .name = "Telemetry",
    .stack_size = 512 * 4,
    .priority = osPriorityAboveNormal
};

static const osThreadAttr_t emergency_attr = {
    .name = "Emergency",
    .stack_size = 512 * 4,
    .priority = osPriorityHigh
};

/* Mutex with priority inheritance */
static const osMutexAttr_t uartMutex_attr = {
    .name = "uartMutex",
    .attr_bits = osMutexPrioInherit
};

/* Pin definitions */
#define LED1_PIN        GPIO_PIN_1
#define BUZZER_PIN      GPIO_PIN_4
#define RED_LED_PIN     GPIO_PIN_0
#define LED4_PIN        GPIO_PIN_1
#define ESTOP_PIN       GPIO_PIN_13

#define ALARM_THRESHOLD 70U

/* Siren timing */
#define BEEP_ON_TIME       120U
#define BEEP_OFF_TIME      120U
#define SIREN_PAUSE_TIME   300U
#define ESTOP_DEBOUNCE_MS  150U

/* Siren states */
typedef enum
{
    SIREN_IDLE = 0,
    SIREN_ON,
    SIREN_OFF,
    SIREN_PAUSE
} SirenState_t;

static SirenState_t sirenState = SIREN_IDLE;
static uint8_t beepCount = 0U;
static uint32_t sirenTimestamp = 0U;

/* Function prototypes */
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_ADC1_Init(void);
static void MX_USART2_UART_Init(void);

static void UART_Print_Safe(const char *message);
static uint16_t Read_Pot_Raw(void);
static void Siren_Update(uint32_t now);

void HeartbeatTask(void *argument);
void SensorProducerTask(void *argument);
void TelemetryAlarmTask(void *argument);
void EmergencyTask(void *argument);
void App_RTOS_Init(void);
void Error_Handler(void);

/* UART protected by mutex */
static void UART_Print_Safe(const char *message)
{
    uint16_t length = (uint16_t)strlen(message);

    if ((osKernelGetState() == osKernelRunning) &&
        (uartMutexHandle != NULL))
    {
        if (osMutexAcquire(uartMutexHandle,
                           osWaitForever) == osOK)
        {
            HAL_UART_Transmit(&huart2,
                              (uint8_t *)message,
                              length,
                              HAL_MAX_DELAY);

            osMutexRelease(uartMutexHandle);
        }
    }
    else
    {
        HAL_UART_Transmit(&huart2,
                          (uint8_t *)message,
                          length,
                          HAL_MAX_DELAY);
    }
}

/* Read potentiometer on PA0 */
static uint16_t Read_Pot_Raw(void)
{
    uint16_t value = 0U;

    if (HAL_ADC_Start(&hadc1) == HAL_OK)
    {
        if (HAL_ADC_PollForConversion(&hadc1, 20U) == HAL_OK)
        {
            value = (uint16_t)HAL_ADC_GetValue(&hadc1);
        }

        HAL_ADC_Stop(&hadc1);
    }

    return value;
}

/* Heartbeat task */
void HeartbeatTask(void *argument)
{
    (void)argument;

    for (;;)
    {
        HAL_GPIO_TogglePin(GPIOA, LED1_PIN);
        osDelay(200U);
    }
}

/* Sensor producer task */
void SensorProducerTask(void *argument)
{
    (void)argument;

    SensorMsg_t msg;

    for (;;)
    {
        msg.adc_raw = Read_Pot_Raw();

        msg.pot_pct = (uint8_t)(
            ((uint32_t)msg.adc_raw * 100U) / 4095U
        );

        msg.timestamp_ms = osKernelGetTickCount();

        (void)osMessageQueuePut(
            sensorQueueHandle,
            &msg,
            0U,
            10U
        );

        osDelay(250U);
    }
}

/* Non-blocking three-beep siren */
static void Siren_Update(uint32_t now)
{
    if (g_system_muted != 0U)
    {
        HAL_GPIO_WritePin(GPIOA, BUZZER_PIN, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOC, RED_LED_PIN, GPIO_PIN_RESET);

        sirenState = SIREN_IDLE;
        beepCount = 0U;
        return;
    }

    if (alarmActive == 0U)
    {
        HAL_GPIO_WritePin(GPIOA, BUZZER_PIN, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOC, RED_LED_PIN, GPIO_PIN_RESET);

        sirenState = SIREN_IDLE;
        beepCount = 0U;
        return;
    }

    switch (sirenState)
    {
        case SIREN_IDLE:

            beepCount = 0U;

            HAL_GPIO_WritePin(GPIOA, BUZZER_PIN, GPIO_PIN_SET);
            HAL_GPIO_WritePin(GPIOC, RED_LED_PIN, GPIO_PIN_SET);

            sirenTimestamp = now;
            sirenState = SIREN_ON;
            break;

        case SIREN_ON:

            if ((uint32_t)(now - sirenTimestamp) >= BEEP_ON_TIME)
            {
                HAL_GPIO_WritePin(GPIOA, BUZZER_PIN, GPIO_PIN_RESET);
                HAL_GPIO_WritePin(GPIOC, RED_LED_PIN, GPIO_PIN_RESET);

                sirenTimestamp = now;
                sirenState = SIREN_OFF;
            }
            break;

        case SIREN_OFF:

            if ((uint32_t)(now - sirenTimestamp) >= BEEP_OFF_TIME)
            {
                beepCount++;

                if (beepCount < 3U)
                {
                    HAL_GPIO_WritePin(GPIOA, BUZZER_PIN, GPIO_PIN_SET);
                    HAL_GPIO_WritePin(GPIOC, RED_LED_PIN, GPIO_PIN_SET);

                    sirenTimestamp = now;
                    sirenState = SIREN_ON;
                }
                else
                {
                    sirenTimestamp = now;
                    sirenState = SIREN_PAUSE;
                }
            }
            break;

        case SIREN_PAUSE:

            if ((uint32_t)(now - sirenTimestamp) >= SIREN_PAUSE_TIME)
            {
                beepCount = 0U;

                HAL_GPIO_WritePin(GPIOA, BUZZER_PIN, GPIO_PIN_SET);
                HAL_GPIO_WritePin(GPIOC, RED_LED_PIN, GPIO_PIN_SET);

                sirenTimestamp = now;
                sirenState = SIREN_ON;
            }
            break;

        default:
            sirenState = SIREN_IDLE;
            break;
    }
}

/* Telemetry and alarm task */
void TelemetryAlarmTask(void *argument)
{
    (void)argument;

    SensorMsg_t rx;
    char buffer[128];

    for (;;)
    {
        if (osMessageQueueGet(sensorQueueHandle,
                              &rx,
                              NULL,
                              10U) == osOK)
        {
            uint32_t freeStack =
                osThreadGetStackSpace(telemetryAlarmHandle);

            snprintf(buffer,
                     sizeof(buffer),
                     "[QUEUE RX t=%lu ms] ADC=%4u | Pot=%3u%% | StackFree=%lu B\r\n",
                     (unsigned long)rx.timestamp_ms,
                     rx.adc_raw,
                     rx.pot_pct,
                     (unsigned long)freeStack);

            UART_Print_Safe(buffer);

            if (rx.pot_pct > ALARM_THRESHOLD)
            {
                if (alarmActive == 0U)
                {
                    alarmActive = 1U;
                    sirenState = SIREN_IDLE;
                    beepCount = 0U;

                    UART_Print_Safe(
                        "[ALARM] Threshold > 70%! Pulsing Buzzer + RGB_RED...\r\n"
                    );
                }
            }
            else
            {
                if (alarmActive != 0U)
                {
                    alarmActive = 0U;
                    sirenState = SIREN_IDLE;
                    beepCount = 0U;

                    UART_Print_Safe(
                        "[ALARM] Potentiometer normal. Alarm stopped.\r\n"
                    );
                }
            }
        }

        Siren_Update(osKernelGetTickCount());
    }
}

/* Emergency stop task */
void EmergencyTask(void *argument)
{
    (void)argument;

    uint32_t last_press_tick = 0U;

    for (;;)
    {
        /* Wait indefinitely; does not consume CPU while idle */
        if (osSemaphoreAcquire(estopSemHandle,
                               osWaitForever) == osOK)
        {
            uint32_t now = osKernelGetTickCount();

            if ((last_press_tick == 0U) ||
                ((uint32_t)(now - last_press_tick) >= ESTOP_DEBOUNCE_MS))
            {
                last_press_tick = now;

                g_system_muted ^= 1U;

                if (g_system_muted != 0U)
                {
                    /* Switch alarm outputs OFF */
                    HAL_GPIO_WritePin(GPIOA, BUZZER_PIN, GPIO_PIN_RESET);
                    HAL_GPIO_WritePin(GPIOC, RED_LED_PIN, GPIO_PIN_RESET);

                    /* LED4 ON means muted */
                    HAL_GPIO_WritePin(GPIOC, LED4_PIN, GPIO_PIN_SET);

                    sirenState = SIREN_IDLE;
                    beepCount = 0U;

                    UART_Print_Safe(
                        "[E-STOP TASK] Semaphore Received! Outputs LOCKED SAFE.\r\n"
                    );
                }
                else
                {
                    HAL_GPIO_WritePin(GPIOC, LED4_PIN, GPIO_PIN_RESET);

                    UART_Print_Safe(
                        "[E-STOP TASK] System ARMED / Resumed.\r\n"
                    );
                }
            }
        }
    }
}

/* RTOS initialization */
void App_RTOS_Init(void)
{
    uartMutexHandle = osMutexNew(&uartMutex_attr);

    estopSemHandle = osSemaphoreNew(1U, 0U, NULL);

    sensorQueueHandle = osMessageQueueNew(
        4U,
        sizeof(SensorMsg_t),
        NULL
    );

    if ((uartMutexHandle == NULL) ||
        (estopSemHandle == NULL) ||
        (sensorQueueHandle == NULL))
    {
        Error_Handler();
    }

    heartbeatHandle = osThreadNew(
        HeartbeatTask, NULL, &heartbeat_attr
    );

    sensorHandle = osThreadNew(
        SensorProducerTask, NULL, &sensor_attr
    );

    telemetryAlarmHandle = osThreadNew(
        TelemetryAlarmTask, NULL, &telem_attr
    );

    emergencyHandle = osThreadNew(
        EmergencyTask, NULL, &emergency_attr
    );

    if ((heartbeatHandle == NULL) ||
        (sensorHandle == NULL) ||
        (telemetryAlarmHandle == NULL) ||
        (emergencyHandle == NULL))
    {
        Error_Handler();
    }
}

/* Main function */
int main(void)
{
    HAL_Init();

    SystemClock_Config();

    MX_GPIO_Init();
    MX_USART2_UART_Init();
    MX_ADC1_Init();

    UART_Print_Safe(
        "\r\n========================================\r\n"
    );

    UART_Print_Safe(
        "STM32 SMART MONITORING SYSTEM\r\n"
    );

    UART_Print_Safe(
        "MILESTONE 2 + 3 + 4 E-STOP\r\n"
    );

    UART_Print_Safe(
        "SYSTEM STARTING...\r\n"
    );

    UART_Print_Safe(
        "========================================\r\n"
    );

    osKernelInitialize();

    App_RTOS_Init();

    osKernelStart();

    while (1)
    {
    }
}

/* System clock: 84 MHz */
void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    __HAL_RCC_PWR_CLK_ENABLE();

    __HAL_PWR_VOLTAGESCALING_CONFIG(
        PWR_REGULATOR_VOLTAGE_SCALE2
    );

    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
    RCC_OscInitStruct.HSIState = RCC_HSI_ON;
    RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;

    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
    RCC_OscInitStruct.PLL.PLLM = 16;
    RCC_OscInitStruct.PLL.PLLN = 336;
    RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
    RCC_OscInitStruct.PLL.PLLQ = 7;

    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
    {
        Error_Handler();
    }

    RCC_ClkInitStruct.ClockType =
        RCC_CLOCKTYPE_HCLK |
        RCC_CLOCKTYPE_SYSCLK |
        RCC_CLOCKTYPE_PCLK1 |
        RCC_CLOCKTYPE_PCLK2;

    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct,
                            FLASH_LATENCY_2) != HAL_OK)
    {
        Error_Handler();
    }
}

/* ADC1: PA0, channel 0 */
static void MX_ADC1_Init(void)
{
    ADC_ChannelConfTypeDef sConfig = {0};

    hadc1.Instance = ADC1;
    hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
    hadc1.Init.Resolution = ADC_RESOLUTION_12B;
    hadc1.Init.ScanConvMode = DISABLE;
    hadc1.Init.ContinuousConvMode = DISABLE;
    hadc1.Init.DiscontinuousConvMode = DISABLE;
    hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
    hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
    hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
    hadc1.Init.NbrOfConversion = 1;
    hadc1.Init.DMAContinuousRequests = DISABLE;
    hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;

    if (HAL_ADC_Init(&hadc1) != HAL_OK)
    {
        Error_Handler();
    }

    sConfig.Channel = ADC_CHANNEL_0;
    sConfig.Rank = 1;
    sConfig.SamplingTime = ADC_SAMPLETIME_84CYCLES;

    if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
    {
        Error_Handler();
    }
}

/* USART2: PA2 TX, PA3 RX, 115200 baud */
static void MX_USART2_UART_Init(void)
{
    huart2.Instance = USART2;
    huart2.Init.BaudRate = 115200;
    huart2.Init.WordLength = UART_WORDLENGTH_8B;
    huart2.Init.StopBits = UART_STOPBITS_1;
    huart2.Init.Parity = UART_PARITY_NONE;
    huart2.Init.Mode = UART_MODE_TX_RX;
    huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart2.Init.OverSampling = UART_OVERSAMPLING_16;

    if (HAL_UART_Init(&huart2) != HAL_OK)
    {
        Error_Handler();
    }
}

/* GPIO initialization */
static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    /* Initial output levels */
    HAL_GPIO_WritePin(GPIOA,
                      LED1_PIN | BUZZER_PIN,
                      GPIO_PIN_RESET);

    HAL_GPIO_WritePin(GPIOC,
                      RED_LED_PIN | LED4_PIN,
                      GPIO_PIN_RESET);

    /* PA0: potentiometer analog input */
    GPIO_InitStruct.Pin = GPIO_PIN_0;
    GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* PA1: heartbeat LED */
    GPIO_InitStruct.Pin = LED1_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* PA4: buzzer */
    GPIO_InitStruct.Pin = BUZZER_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* PC0 and PC1: red LED and muted LED */
    GPIO_InitStruct.Pin = RED_LED_PIN | LED4_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

    /* PC13: NUCLEO-F401RE B1 button, active-high */
    GPIO_InitStruct.Pin = ESTOP_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
    GPIO_InitStruct.Pull = GPIO_PULLDOWN;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

    HAL_NVIC_SetPriority(EXTI15_10_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);
}

/* EXTI callback: PC13 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if ((GPIO_Pin == ESTOP_PIN) &&
        (estopSemHandle != NULL))
    {
        (void)osSemaphoreRelease(estopSemHandle);
    }
}

/* Error handler */
void Error_Handler(void)
{
    __disable_irq();

    while (1)
    {
    }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
    (void)file;
    (void)line;
}
#endif
