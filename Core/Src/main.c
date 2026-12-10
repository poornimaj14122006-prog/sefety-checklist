
#include "main.h"
#include "cmsis_os.h"
#include <stdio.h>
#include <string.h>
#include <stdint.h>

/* =====================================================
   PERIPHERAL HANDLES
   ===================================================== */

ADC_HandleTypeDef hadc1;
UART_HandleTypeDef huart2;

/* =====================================================
   SENSOR MESSAGE STRUCTURE
   ===================================================== */

typedef struct
{
    uint16_t adc_raw;
    uint8_t pot_pct;
    uint32_t timestamp_ms;
} SensorMsg_t;

/* =====================================================
   RTOS HANDLES
   ===================================================== */

static osThreadId_t heartbeatHandle;
static osThreadId_t sensorHandle;
static osThreadId_t telemetryAlarmHandle;

static osMessageQueueId_t sensorQueueHandle;
static osMutexId_t uartMutexHandle;

/* =====================================================
   TASK ATTRIBUTES
   ===================================================== */

static const osThreadAttr_t heartbeat_attr = {
    .name = "Heartbeat",
    .stack_size = 256 * 4,
    .priority = (osPriority_t)osPriorityLow
};

static const osThreadAttr_t sensor_attr = {
    .name = "SensorProd",
    .stack_size = 512 * 4,
    .priority = (osPriority_t)osPriorityNormal
};

static const osThreadAttr_t telem_attr = {
    .name = "TelemCons",
    .stack_size = 512 * 4,
    .priority = (osPriority_t)osPriorityAboveNormal
};

static const osMutexAttr_t uartMutex_attr = {
    .name = "uartMutex",
    .attr_bits = osMutexPrioInherit
};

/* =====================================================
   PIN DEFINITIONS
   ===================================================== */

#define LED1_PORT       GPIOA
#define LED1_PIN        GPIO_PIN_1

#define BUZZER_PORT     GPIOA
#define BUZZER_PIN      GPIO_PIN_4

#define RED_LED_PORT    GPIOC
#define RED_LED_PIN     GPIO_PIN_0

#define ALARM_THRESHOLD 70U

/* Siren timing */
#define BEEP_ON_TIME    120U
#define BEEP_OFF_TIME   120U
#define SIREN_PAUSE_TIME 300U

/* =====================================================
   SIREN STATE MACHINE
   ===================================================== */

typedef enum
{
    SIREN_IDLE = 0,
    SIREN_ON,
    SIREN_OFF,
    SIREN_PAUSE
} SirenState_t;

static SirenState_t sirenState = SIREN_IDLE;

static uint8_t beepCount = 0;
static uint8_t alarmActive = 0;

static uint32_t sirenTimestamp = 0;

/* =====================================================
   FUNCTION PROTOTYPES
   ===================================================== */

void SystemClock_Config(void);

static void MX_GPIO_Init(void);
static void MX_ADC1_Init(void);
static void MX_USART2_UART_Init(void);

static void UART_Print_Safe(const char *message);
static uint16_t Read_Pot_Raw(void);

void HeartbeatTask(void *argument);
void SensorProducerTask(void *argument);
void TelemetryAlarmTask(void *argument);

void App_RTOS_Init(void);
void Error_Handler(void);

/* =====================================================
   UART PRINT WITH MUTEX
   ===================================================== */

static void UART_Print_Safe(const char *message)
{
    uint16_t length = (uint16_t)strlen(message);

    if ((osKernelGetState() == osKernelRunning) &&
        (uartMutexHandle != NULL))
    {
        if (osMutexAcquire(
                uartMutexHandle,
                osWaitForever) == osOK)
        {
            HAL_UART_Transmit(
                &huart2,
                (uint8_t *)message,
                length,
                HAL_MAX_DELAY
            );

            osMutexRelease(uartMutexHandle);
        }
    }
    else
    {
        HAL_UART_Transmit(
            &huart2,
            (uint8_t *)message,
            length,
            HAL_MAX_DELAY
        );
    }
}

/* =====================================================
   ADC POTENTIOMETER READING
   PA0 - ADC1 CHANNEL 0
   ===================================================== */

static uint16_t Read_Pot_Raw(void)
{
    uint16_t value = 0;

    if (HAL_ADC_Start(&hadc1) == HAL_OK)
    {
        if (HAL_ADC_PollForConversion(
                &hadc1,
                20) == HAL_OK)
        {
            value = (uint16_t)HAL_ADC_GetValue(&hadc1);
        }

        HAL_ADC_Stop(&hadc1);
    }

    return value;
}

/* =====================================================
   TASK 1: HEARTBEAT LED
   LED1 BLINKS EVERY 200 ms
   ===================================================== */

void HeartbeatTask(void *argument)
{
    (void)argument;

    for (;;)
    {
        HAL_GPIO_TogglePin(
            LED1_PORT,
            LED1_PIN
        );

        osDelay(200);
    }
}

/* =====================================================
   TASK 2: SENSOR PRODUCER
   READS PA0 EVERY 250 ms
   ===================================================== */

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

        /* Send data into message queue */

        (void)osMessageQueuePut(
            sensorQueueHandle,
            &msg,
            0,
            10
        );

        osDelay(250);
    }
}

/* =====================================================
   SIREN UPDATE
   NON-BLOCKING THREE-BEEP PATTERN
   ===================================================== */

static void Siren_Update(uint32_t now)
{
    if (alarmActive == 0U)
    {
        sirenState = SIREN_IDLE;
        beepCount = 0;

        HAL_GPIO_WritePin(
            BUZZER_PORT,
            BUZZER_PIN,
            GPIO_PIN_RESET
        );

        HAL_GPIO_WritePin(
            RED_LED_PORT,
            RED_LED_PIN,
            GPIO_PIN_RESET
        );

        return;
    }

    switch (sirenState)
    {
        case SIREN_IDLE:

            beepCount = 0;

            HAL_GPIO_WritePin(
                BUZZER_PORT,
                BUZZER_PIN,
                GPIO_PIN_SET
            );

            HAL_GPIO_WritePin(
                RED_LED_PORT,
                RED_LED_PIN,
                GPIO_PIN_SET
            );

            sirenTimestamp = now;
            sirenState = SIREN_ON;

            break;

        case SIREN_ON:

            if ((uint32_t)(now - sirenTimestamp)
                >= BEEP_ON_TIME)
            {
                HAL_GPIO_WritePin(
                    BUZZER_PORT,
                    BUZZER_PIN,
                    GPIO_PIN_RESET
                );

                HAL_GPIO_WritePin(
                    RED_LED_PORT,
                    RED_LED_PIN,
                    GPIO_PIN_RESET
                );

                sirenTimestamp = now;
                sirenState = SIREN_OFF;
            }

            break;

        case SIREN_OFF:

            if ((uint32_t)(now - sirenTimestamp)
                >= BEEP_OFF_TIME)
            {
                beepCount++;

                if (beepCount < 3U)
                {
                    HAL_GPIO_WritePin(
                        BUZZER_PORT,
                        BUZZER_PIN,
                        GPIO_PIN_SET
                    );

                    HAL_GPIO_WritePin(
                        RED_LED_PORT,
                        RED_LED_PIN,
                        GPIO_PIN_SET
                    );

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

            if ((uint32_t)(now - sirenTimestamp)
                >= SIREN_PAUSE_TIME)
            {
                beepCount = 0;

                HAL_GPIO_WritePin(
                    BUZZER_PORT,
                    BUZZER_PIN,
                    GPIO_PIN_SET
                );

                HAL_GPIO_WritePin(
                    RED_LED_PORT,
                    RED_LED_PIN,
                    GPIO_PIN_SET
                );

                sirenTimestamp = now;
                sirenState = SIREN_ON;
            }

            break;

        default:

            sirenState = SIREN_IDLE;
            break;
    }
}

/* =====================================================
   TASK 3: TELEMETRY CONSUMER AND ALARM
   ===================================================== */

void TelemetryAlarmTask(void *argument)
{
    (void)argument;

    SensorMsg_t rx;
    char buffer[128];

    for (;;)
    {
        /*
         * Wait for a queue message for up to 10 ms.
         * This gives the siren state machine regular
         * opportunities to update without long delays.
         */

        if (osMessageQueueGet(
                sensorQueueHandle,
                &rx,
                NULL,
                10
            ) == osOK)
        {
            uint32_t free_stk =
                osThreadGetStackSpace(telemetryAlarmHandle);

            snprintf(
                buffer,
                sizeof(buffer),
                "[QUEUE RX t=%lu ms] ADC=%4u | Pot=%3u%% | StackFree=%lu B\r\n",
                (unsigned long)rx.timestamp_ms,
                rx.adc_raw,
                rx.pot_pct,
                (unsigned long)free_stk
            );

            UART_Print_Safe(buffer);

            /* Activate alarm above 70% */

            if (rx.pot_pct > ALARM_THRESHOLD)
            {
                if (alarmActive == 0U)
                {
                    alarmActive = 1U;

                    sirenState = SIREN_IDLE;
                    beepCount = 0;

                    UART_Print_Safe(
                        "[ALARM] Threshold > 70%! Three-beep siren activated.\r\n"
                    );
                }
            }
            else
            {
                if (alarmActive == 1U)
                {
                    alarmActive = 0U;

                    sirenState = SIREN_IDLE;
                    beepCount = 0;

                    UART_Print_Safe(
                        "[ALARM] Potentiometer normal. Siren stopped.\r\n"
                    );
                }
            }
        }

        /* Update siren without blocking sensor logging */

        Siren_Update(osKernelGetTickCount());
    }
}

/* =====================================================
   RTOS INITIALIZATION
   ===================================================== */

void App_RTOS_Init(void)
{
    /* Create UART mutex */

    uartMutexHandle = osMutexNew(&uartMutex_attr);

    if (uartMutexHandle == NULL)
    {
        Error_Handler();
    }

    /* Create message queue with four entries */

    sensorQueueHandle = osMessageQueueNew(
        4,
        sizeof(SensorMsg_t),
        NULL
    );

    if (sensorQueueHandle == NULL)
    {
        Error_Handler();
    }

    /* Create heartbeat task */

    heartbeatHandle = osThreadNew(
        HeartbeatTask,
        NULL,
        &heartbeat_attr
    );

    /* Create sensor producer task */

    sensorHandle = osThreadNew(
        SensorProducerTask,
        NULL,
        &sensor_attr
    );

    /* Create telemetry consumer task */

    telemetryAlarmHandle = osThreadNew(
        TelemetryAlarmTask,
        NULL,
        &telem_attr
    );

    if ((heartbeatHandle == NULL) ||
        (sensorHandle == NULL) ||
        (telemetryAlarmHandle == NULL))
    {
        Error_Handler();
    }
}

/* =====================================================
   MAIN FUNCTION
   ===================================================== */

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
        "TCE PHASE 4 DAY 2 - MILESTONE 3\r\n"
    );

    UART_Print_Safe(
        "FREERTOS QUEUE + MUTEX + ALARM\r\n"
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

/* =====================================================
   SYSTEM CLOCK CONFIGURATION
   84 MHz HSI PLL
   ===================================================== */

void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    __HAL_RCC_PWR_CLK_ENABLE();

    __HAL_PWR_VOLTAGESCALING_CONFIG(
        PWR_REGULATOR_VOLTAGE_SCALE2
    );

    RCC_OscInitStruct.OscillatorType =
        RCC_OSCILLATORTYPE_HSI;

    RCC_OscInitStruct.HSIState = RCC_HSI_ON;

    RCC_OscInitStruct.HSICalibrationValue =
        RCC_HSICALIBRATION_DEFAULT;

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

    RCC_ClkInitStruct.SYSCLKSource =
        RCC_SYSCLKSOURCE_PLLCLK;

    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

    if (HAL_RCC_ClockConfig(
            &RCC_ClkInitStruct,
            FLASH_LATENCY_2
        ) != HAL_OK)
    {
        Error_Handler();
    }
}

/* =====================================================
   ADC1 INITIALIZATION
   PA0 - ADC CHANNEL 0
   ===================================================== */

static void MX_ADC1_Init(void)
{
    ADC_ChannelConfTypeDef sConfig = {0};

    hadc1.Instance = ADC1;

    hadc1.Init.ClockPrescaler =
        ADC_CLOCK_SYNC_PCLK_DIV4;

    hadc1.Init.Resolution = ADC_RESOLUTION_12B;

    hadc1.Init.ScanConvMode = DISABLE;
    hadc1.Init.ContinuousConvMode = DISABLE;
    hadc1.Init.DiscontinuousConvMode = DISABLE;

    hadc1.Init.ExternalTrigConvEdge =
        ADC_EXTERNALTRIGCONVEDGE_NONE;

    hadc1.Init.ExternalTrigConv =
        ADC_SOFTWARE_START;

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

    if (HAL_ADC_ConfigChannel(
            &hadc1,
            &sConfig
        ) != HAL_OK)
    {
        Error_Handler();
    }
}

/* =====================================================
   USART2 INITIALIZATION
   115200 BAUD
   ===================================================== */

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

/* =====================================================
   GPIO INITIALIZATION
   ===================================================== */

static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    /* Initial output states */

    HAL_GPIO_WritePin(
        GPIOA,
        LED1_PIN | BUZZER_PIN,
        GPIO_PIN_RESET
    );

    HAL_GPIO_WritePin(
        GPIOC,
        RED_LED_PIN,
        GPIO_PIN_RESET
    );

    /* PA0 - Potentiometer */

    GPIO_InitStruct.Pin = GPIO_PIN_0;
    GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
    GPIO_InitStruct.Pull = GPIO_NOPULL;

    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* PA1 - Heartbeat LED */

    GPIO_InitStruct.Pin = LED1_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;

    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* PA4 - Buzzer */

    GPIO_InitStruct.Pin = BUZZER_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;

    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* PC0 - Red LED */

    GPIO_InitStruct.Pin = RED_LED_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;

    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);
}

/* =====================================================
   ERROR HANDLER
   ===================================================== */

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
