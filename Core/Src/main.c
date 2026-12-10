
#include "main.h"
#include "cmsis_os.h"
#include <stdio.h>
#include <string.h>
#include <stdint.h>

/* Peripheral handles */
ADC_HandleTypeDef hadc1;
UART_HandleTypeDef huart2;

/* RTOS task handles */
static osThreadId_t heartbeatHandle;
static osThreadId_t sensorHandle;
static osThreadId_t alarmHandle;

/* UART mutex */
static osMutexId_t uartMutex;

/* Shared sensor value */
static volatile uint32_t g_pot_pct = 0;

/* Task attributes */
static const osThreadAttr_t heartbeat_attr = {
    .name = "Heartbeat",
    .stack_size = 256 * 4,
    .priority = osPriorityLow
};

static const osThreadAttr_t sensor_attr = {
    .name = "SensorMonitor",
    .stack_size = 512 * 4,
    .priority = osPriorityNormal
};

static const osThreadAttr_t alarm_attr = {
    .name = "Alarm",
    .stack_size = 512 * 4,
    .priority = osPriorityAboveNormal
};

/* Function prototypes */
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_ADC1_Init(void);

void HeartbeatTask(void *argument);
void SensorMonitorTask(void *argument);
void AlarmTask(void *argument);

/* -----------------------------------------
   UART PRINT FUNCTION WITH MUTEX
   ----------------------------------------- */
static void UART_Print(const char *message)
{
    if (uartMutex != NULL &&
        osKernelGetState() == osKernelRunning)
    {
        if (osMutexAcquire(uartMutex, osWaitForever) == osOK)
        {
            HAL_UART_Transmit(
                &huart2,
                (uint8_t *)message,
                (uint16_t)strlen(message),
                HAL_MAX_DELAY
            );

            osMutexRelease(uartMutex);
        }
    }
    else
    {
        HAL_UART_Transmit(
            &huart2,
            (uint8_t *)message,
            (uint16_t)strlen(message),
            HAL_MAX_DELAY
        );
    }
}

/* -----------------------------------------
   READ POTENTIOMETER ADC
   ----------------------------------------- */
static uint16_t Read_Pot_Raw(void)
{
    uint16_t value = 0;

    if (HAL_ADC_Start(&hadc1) == HAL_OK)
    {
        if (HAL_ADC_PollForConversion(&hadc1, 20) == HAL_OK)
        {
            value = (uint16_t)HAL_ADC_GetValue(&hadc1);
        }

        HAL_ADC_Stop(&hadc1);
    }

    return value;
}

/* -----------------------------------------
   TASK 1: HEARTBEAT LED
   LED1 PA1 NEVER STOPS BLINKING
   ----------------------------------------- */
void HeartbeatTask(void *argument)
{
    (void)argument;

    for (;;)
    {
        HAL_GPIO_TogglePin(GPIOA, led1_Pin);

        osDelay(200);
    }
}

/* -----------------------------------------
   TASK 2: SENSOR MONITOR
   LOG EVERY 250 ms
   ----------------------------------------- */
void SensorMonitorTask(void *argument)
{
    (void)argument;

    char buffer[100];

    for (;;)
    {
        uint16_t raw = Read_Pot_Raw();

        g_pot_pct = ((uint32_t)raw * 100U) / 4095U;

        snprintf(
            buffer,
            sizeof(buffer),
            "[SENSOR t=%lu ms] Pot: %lu%%\r\n",
            (unsigned long)osKernelGetTickCount(),
            (unsigned long)g_pot_pct
        );

        UART_Print(buffer);

        /* Sensor logging continues during alarm */
        osDelay(250);
    }
}

/* -----------------------------------------
   TASK 3: ALARM
   THREE-BEEP SIREN PATTERN
   ----------------------------------------- */
void AlarmTask(void *argument)
{
    (void)argument;

    uint8_t alarm_was_active = 0;

    for (;;)
    {
        if (g_pot_pct > 70U)
        {
            if (alarm_was_active == 0)
            {
                UART_Print(
                    "[ALARM] Threshold exceeded! Siren activated.\r\n"
                );

                alarm_was_active = 1;
            }

            /* Three-beep siren pattern */
            for (int i = 0; i < 3; i++)
            {
                HAL_GPIO_WritePin(
                    GPIOA,
                    buzzer_Pin,
                    GPIO_PIN_SET
                );

                HAL_GPIO_WritePin(
                    GPIOC,
                    rgb_red_Pin,
                    GPIO_PIN_SET
                );

                osDelay(200);

                HAL_GPIO_WritePin(
                    GPIOA,
                    buzzer_Pin,
                    GPIO_PIN_RESET
                );

                HAL_GPIO_WritePin(
                    GPIOC,
                    rgb_red_Pin,
                    GPIO_PIN_RESET
                );

                osDelay(200);
            }

            /* Short pause before repeating the siren */
            osDelay(300);
        }
        else
        {
            HAL_GPIO_WritePin(
                GPIOA,
                buzzer_Pin,
                GPIO_PIN_RESET
            );

            HAL_GPIO_WritePin(
                GPIOC,
                rgb_red_Pin,
                GPIO_PIN_RESET
            );

            if (alarm_was_active == 1)
            {
                UART_Print(
                    "[ALARM] Potentiometer normal. Alarm stopped.\r\n"
                );

                alarm_was_active = 0;
            }

            osDelay(50);
        }
    }
}

/* -----------------------------------------
   CREATE MUTEX AND TASKS
   ----------------------------------------- */
static void App_RTOS_Init(void)
{
    uartMutex = osMutexNew(NULL);

    if (uartMutex == NULL)
    {
        Error_Handler();
    }

    heartbeatHandle = osThreadNew(
        HeartbeatTask,
        NULL,
        &heartbeat_attr
    );

    sensorHandle = osThreadNew(
        SensorMonitorTask,
        NULL,
        &sensor_attr
    );

    alarmHandle = osThreadNew(
        AlarmTask,
        NULL,
        &alarm_attr
    );

    if (heartbeatHandle == NULL ||
        sensorHandle == NULL ||
        alarmHandle == NULL)
    {
        Error_Handler();
    }
}

/* -----------------------------------------
   MAIN FUNCTION
   ----------------------------------------- */
int main(void)
{
    HAL_Init();

    SystemClock_Config();

    MX_GPIO_Init();
    MX_USART2_UART_Init();
    MX_ADC1_Init();

    UART_Print(
        "\r\n========================================\r\n"
    );

    UART_Print(
        "TCE PHASE 4 DAY 2 - MILESTONE 3\r\n"
    );

    UART_Print(
        "FREERTOS MUTEX AND MULTITASKING\r\n"
    );

    UART_Print(
        "========================================\r\n"
    );

    osKernelInitialize();

    App_RTOS_Init();

    osKernelStart();

    while (1)
    {
    }
}

/* -----------------------------------------
   SYSTEM CLOCK CONFIGURATION
   84 MHz
   ----------------------------------------- */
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

    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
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

/* -----------------------------------------
   ADC1 INITIALIZATION
   PA0 - ADC CHANNEL 0
   ----------------------------------------- */
static void MX_ADC1_Init(void)
{
    ADC_ChannelConfTypeDef sConfig = {0};

    hadc1.Instance = ADC1;
    hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
    hadc1.Init.Resolution = ADC_RESOLUTION_12B;
    hadc1.Init.ScanConvMode = DISABLE;
    hadc1.Init.ContinuousConvMode = DISABLE;
    hadc1.Init.DiscontinuousConvMode = DISABLE;
    hadc1.Init.ExternalTrigConvEdge =
        ADC_EXTERNALTRIGCONVEDGE_NONE;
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

/* -----------------------------------------
   USART2 INITIALIZATION
   115200 BAUD
   ----------------------------------------- */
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

/* -----------------------------------------
   GPIO INITIALIZATION
   ----------------------------------------- */
static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOH_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    /* Initial output states */
    HAL_GPIO_WritePin(
        GPIOC,
        rgb_red_Pin | led4_Pin,
        GPIO_PIN_RESET
    );

    HAL_GPIO_WritePin(
        GPIOA,
        led1_Pin | buzzer_Pin,
        GPIO_PIN_RESET
    );

    /* PA0 - potentiometer ADC input */
    GPIO_InitStruct.Pin = GPIO_PIN_0;
    GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* PC13 external interrupt */
    GPIO_InitStruct.Pin = GPIO_PIN_13;
    GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

    /* Red LED and LED4 outputs */
    GPIO_InitStruct.Pin = rgb_red_Pin | led4_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

    /* LED1 and buzzer outputs */
    GPIO_InitStruct.Pin = led1_Pin | buzzer_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    HAL_NVIC_SetPriority(EXTI15_10_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);
}

/* -----------------------------------------
   HAL ERROR HANDLER
   ----------------------------------------- */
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
