
#include "main.h"
#include <stdio.h>
#include <string.h>
#include <stdint.h>

/* Peripheral handles */
ADC_HandleTypeDef hadc1;
UART_HandleTypeDef huart2;

/* Pin configuration */
#define POT_PIN             GPIO_PIN_0
#define POT_PORT            GPIOA

#define HEARTBEAT_PIN       GPIO_PIN_1
#define HEARTBEAT_PORT      GPIOA

#define BUZZER_PIN          GPIO_PIN_4
#define BUZZER_PORT         GPIOA

#define LD2_PIN             GPIO_PIN_5
#define LD2_PORT            GPIOA

#define RED_LED_PIN         GPIO_PIN_0
#define RED_LED_PORT        GPIOC

#define MUTE_LED_PIN        GPIO_PIN_1
#define MUTE_LED_PORT       GPIOC

#define BUTTON_PIN          GPIO_PIN_13
#define BUTTON_PORT         GPIOC

/* Variables */
static uint32_t last_led_tick = 0;
static uint32_t last_log_tick = 0;

static uint8_t alarm_muted = 0;
static GPIO_PinState previous_button = GPIO_PIN_RESET;

static char uart_buf[120];

/* Function declarations */
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_ADC1_Init(void);
static void MX_USART2_UART_Init(void);
void Error_Handler(void);

/* Send message through UART */
static void UART_Print(const char *message)
{
    HAL_UART_Transmit(&huart2,
                      (uint8_t *)message,
                      (uint16_t)strlen(message),
                      HAL_MAX_DELAY);
}

/* Read potentiometer */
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

/* Blocking alarm pattern: 3 cycles */
static void Run_Blocking_Alarm(void)
{
    for (int i = 0; i < 3; i++)
    {
        HAL_GPIO_WritePin(BUZZER_PORT, BUZZER_PIN, GPIO_PIN_SET);
        HAL_GPIO_WritePin(RED_LED_PORT, RED_LED_PIN, GPIO_PIN_SET);

        HAL_Delay(250);

        HAL_GPIO_WritePin(BUZZER_PORT, BUZZER_PIN, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(RED_LED_PORT, RED_LED_PIN, GPIO_PIN_RESET);

        HAL_Delay(250);
    }
}

/* Main program */
int main(void)
{
    HAL_Init();

    SystemClock_Config();

    MX_GPIO_Init();
    MX_USART2_UART_Init();
    MX_ADC1_Init();

    UART_Print("\r\n");
    UART_Print("========================================\r\n");
    UART_Print(" TCE PHASE 4 DAY 2 - MILESTONE 1\r\n");
    UART_Print(" BARE-METAL BASELINE\r\n");
    UART_Print("========================================\r\n");
    UART_Print("Potentiometer: PA0\r\n");
    UART_Print("Turn potentiometer above 70% for alarm\r\n");
    UART_Print("Press B1 button to mute/unmute\r\n\r\n");

    previous_button = HAL_GPIO_ReadPin(BUTTON_PORT, BUTTON_PIN);

    while (1)
    {
        uint32_t now = HAL_GetTick();

        /* 1. Read button and toggle mute */
        GPIO_PinState current_button =
            HAL_GPIO_ReadPin(BUTTON_PORT, BUTTON_PIN);

        if ((current_button == GPIO_PIN_SET) &&
            (previous_button == GPIO_PIN_RESET))
        {
            HAL_Delay(30);

            if (HAL_GPIO_ReadPin(BUTTON_PORT, BUTTON_PIN) == GPIO_PIN_SET)
            {
                alarm_muted ^= 1U;

                HAL_GPIO_WritePin(
                    MUTE_LED_PORT,
                    MUTE_LED_PIN,
                    alarm_muted ? GPIO_PIN_SET : GPIO_PIN_RESET
                );

                if (alarm_muted)
                {
                    UART_Print("[BUTTON] Alarm MUTED\r\n");
                }
                else
                {
                    UART_Print("[BUTTON] Alarm UNMUTED\r\n");
                }
            }
        }

        previous_button = current_button;

        /* 2. Heartbeat LEDs: toggle every 200 ms */
        if ((now - last_led_tick) >= 200U)
        {
            last_led_tick = now;

            HAL_GPIO_TogglePin(HEARTBEAT_PORT, HEARTBEAT_PIN);
            HAL_GPIO_TogglePin(LD2_PORT, LD2_PIN);
        }

        /* 3. Read potentiometer every 500 ms */
        if ((now - last_log_tick) >= 500U)
        {
            last_log_tick = now;

            uint16_t raw = Read_Pot_Raw();

            uint32_t percentage =
                ((uint32_t)raw * 100U) / 4095U;

            snprintf(
                uart_buf,
                sizeof(uart_buf),
                "[BAREMETAL t=%lu ms] Pot: %lu%% | Muted: %u\r\n",
                (unsigned long)now,
                (unsigned long)percentage,
                (unsigned int)alarm_muted
            );

            UART_Print(uart_buf);

            /* 4. Alarm condition */
            if ((percentage > 70U) && (alarm_muted == 0U))
            {
                UART_Print("[ALARM] Triggered!\r\n");
                UART_Print("Buzzer and RED LED ON/OFF\r\n");

                Run_Blocking_Alarm();

                UART_Print("[ALARM] Completed\r\n");
            }
        }
    }
}

/* System clock: 84 MHz using HSI */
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
            FLASH_LATENCY_2) != HAL_OK)
    {
        Error_Handler();
    }
}

/* ADC1 initialization: PA0 */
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

/* USART2 initialization: 115200 baud */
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
    __HAL_RCC_GPIOH_CLK_ENABLE();

    /* Set initial output levels */
    HAL_GPIO_WritePin(
        GPIOA,
        HEARTBEAT_PIN | BUZZER_PIN | LD2_PIN,
        GPIO_PIN_RESET
    );

    HAL_GPIO_WritePin(
        GPIOC,
        RED_LED_PIN | MUTE_LED_PIN,
        GPIO_PIN_RESET
    );

    /* PA0: ADC input */
    GPIO_InitStruct.Pin = POT_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(POT_PORT, &GPIO_InitStruct);

    /* PA1, PA4, PA5: outputs */
    GPIO_InitStruct.Pin =
        HEARTBEAT_PIN | BUZZER_PIN | LD2_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* PC0, PC1: outputs */
    GPIO_InitStruct.Pin = RED_LED_PIN | MUTE_LED_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

    /* PC13: onboard B1 button, active HIGH */
    GPIO_InitStruct.Pin = BUTTON_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(BUTTON_PORT, &GPIO_InitStruct);
}

/* Error handler */
void Error_Handler(void)
{
    __disable_irq();

    while (1)
    {
        /* Stop here if a HAL initialization error occurs */
    }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
    (void)file;
    (void)line;
}
#endif
