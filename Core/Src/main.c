/* USER CODE BEGIN Header */
/*
 * main.c — STM32F103C8T6 Blue Pill
 * 4x stepper A4988/DRV8825 + OLED SSD1306 + buttons
 * TIM2: 10 kHz tick (100 us)
 */
/* USER CODE END Header */
#include "ssd1306.h"
#include "ssd1306_fonts.h"
#include "main.h"
#include <string.h>
#include <string.h>
#include <stdio.h>    // ← dodaj tę linię

/* USER CODE BEGIN Includes */
/* USER CODE END Includes */

/* USER CODE BEGIN PTD */
typedef struct {
    GPIO_TypeDef *step_port; uint16_t step_pin;
    GPIO_TypeDef *dir_port;  uint16_t dir_pin;
    volatile int32_t  steps_left;
    volatile uint32_t interval_ticks;
    volatile uint32_t tick_counter;
    volatile uint8_t  step_high;
    volatile uint8_t  direction;
    volatile uint8_t  active;
} StepperAxis_t;
/* USER CODE END PTD */

/* USER CODE BEGIN PD */
#define AXIS_COUNT          4
#define STEPPER_ENABLE_PORT GPIOA
#define STEPPER_ENABLE_PIN  GPIO_PIN_8
#define STEPPER_ENABLE_ACTIVE() (STEPPER_ENABLE_PORT->BSRR = (uint32_t)STEPPER_ENABLE_PIN << 16U)
#define STEPPER_ENABLE_OFF()    (STEPPER_ENABLE_PORT->BSRR = STEPPER_ENABLE_PIN)
#define STEP_SET(port,pin)  ((port)->BSRR = (pin))
#define STEP_CLR(port,pin)  ((port)->BSRR = (uint32_t)(pin) << 16U)
#define DIR_CW              1
#define DIR_CCW             0
#define TIMER_TICK_HZ       10000U
#define BUTTON_SCAN_DIV     10U
#define OLED_REFRESH_DIV    500U
/* USER CODE END PD */

I2C_HandleTypeDef hi2c1;
TIM_HandleTypeDef htim2;

/* USER CODE BEGIN PV */
StepperAxis_t axis[AXIS_COUNT];
volatile uint32_t g_tick_100us     = 0;
volatile uint8_t  g_flag_buttons   = 0;
volatile uint8_t  g_flag_oled      = 0;
/* USER CODE END PV */

void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM2_Init(void);

/* USER CODE BEGIN PFP */
static void Stepper_Init(void);
static void Stepper_UpdateISR(void);
static void Stepper_SetDir(uint8_t id, uint8_t dir);
static void Stepper_Move(uint8_t id, int32_t steps, uint8_t dir, uint32_t freq_hz);
static void Stepper_Stop(uint8_t id);
static void Stepper_StopAll(void);
static uint8_t Stepper_AnyAxisActive(void);
static void Stepper_UpdateEnable(void);
static void Buttons_Task_1ms(void);
static void OLED_Task_50ms(void);
/* USER CODE END PFP */

/* USER CODE BEGIN 0 */

static void Stepper_Init(void)
{
    axis[0].step_port = GPIOA; axis[0].step_pin = GPIO_PIN_0;
    axis[0].dir_port  = GPIOA; axis[0].dir_pin  = GPIO_PIN_1;
    axis[1].step_port = GPIOA; axis[1].step_pin = GPIO_PIN_2;
    axis[1].dir_port  = GPIOA; axis[1].dir_pin  = GPIO_PIN_3;
    axis[2].step_port = GPIOA; axis[2].step_pin = GPIO_PIN_4;
    axis[2].dir_port  = GPIOA; axis[2].dir_pin  = GPIO_PIN_5;
    axis[3].step_port = GPIOA; axis[3].step_pin = GPIO_PIN_6;
    axis[3].dir_port  = GPIOA; axis[3].dir_pin  = GPIO_PIN_7;

    for (uint8_t i = 0; i < AXIS_COUNT; i++) {
        axis[i].steps_left = axis[i].interval_ticks = axis[i].tick_counter = 0;
        axis[i].step_high  = axis[i].direction = axis[i].active = 0;
        STEP_CLR(axis[i].step_port, axis[i].step_pin);
    }
    STEPPER_ENABLE_OFF();
}

static void Stepper_SetDir(uint8_t id, uint8_t dir)
{
    if (id >= AXIS_COUNT) return;
    axis[id].direction = dir;
    if (dir) axis[id].dir_port->BSRR = axis[id].dir_pin;
    else     axis[id].dir_port->BSRR = (uint32_t)axis[id].dir_pin << 16U;
}

static void Stepper_Move(uint8_t id, int32_t steps, uint8_t dir, uint32_t freq_hz)
{
    if (id >= AXIS_COUNT || steps <= 0 || freq_hz == 0) return;
    uint32_t interval = TIMER_TICK_HZ / freq_hz;
    if (interval == 0) interval = 1;
    __disable_irq();
    Stepper_SetDir(id, dir);
    axis[id].steps_left     = steps;
    axis[id].interval_ticks = interval;
    axis[id].tick_counter   = interval;
    axis[id].step_high      = 0;
    axis[id].active         = 1;
    __enable_irq();
    Stepper_UpdateEnable();
}

static void Stepper_Stop(uint8_t id)
{
    if (id >= AXIS_COUNT) return;
    __disable_irq();
    axis[id].steps_left = axis[id].tick_counter = axis[id].step_high = axis[id].active = 0;
    STEP_CLR(axis[id].step_port, axis[id].step_pin);
    __enable_irq();
    Stepper_UpdateEnable();
}

static void Stepper_StopAll(void)
{
    for (uint8_t i = 0; i < AXIS_COUNT; i++) {
        axis[i].steps_left = axis[i].tick_counter = axis[i].step_high = axis[i].active = 0;
        STEP_CLR(axis[i].step_port, axis[i].step_pin);
    }
    Stepper_UpdateEnable();
}

static uint8_t Stepper_AnyAxisActive(void)
{
    for (uint8_t i = 0; i < AXIS_COUNT; i++) if (axis[i].active) return 1;
    return 0;
}

static void Stepper_UpdateEnable(void)
{
    if (Stepper_AnyAxisActive()) STEPPER_ENABLE_ACTIVE();
    else                         STEPPER_ENABLE_OFF();
}

static void Stepper_UpdateISR(void)
{
    for (uint8_t i = 0; i < AXIS_COUNT; i++) {
        if (!axis[i].active) continue;
        if (axis[i].step_high) {
            STEP_CLR(axis[i].step_port, axis[i].step_pin);
            axis[i].step_high = 0;
            if (axis[i].steps_left > 0) axis[i].steps_left--;
            if (axis[i].steps_left <= 0) { axis[i].active = 0; continue; }
            axis[i].tick_counter = axis[i].interval_ticks;
        } else {
            if (axis[i].tick_counter > 0) axis[i].tick_counter--;
            if (axis[i].tick_counter == 0 && axis[i].steps_left > 0) {
                STEP_SET(axis[i].step_port, axis[i].step_pin);
                axis[i].step_high = 1;
            }
        }
    }
}

static void Buttons_Task_1ms(void)
{
    static uint8_t last[4] = {1,1,1,1};
    static uint8_t cnt[4]  = {0,0,0,0};
    uint16_t pins[4] = {GPIO_PIN_0, GPIO_PIN_1, GPIO_PIN_10, GPIO_PIN_11};
    uint8_t  val[4];

    val[0] = HAL_GPIO_ReadPin(GPIOB, pins[0]);
    val[1] = HAL_GPIO_ReadPin(GPIOB, pins[1]);
    val[2] = HAL_GPIO_ReadPin(GPIOB, pins[2]);
    val[3] = HAL_GPIO_ReadPin(GPIOB, pins[3]);

    for (uint8_t i = 0; i < 4; i++) {
        if (val[i] != last[i]) {
            if (++cnt[i] >= 20) {
                last[i] = val[i]; cnt[i] = 0;
                if (val[i] == GPIO_PIN_RESET)
                    Stepper_Move(i, 400, DIR_CW, 500);
            }
        } else {
            cnt[i] = 0;
        }
    }
}




static void OLED_Task_50ms(void)
{
    char line[22];

    ssd1306_Fill(Black);

    for (uint8_t i = 0; i < AXIS_COUNT; i++) {
        snprintf(line, sizeof(line), "A%d:%s %4ld",
            i + 1,
            axis[i].active ? "RUN " : "STOP",
            axis[i].steps_left);
        ssd1306_SetCursor(0, i * 16);
        ssd1306_WriteString(line, Font_11x18, White);
    }

    //ssd1306_UpdateScreen(&hi2c1);
    ssd1306_UpdateScreen();
}



void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    static uint16_t div_btn  = 0;
    static uint16_t div_oled = 0;
    if (htim->Instance != TIM2) return;

    g_tick_100us++;
    Stepper_UpdateISR();

    if (++div_btn >= BUTTON_SCAN_DIV)  { div_btn  = 0; g_flag_buttons = 1; }
    if (++div_oled >= OLED_REFRESH_DIV){ div_oled  = 0; g_flag_oled    = 1; }
    if (!Stepper_AnyAxisActive()) STEPPER_ENABLE_OFF();
}

/* USER CODE END 0 */

int main(void)
{
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_I2C1_Init();
    MX_TIM2_Init();

    /* USER CODE BEGIN 2 */
    Stepper_Init();
    //ssd1306_Init(&hi2c1);
    ssd1306_Init();
    HAL_TIM_Base_Start_IT(&htim2);
    HAL_Delay(500);
    Stepper_Move(0, 400, DIR_CW, 500);
    /* USER CODE END 2 */

    /* USER CODE BEGIN WHILE */
    while (1)
    {
        if (g_flag_buttons) { g_flag_buttons = 0; Buttons_Task_1ms(); }
        if (g_flag_oled)    { g_flag_oled    = 0; OLED_Task_50ms();   }


        /* USER CODE END WHILE */
        /* USER CODE BEGIN 3 */
    }
    /* USER CODE END 3 */
}

void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
    RCC_OscInitStruct.OscillatorType  = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState        = RCC_HSE_ON;
    RCC_OscInitStruct.HSEPredivValue  = RCC_HSE_PREDIV_DIV1;
    RCC_OscInitStruct.HSIState        = RCC_HSI_ON;
    RCC_OscInitStruct.PLL.PLLState    = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource   = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLMUL     = RCC_PLL_MUL9;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) Error_Handler();
    RCC_ClkInitStruct.ClockType      = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                                      |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK) Error_Handler();
}

static void MX_I2C1_Init(void)
{
    hi2c1.Instance             = I2C1;
    hi2c1.Init.ClockSpeed      = 100000;
    hi2c1.Init.DutyCycle       = I2C_DUTYCYCLE_2;
    hi2c1.Init.OwnAddress1     = 0;
    hi2c1.Init.AddressingMode  = I2C_ADDRESSINGMODE_7BIT;
    hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c1.Init.OwnAddress2     = 0;
    hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c1.Init.NoStretchMode   = I2C_NOSTRETCH_DISABLE;
    if (HAL_I2C_Init(&hi2c1) != HAL_OK) Error_Handler();
}

static void MX_TIM2_Init(void)
{
    TIM_ClockConfigTypeDef sClockSourceConfig = {0};
    TIM_MasterConfigTypeDef sMasterConfig     = {0};
    htim2.Instance               = TIM2;
    htim2.Init.Prescaler         = 71;
    htim2.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim2.Init.Period            = 99;
    htim2.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    if (HAL_TIM_Base_Init(&htim2) != HAL_OK) Error_Handler();
    sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
    if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK) Error_Handler();
    sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
    sMasterConfig.MasterSlaveMode     = TIM_MASTERSLAVEMODE_DISABLE;
    if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK) Error_Handler();
}

static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    /* Włącz zegary */
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();

    /* PA0–PA7: STEP0/DIR0 … STEP3/DIR3 — Output Push-Pull */
    GPIO_InitStruct.Pin   = GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_2|GPIO_PIN_3
                           |GPIO_PIN_4|GPIO_PIN_5|GPIO_PIN_6|GPIO_PIN_7;
    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull  = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
    HAL_GPIO_WritePin(GPIOA, GPIO_InitStruct.Pin, GPIO_PIN_RESET);

    /* PA8: ENABLE — Output Push-Pull, domyślnie HIGH (wyłączony) */
    GPIO_InitStruct.Pin   = GPIO_PIN_8;
    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull  = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_SET);

    /* PB0, PB1, PB10, PB11: przyciski — Input Pull-Up */
    GPIO_InitStruct.Pin   = GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_10|GPIO_PIN_11;
    GPIO_InitStruct.Mode  = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull  = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    /* PC13: wbudowana dioda Blue Pill */
    GPIO_InitStruct.Pin   = GPIO_PIN_13;
    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull  = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
}

/* USER CODE BEGIN 4 */
/* USER CODE END 4 */

void Error_Handler(void)
{
    __disable_irq();
    while (1) {}
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line) {}
#endif
