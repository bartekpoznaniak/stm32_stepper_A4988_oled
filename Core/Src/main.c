/* USER CODE BEGIN Header */
/*
 * main.c — STM32F103C8T6 Blue Pill
 * 3x stepper A4988/DRV8825 + OLED SSD1306 + 3 buttons
 * TIM2: 10 kHz tick (100 us)
 */
/* USER CODE END Header */

#include "ssd1306.h"
#include "ssd1306_fonts.h"
#include "main.h"
#include <stdio.h>
#include <string.h>

/* USER CODE BEGIN PTD */
typedef struct {
    GPIO_TypeDef *step_port;
    uint16_t step_pin;
    GPIO_TypeDef *dir_port;
    uint16_t dir_pin;

    volatile int32_t  steps_left;
    volatile int32_t  position;
    volatile uint32_t interval_ticks;
    volatile uint32_t tick_counter;
    volatile uint8_t  step_high;
    volatile uint8_t  direction;
    volatile uint8_t  active;
} StepperAxis_t;

typedef struct {
    GPIO_TypeDef *port;
    uint16_t pin;
    uint8_t stable_state;
    uint8_t last_raw;
    uint8_t debounce_cnt;
} Button_t;
/* USER CODE END PTD */

/* USER CODE BEGIN PD */
#define AXIS_COUNT              3
#define BUTTON_COUNT            3

#define STEPPER_ENABLE_PORT     GPIOA
#define STEPPER_ENABLE_PIN      GPIO_PIN_8

#define STEPPER_ENABLE_ACTIVE() (STEPPER_ENABLE_PORT->BSRR = (uint32_t)STEPPER_ENABLE_PIN << 16U)
#define STEPPER_ENABLE_OFF()    (STEPPER_ENABLE_PORT->BSRR = STEPPER_ENABLE_PIN)

#define STEP_SET(port,pin)      ((port)->BSRR = (pin))
#define STEP_CLR(port,pin)      ((port)->BSRR = (uint32_t)(pin) << 16U)

#define DIR_CW                  1
#define DIR_CCW                 0

#define TIMER_TICK_HZ           10000U     /* 100 us */
#define BUTTON_SCAN_DIV         10U        /* 1 ms */
#define OLED_REFRESH_DIV        500U       /* 50 ms */
#define BTN_DEBOUNCE_MS         20U

#define DEFAULT_MOVE_STEPS      400
#define DEFAULT_MOVE_FREQ       500
/* USER CODE END PD */

I2C_HandleTypeDef hi2c1;
TIM_HandleTypeDef htim2;

/* USER CODE BEGIN PV */
StepperAxis_t axis[AXIS_COUNT];
Button_t buttons[BUTTON_COUNT];

volatile uint32_t g_tick_100us   = 0;
volatile uint8_t  g_flag_buttons = 0;
volatile uint8_t  g_flag_oled    = 0;
volatile uint8_t last_btn = 255;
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

static void Buttons_Init(void);
static void Buttons_Task_1ms(void);
static void Button_OnPressed(uint8_t btn_id);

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

    for (uint8_t i = 0; i < AXIS_COUNT; i++) {
        axis[i].steps_left     = 0;
        axis[i].position       = 0;
        axis[i].interval_ticks = 0;
        axis[i].tick_counter   = 0;
        axis[i].step_high      = 0;
        axis[i].direction      = DIR_CW;
        axis[i].active         = 0;

        STEP_CLR(axis[i].step_port, axis[i].step_pin);
    }

    STEPPER_ENABLE_OFF();
}

static void Stepper_SetDir(uint8_t id, uint8_t dir)
{
    if (id >= AXIS_COUNT) return;

    axis[id].direction = dir;

    if (dir == DIR_CW) {
        axis[id].dir_port->BSRR = axis[id].dir_pin;
    } else {
        axis[id].dir_port->BSRR = (uint32_t)axis[id].dir_pin << 16U;
    }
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
    axis[id].steps_left   = 0;
    axis[id].tick_counter = 0;
    axis[id].step_high    = 0;
    axis[id].active       = 0;
    STEP_CLR(axis[id].step_port, axis[id].step_pin);
    __enable_irq();

    Stepper_UpdateEnable();
}

static void Stepper_StopAll(void)
{
    __disable_irq();
    for (uint8_t i = 0; i < AXIS_COUNT; i++) {
        axis[i].steps_left   = 0;
        axis[i].tick_counter = 0;
        axis[i].step_high    = 0;
        axis[i].active       = 0;
        STEP_CLR(axis[i].step_port, axis[i].step_pin);
    }
    __enable_irq();

    Stepper_UpdateEnable();
}

static uint8_t Stepper_AnyAxisActive(void)
{
    for (uint8_t i = 0; i < AXIS_COUNT; i++) {
        if (axis[i].active) return 1;
    }
    return 0;
}

static void Stepper_UpdateEnable(void)
{
    if (Stepper_AnyAxisActive()) {
        STEPPER_ENABLE_ACTIVE();
    } else {
        STEPPER_ENABLE_OFF();
    }
}

static void Stepper_UpdateISR(void)
{
    for (uint8_t i = 0; i < AXIS_COUNT; i++) {
        if (!axis[i].active) continue;

        if (axis[i].step_high) {
            STEP_CLR(axis[i].step_port, axis[i].step_pin);
            axis[i].step_high = 0;

            if (axis[i].steps_left > 0) {
                axis[i].steps_left--;

                if (axis[i].direction == DIR_CW) axis[i].position++;
                else                             axis[i].position--;
            }

            if (axis[i].steps_left <= 0) {
                axis[i].active = 0;
                continue;
            }

            axis[i].tick_counter = axis[i].interval_ticks;
        } else {
            if (axis[i].tick_counter > 0) {
                axis[i].tick_counter--;
            }

            if ((axis[i].tick_counter == 0) && (axis[i].steps_left > 0)) {
                STEP_SET(axis[i].step_port, axis[i].step_pin);
                axis[i].step_high = 1;
            }
        }
    }
}

static void Buttons_Init(void)
{
    buttons[0].port = GPIOB; buttons[0].pin = GPIO_PIN_10; /* BTN1 -> AXIS1 */
    buttons[1].port = GPIOB; buttons[1].pin = GPIO_PIN_1;  /* BTN2 -> AXIS2 */
    buttons[2].port = GPIOB; buttons[2].pin = GPIO_PIN_0;  /* BTN3 -> AXIS3 */

    for (uint8_t i = 0; i < BUTTON_COUNT; i++) {
        buttons[i].stable_state = HAL_GPIO_ReadPin(buttons[i].port, buttons[i].pin);
        buttons[i].last_raw      = buttons[i].stable_state;
        buttons[i].debounce_cnt  = 0;
    }
}

static void Button_OnPressed(uint8_t btn_id)
{
    (void)btn_id;

    HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);

    if (axis[0].active) {
        Stepper_Stop(0);
    } else {
        uint8_t dir = (axis[0].direction == DIR_CW) ? DIR_CCW : DIR_CW;
        Stepper_Move(0, 400, dir, 500);
    }
}
//static void Button_OnPressed(uint8_t btn_id)
//{
//    if (btn_id >= BUTTON_COUNT) return;
//
//    HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
//
//    if (axis[btn_id].active) {
//        Stepper_Stop(btn_id);
//    } else {
//        uint8_t dir = (axis[btn_id].direction == DIR_CW) ? DIR_CCW : DIR_CW;
//        Stepper_Move(btn_id, DEFAULT_MOVE_STEPS, dir, DEFAULT_MOVE_FREQ);
//    }
//}

//static void Buttons_Task_1ms(void)
//{
//    for (uint8_t i = 0; i < BUTTON_COUNT; i++) {
//        uint8_t raw = (uint8_t)HAL_GPIO_ReadPin(buttons[i].port, buttons[i].pin);
//
//        if (raw == buttons[i].last_raw) {
//            if (buttons[i].debounce_cnt < BTN_DEBOUNCE_MS) {
//                buttons[i].debounce_cnt++;
//            }
//        } else {
//            buttons[i].debounce_cnt = 0;
//        }
//
//        buttons[i].last_raw = raw;
//
//        if ((buttons[i].debounce_cnt >= BTN_DEBOUNCE_MS) &&
//            (buttons[i].stable_state != raw)) {
//
//            buttons[i].stable_state = raw;
//
//            if (raw == GPIO_PIN_RESET) {
//                Button_OnPressed(i);
//            }
//        }
//    }
//}





static void Buttons_Task_1ms(void)
{
    static uint8_t prev_b10 = 1;
    static uint8_t prev_b1  = 1;
    static uint8_t prev_b0  = 1;

    uint8_t b10 = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_10);
    uint8_t b1  = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_1);
    uint8_t b0  = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_0);

    if ((prev_b10 == 1) && (b10 == 0)) {
        last_btn = 10;
        HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
        Stepper_Move(0, 400, DIR_CW, 500);
    }

    if ((prev_b1 == 1) && (b1 == 0)) {
        last_btn = 1;
        HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
        Stepper_Move(0, 400, DIR_CW, 500);
    }

    if ((prev_b0 == 1) && (b0 == 0)) {
        last_btn = 0;
        HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
        Stepper_Move(0, 400, DIR_CW, 500);
    }

    prev_b10 = b10;
    prev_b1  = b1;
    prev_b0  = b0;
}
//static void Buttons_Task_1ms(void)
//{
//    static uint8_t stable[3]   = {1,1,1};
//    static uint8_t last_raw[3] = {1,1,1};
//    static uint8_t cnt[3]      = {0,0,0};
//
//    const uint16_t pins[3] = {GPIO_PIN_10, GPIO_PIN_1, GPIO_PIN_0};
//
//    for (uint8_t i = 0; i < 3; i++) {
//        uint8_t raw = (uint8_t)HAL_GPIO_ReadPin(GPIOB, pins[i]);
//
//        if (raw == last_raw[i]) {
//            if (cnt[i] < BTN_DEBOUNCE_MS) cnt[i]++;
//        } else {
//            cnt[i] = 0;
//        }
//
//        last_raw[i] = raw;
//
//        if ((cnt[i] >= BTN_DEBOUNCE_MS) && (stable[i] != raw)) {
//            stable[i] = raw;
//
//            if (raw == GPIO_PIN_RESET) {
//                HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
//
//                if (axis[0].active) {
//                    Stepper_Stop(0);
//                } else {
//                    uint8_t dir = (axis[0].direction == DIR_CW) ? DIR_CCW : DIR_CW;
//                    Stepper_Move(0, 400, dir, 500);
//                }
//            }
//        }
//    }
//}


//static void Buttons_Task_1ms(void)
//{
//    static uint8_t stable[3]   = {1,1,1};
//    static uint8_t last_raw[3] = {1,1,1};
//    static uint8_t cnt[3]      = {0,0,0};
//
//    const uint16_t pins[3] = {GPIO_PIN_10, GPIO_PIN_1, GPIO_PIN_0};
//
//    for (uint8_t i = 0; i < 3; i++) {
//        uint8_t raw = (uint8_t)HAL_GPIO_ReadPin(GPIOB, pins[i]);
//
//        if (raw == last_raw[i]) {
//            if (cnt[i] < BTN_DEBOUNCE_MS) cnt[i]++;
//        } else {
//            cnt[i] = 0;
//        }
//
//        last_raw[i] = raw;
//
//        if ((cnt[i] >= BTN_DEBOUNCE_MS) && (stable[i] != raw)) {
//            stable[i] = raw;
//
//            if (raw == GPIO_PIN_RESET) {
//                HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
//
//                if (axis[0].active) {
//                    Stepper_Stop(0);
//                } else {
//                    uint8_t dir = (axis[0].direction == DIR_CW) ? DIR_CCW : DIR_CW;
//                    Stepper_Move(0, 400, dir, 500);
//                }
//            }
//        }
//    }
//}

//
//static void Buttons_Task_1ms(void)
//{
//    static uint8_t stable[3] = {1,1,1};
//    static uint8_t last_raw[3] = {1,1,1};
//   // static uint8_t_cnt[3] = {0,0,0};
//    static uint8_t cnt[3] = {0,0,0};
//    uint8_t raw;
//
//    for (uint8_t i = 0; i < 3; i++) {
//        raw = (uint8_t)HAL_GPIO_ReadPin(buttons[i].port, buttons[i].pin);
//
//        // Diagnostyka: przełącz diodę za każdym razem, gdy odczytujemy przycisk
//        HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
//
//        if (raw == last_raw[i]) {
//            if (cnt[i] < BTN_DEBOUNCE_MS) cnt[i]++;
//        } else {
//            cnt[i] = 0;
//        }
//
//        last_raw[i] = raw;
//
//        if ((cnt[i] >= BTN_DEBOUNCE_MS) && (stable[i] != raw)) {
//            stable[i] = raw;
//
//            if (raw == GPIO_PIN_RESET) {
//                HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
//                HAL_Delay(100);
//                HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
//
//                if (axis[i].active) {
//                    Stepper_Stop(i);
//                } else {
//                    uint8_t dir = (axis[i].direction == DIR_CW) ? DIR_CCW : DIR_CW;
//                    Stepper_Move(i, 400, dir, 500);
//                }
//            }
//        }
//    }
//}
//
//
//


static void OLED_Task_50ms(void)
{
    char line[32];

    ssd1306_Fill(Black);

    snprintf(line, sizeof(line), "PB10:%d PB1:%d",
             HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_10),
             HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_1));
    ssd1306_SetCursor(0, 0);
    ssd1306_WriteString(line, Font_7x10, White);

    snprintf(line, sizeof(line), "PB0:%d LAST:%d",
             HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_0),
             last_btn);
    ssd1306_SetCursor(0, 16);
    ssd1306_WriteString(line, Font_7x10, White);

    snprintf(line, sizeof(line), "A1:%ld",
             axis[0].steps_left);
    ssd1306_SetCursor(0, 32);
    ssd1306_WriteString(line, Font_7x10, White);

    ssd1306_UpdateScreen();
}

//static void OLED_Task_50ms(void)
//{
//    char line[32];
//
//    ssd1306_Fill(Black);
//
//    snprintf(line, sizeof(line), "PB10:%d", HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_10));
//    ssd1306_SetCursor(0, 0);
//    ssd1306_WriteString(line, Font_7x10, White);
//
//    snprintf(line, sizeof(line), "PB1 :%d", HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_1));
//    ssd1306_SetCursor(0, 16);
//    ssd1306_WriteString(line, Font_7x10, White);
//
//    snprintf(line, sizeof(line), "PB0 :%d", HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_0));
//    ssd1306_SetCursor(0, 32);
//    ssd1306_WriteString(line, Font_7x10, White);
//
//    ssd1306_UpdateScreen();
//}


//static void OLED_Task_50ms(void)
//{
//    char line[32];
//
//    ssd1306_Fill(Black);
//
//    snprintf(line, sizeof(line), "B10:%d B1:%d B0:%d",
//             HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_10),
//             HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_1),
//             HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_0));
//    ssd1306_SetCursor(0, 0);
//    ssd1306_WriteString(line, Font_7x10, White);
//
//    snprintf(line, sizeof(line), "A1:%s %4ld",
//             axis[0].active ? "RUN " : "STOP",
//             axis[0].steps_left);
//    ssd1306_SetCursor(0, 16);
//    ssd1306_WriteString(line, Font_7x10, White);
//
//    ssd1306_UpdateScreen();
//}

//static void OLED_Task_50ms(void)
//{
//    char line[24];
//
//    ssd1306_Fill(Black);
//
//    for (uint8_t i = 0; i < AXIS_COUNT; i++) {
//        snprintf(line, sizeof(line), "A%d %s %5ld",
//                 i + 1,
//                 axis[i].active ? "RUN " : "STOP",
//                 axis[i].position);
//        ssd1306_SetCursor(0, i * 16);
//        ssd1306_WriteString(line, Font_7x10, White);
//    }
//
//    snprintf(line, sizeof(line), "EN:%s T:%lu",
//             Stepper_AnyAxisActive() ? "ON " : "OFF",
//             g_tick_100us / 10UL);
//    ssd1306_SetCursor(0, 54);
//    ssd1306_WriteString(line, Font_6x8, White);
//
//    ssd1306_UpdateScreen();
//}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    static uint16_t div_btn  = 0;
    static uint16_t div_oled = 0;

    if (htim->Instance != TIM2) return;

    g_tick_100us++;
    Stepper_UpdateISR();

    if (++div_btn >= BUTTON_SCAN_DIV) {
        div_btn = 0;
        g_flag_buttons = 1;
    }

    if (++div_oled >= OLED_REFRESH_DIV) {
        div_oled = 0;
        g_flag_oled = 1;
    }

    if (!Stepper_AnyAxisActive()) {
        STEPPER_ENABLE_OFF();
    }
}

/* USER CODE END 0 */

int main(void)
{
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_I2C1_Init();
    MX_TIM2_Init();

    Stepper_Init();
    Buttons_Init();

    ssd1306_Init();
    ssd1306_Fill(Black);
    ssd1306_SetCursor(0, 0);
    ssd1306_WriteString("TEST A1", Font_11x18, White);
    ssd1306_UpdateScreen();

    HAL_TIM_Base_Start_IT(&htim2);
    HAL_Delay(500);

    Stepper_Move(0, 400, DIR_CW, 500);

    while (1)
    {
        ssd1306_Fill(Black);

        uint8_t b10 = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_10);
        uint8_t b1  = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_1);
        uint8_t b0  = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_0);

        if (b10 == GPIO_PIN_RESET)
        {
            HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
            ssd1306_SetCursor(0, 0);
            ssd1306_WriteString("B10: PRESSED", Font_7x10, White);
            ssd1306_SetCursor(0, 16);
            ssd1306_WriteString("MOVE FROM B10", Font_7x10, White);
            ssd1306_UpdateScreen();

            Stepper_Move(0, 4000, DIR_CW, 1100);
            HAL_Delay(300);
        }
        else if (b1 == GPIO_PIN_RESET)
        {
            HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
            ssd1306_SetCursor(0, 0);
            ssd1306_WriteString("B1: PRESSED", Font_7x10, White);
            ssd1306_SetCursor(0, 16);
            ssd1306_WriteString("MOVE FROM B1", Font_7x10, White);
            ssd1306_UpdateScreen();

            Stepper_Move(0, 4000, DIR_CCW, 1000);
            HAL_Delay(300);
        }
        else if (b0 == GPIO_PIN_RESET)
        {
            HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
            ssd1306_SetCursor(0, 0);
            ssd1306_WriteString("B0: PRESSED", Font_7x10, White);
            ssd1306_SetCursor(0, 16);
            ssd1306_WriteString("MOVE FROM B0", Font_7x10, White);
            ssd1306_UpdateScreen();

            Stepper_Move(0, 400, DIR_CW, 500);
            HAL_Delay(300);
        }
        else
        {
            HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);

            ssd1306_SetCursor(0, 0);
            ssd1306_WriteString("NO BUTTON", Font_7x10, White);
            ssd1306_SetCursor(0, 16);
            ssd1306_WriteString("WAIT...", Font_7x10, White);
            ssd1306_UpdateScreen();
        }
    }



//    while (1)
//    {
//        ssd1306_Fill(Black);
//
//        if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_10) == GPIO_PIN_RESET)
//        {
//            HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
//
//            ssd1306_SetCursor(0, 0);
//            ssd1306_WriteString("B10: PRESSED", Font_7x10, White);
//            ssd1306_SetCursor(0, 16);
//            ssd1306_WriteString("AXIS1 MOVE", Font_7x10, White);
//            ssd1306_UpdateScreen();
//
//            Stepper_Move(0, 400, DIR_CW, 500);
//            HAL_Delay(300);
//        }
//        else
//        {
//            HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
//
//            ssd1306_SetCursor(0, 0);
//            ssd1306_WriteString("B10: RELEASED", Font_7x10, White);
//            ssd1306_SetCursor(0, 16);
//            ssd1306_WriteString("WAIT...", Font_7x10, White);
//            ssd1306_UpdateScreen();
//        }
//    }

//    while (1)
//    {
//        if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_10) == GPIO_PIN_RESET)
//        {
//            HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET); // LED ON na Blue Pill
//            Stepper_Move(0, 400, DIR_CW, 500);
//            HAL_Delay(300);
//        }
//        else
//        {
//            HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);   // LED OFF
//        }
//    }

//    while (1)
//    {
//        if (g_flag_buttons) {
//            g_flag_buttons = 0;
//            Buttons_Task_1ms();
//        }
//
//        if (g_flag_oled) {
//            g_flag_oled = 0;
//            OLED_Task_50ms();
//        }
//    }
}
void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState = RCC_HSE_ON;
    RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
    RCC_OscInitStruct.HSIState = RCC_HSI_ON;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) Error_Handler();

    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                                | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK) Error_Handler();
}

static void MX_I2C1_Init(void)
{
    hi2c1.Instance = I2C1;
    hi2c1.Init.ClockSpeed = 100000;
    hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
    hi2c1.Init.OwnAddress1 = 0;
    hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c1.Init.OwnAddress2 = 0;
    hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
    if (HAL_I2C_Init(&hi2c1) != HAL_OK) Error_Handler();
}

static void MX_TIM2_Init(void)
{
    TIM_ClockConfigTypeDef sClockSourceConfig = {0};
    TIM_MasterConfigTypeDef sMasterConfig = {0};

    htim2.Instance = TIM2;
    htim2.Init.Prescaler = 71;
    htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim2.Init.Period = 99;
    htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    if (HAL_TIM_Base_Init(&htim2) != HAL_OK) Error_Handler();

    sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
    if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK) Error_Handler();

    sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
    sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
    if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK) Error_Handler();
}

static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();

    /* PA0..PA5 = STEP/DIR dla 3 osi */
    GPIO_InitStruct.Pin = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 |
                          GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
    HAL_GPIO_WritePin(GPIOA, GPIO_InitStruct.Pin, GPIO_PIN_RESET);

    /* PA8 = ENABLE */
    GPIO_InitStruct.Pin = GPIO_PIN_8;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_SET);

    /* PB10, PB1, PB0 = przyciski */
    GPIO_InitStruct.Pin = GPIO_PIN_10 | GPIO_PIN_1 | GPIO_PIN_0;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    /* PC13 = LED */
    GPIO_InitStruct.Pin = GPIO_PIN_13;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
}

void Error_Handler(void)
{
    __disable_irq();
    while (1) {}
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line) {}
#endif
