#include "stm32f10x.h"

/******************************************************************************
  * K1 / K2 ???????(?? F103 ???)
  *
  * ????:
  *   ?? K1 -> PA0    ?? K2 -> PC13   (??????,????)
  *   ???  -> PA8    (PA8=1 ?????,????;PA8=0 ?)
  *   ??? RGB ??:R=PB5, G=PB0, B=PB1 -> TIM3_CH2/3/4(? TIM3 ?????)
  *
  * ??(??????):  
  *   K1:???????(??????),?????
  *   K2:???????,?????
  *
  * ????:
  *   ?? SysTick ????? 1ms ??(?? COUNTFLAG,????),
  *   ???? 1ms ????????????,???????,
  *   ????????????????,???????
  ******************************************************************************/

/* ============ ?? ============ */
#define KEY1_PORT        GPIOA
#define KEY1_CLK         RCC_APB2Periph_GPIOA
#define KEY1_PIN         GPIO_Pin_0

#define KEY2_PORT        GPIOC
#define KEY2_CLK         RCC_APB2Periph_GPIOC
#define KEY2_PIN         GPIO_Pin_13

#define KEY_ON           1                 /* ??:??? */
#define KEY_OFF          0                 /* ??:??? */
#define KEY_DEBOUNCE_MS  20                /* ???? */
#define KEY_READ(port, pin)  GPIO_ReadInputDataBit(port, pin)

/* ============ ??? ============ */
#define BEEP_PORT        GPIOA
#define BEEP_CLK         RCC_APB2Periph_GPIOA
#define BEEP_PIN         GPIO_Pin_8
#define BEEP_ON()        GPIO_SetBits(BEEP_PORT, BEEP_PIN)
#define BEEP_OFF()       GPIO_ResetBits(BEEP_PORT, BEEP_PIN)

/* ============ ??? ============ */
#define RGB_TIM          TIM3
#define RGB_TIM_CLK      RCC_APB1Periph_TIM3
#define RGB_PWM_PERIOD   255               /* ?? 0~255 */
#define COLOR_HOLD_MS    1000              /* ??????:1 ? */

/* ?? RGB888:{R, G, B},??????(???????,CCR ????) */
static const uint8_t COLOR_TABLE[8][3] =
{
    {255,   0,   0},    /* ? */
    {255, 128,   0},    /* ? */
    {255, 255,   0},    /* ? */
    {  0, 255,   0},    /* ? */
    {  0, 255, 255},    /* ? */
    {  0,   0, 255},    /* ? */
    {128,   0, 255},    /* ? */
    {255, 255, 255}     /* ?(????)*/
};
#define COLOR_COUNT  (sizeof(COLOR_TABLE) / sizeof(COLOR_TABLE[0]))

/* ============ ?? 1ms ?? ============ */
static volatile uint32_t g_ms = 0;

/* ????:??????? + ?? */
typedef struct
{
    uint8_t  last_raw;      /* ??????? */
    uint32_t change_ms;     /* ????????? */
    uint8_t  stable;        /* ????:1=??? */
} Key_TypeDef;

/**
  * @brief  ??? SysTick ?????? 1ms ??(?????)
  */
static void SysTick_Init(void)
{
    SysTick->CTRL &= ~SysTick_CTRL_ENABLE_Msk;          /* ?? SysTick */
    SysTick->LOAD = (SystemCoreClock / 1000) - 1;       /* 1ms ??? */
    SysTick->VAL  = 0;
    /* CLKSOURCE=HCLK,ENABLE=1,TICKINT=0(????,?? COUNTFLAG) */
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;
}

/**
  * @brief  ???? 1ms,???????(??????)
  */
static void Delay_1ms(void)
{
    /* COUNTFLAG ? 1 ????? 1ms;? CTRL ???????? */
    while ((SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk) == 0)
    {
    }
    g_ms++;
}

/**
  * @brief  ??????(? 1ms ????)
  * @param  key  ??????
  * @param  raw  ??????????
  * @retval 1=??????????????;0=?
  */
static uint8_t KEY_Scan(Key_TypeDef *key, uint8_t raw)
{
    uint8_t event = 0;

    if (raw != key->last_raw)
    {
        /* ??????:???????? */
        key->last_raw = raw;
        key->change_ms = g_ms;
    }
    else if ((g_ms - key->change_ms) >= KEY_DEBOUNCE_MS)
    {
        /* ??????????,??????? */
        if ((raw == KEY_ON) && (key->stable == 0))
        {
            key->stable = 1;
            event = 1;                      /* ???:???? */
        }
        else if (raw == KEY_OFF)
        {
            key->stable = 0;                /* ??,???????? */
        }
    }

    return event;
}

/**
  * @brief  ????? GPIO(PA0?PC13 ????,?????)
  */
static void KEY_GPIO_Config(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(KEY1_CLK | KEY2_CLK, ENABLE);

    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_IN_FLOATING;   /* ????,???? */
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;

    GPIO_InitStructure.GPIO_Pin = KEY1_PIN;
    GPIO_Init(KEY1_PORT, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin = KEY2_PIN;
    GPIO_Init(KEY2_PORT, &GPIO_InitStructure);
}

/**
  * @brief  ?????? GPIO(PA8 ????,????)
  */
static void BEEP_GPIO_Config(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(BEEP_CLK, ENABLE);

    GPIO_InitStructure.GPIO_Pin   = BEEP_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(BEEP_PORT, &GPIO_InitStructure);

    BEEP_OFF();
}

/**
  * @brief  ?????? GPIO(PB0/PB1/PB5 ??????)
  */
static void RGB_GPIO_Config(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO, ENABLE);

    /* PB5 ?? TIM3_CH2,???? TIM3 ????? */
    GPIO_PinRemapConfig(GPIO_PartialRemap_TIM3, ENABLE);

    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_5;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &GPIO_InitStructure);
}

/**
  * @brief  ??? TIM3 PWM(72MHz/72=1MHz,?? 256 -> ? 3.9kHz)
  */
static void RGB_TIM3_Config(void)
{
    TIM_TimeBaseInitTypeDef  TIM_TimeBaseStructure;
    TIM_OCInitTypeDef        TIM_OCInitStructure;

    RCC_APB1PeriphClockCmd(RGB_TIM_CLK, ENABLE);

    TIM_TimeBaseStructure.TIM_Prescaler     = 72 - 1;
    TIM_TimeBaseStructure.TIM_CounterMode   = TIM_CounterMode_Up;
    TIM_TimeBaseStructure.TIM_Period        = RGB_PWM_PERIOD;
    TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInit(RGB_TIM, &TIM_TimeBaseStructure);

    /* ????????,?????? Low:CCR ??,?????? */
    TIM_OCStructInit(&TIM_OCInitStructure);
    TIM_OCInitStructure.TIM_OCMode      = TIM_OCMode_PWM1;
    TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
    TIM_OCInitStructure.TIM_Pulse       = 0;
    TIM_OCInitStructure.TIM_OCPolarity  = TIM_OCPolarity_Low;

    TIM_OC2Init(RGB_TIM, &TIM_OCInitStructure);         /* PB5 -> CH2 -> R */
    TIM_OC3Init(RGB_TIM, &TIM_OCInitStructure);         /* PB0 -> CH3 -> G */
    TIM_OC4Init(RGB_TIM, &TIM_OCInitStructure);         /* PB1 -> CH4 -> B */

    TIM_OC2PreloadConfig(RGB_TIM, TIM_OCPreload_Enable);
    TIM_OC3PreloadConfig(RGB_TIM, TIM_OCPreload_Enable);
    TIM_OC4PreloadConfig(RGB_TIM, TIM_OCPreload_Enable);
    TIM_ARRPreloadConfig(RGB_TIM, ENABLE);

    TIM_Cmd(RGB_TIM, ENABLE);
}

/**
  * @brief  ?? RGB ????(0~255)
  */
static void RGB_SetColor(uint8_t r, uint8_t g, uint8_t b)
{
    TIM_SetCompare2(RGB_TIM, r);
    TIM_SetCompare3(RGB_TIM, g);
    TIM_SetCompare4(RGB_TIM, b);
}

int main(void)
{
    static Key_TypeDef key1 = {KEY_OFF, 0, 0};
    static Key_TypeDef key2 = {KEY_OFF, 0, 0};

    uint8_t  led_on  = 0;                   /* ?????:????? */
    uint8_t  beep_on = 0;                   /* ?????:????? */
    uint8_t  color_idx = 0;                 /* ?????? */
    uint32_t last_color_ms = 0;             /* ?????? */

    SysTick_Init();
    KEY_GPIO_Config();
    BEEP_GPIO_Config();
    RGB_GPIO_Config();
    RGB_TIM3_Config();

    RGB_SetColor(0, 0, 0);                  /* ???? */
    BEEP_OFF();                             /* ??????? */

    while (1)
    {
        Delay_1ms();                        /* ?? 1ms ?? */

        /* ---- K1:????? ---- */
        if (KEY_Scan(&key1, KEY_READ(KEY1_PORT, KEY1_PIN)))
        {
            led_on = !led_on;
            if (led_on)
            {
                color_idx = 0;
                last_color_ms = g_ms;
                RGB_SetColor(COLOR_TABLE[0][0], COLOR_TABLE[0][1], COLOR_TABLE[0][2]);
            }
            else
            {
                RGB_SetColor(0, 0, 0);      /* ?? */
            }
        }

        /* ---- K2:????? ---- */
        if (KEY_Scan(&key2, KEY_READ(KEY2_PORT, KEY2_PIN)))
        {
            beep_on = !beep_on;
            if (beep_on)
            {
                BEEP_ON();                  /* ??? */
            }
            else
            {
                BEEP_OFF();                 /* ? */
            }
        }

        /* ---- ???:????????????,???????? ---- */
        if (led_on && ((g_ms - last_color_ms) >= COLOR_HOLD_MS))
        {
            last_color_ms = g_ms;
            color_idx++;
            if (color_idx >= COLOR_COUNT)
            {
                color_idx = 0;
            }
            RGB_SetColor(COLOR_TABLE[color_idx][0],
                         COLOR_TABLE[color_idx][1],
                         COLOR_TABLE[color_idx][2]);
        }
    }
}

/*********************************************END OF FILE**********************/