/* ==========================================================================
 * K1 控制彩虹灯的亮灭 / K2 控制蜂鸣器的响与不响
 * 板卡：野火「指南者」STM32F103VET6（本工程 uvprojx 选 STM32F103ZE，HD 系列）
 * 硬件依据：《野火_指南者原理图_2020-05-06》第 2 页（按键 / LED）、第 3 页（蜂鸣器）
 *
 * 引脚与有效电平：
 *   K1   = PA0   经 1K 到按键节点，节点有 4.7K 下拉到 GND、104 电容到 GND，
 *                按键另一端接 3V3  -> 按下为高电平（高有效）
 *   K2   = PC13  电路同 K1          -> 按下为高电平（高有效）
 *   BEEP = PA8   经 1K 到 NPN(Q4/S8050) 基极，蜂鸣器另一端接 3V3
 *                -> PA8 = 1 响，PA8 = 0 不响
 *   LED  = 板载共阳 RGB 灯(RGBLED_5MM)：R=PB5、G=PB0、B=PB1，阳极接 3V3
 *                -> 引脚输出低电平点亮、高电平熄灭
 *
 * 行为：按一下 K1，灯在「彩虹流动 / 灭」之间切换一次，松开后状态保持；
 *       按一下 K2，蜂鸣器在「响 / 不响」之间切换一次，松开后状态保持。
 *       两路互相独立，可同时打开；按住不会连续触发（20ms 消抖 + 防连发）。
 *
 * 彩虹灯：用软件 PWM 分别控制 R/G/B 三路亮度，按 HSV 色相环平滑循环
 *         红 -> 黄 -> 绿 -> 青 -> 蓝 -> 品红 -> 红，饱和度/亮度恒为 1。
 *         共阳极，低电平为亮，故占空比 = 输出低电平的时间比例。
 *         关灯时三路全部输出高电平（全灭），并暂停色相推进。
 *
 * 实现：全部用寄存器直写，不调用 FWLib 标准外设库函数（零库依赖）。
 *       时基用 SysTick 轮询 COUNTFLAG 得到 2us，不开中断。
 *       软件 PWM 64 级 × 2us = 128us 周期（约 7.8kHz），肉眼无闪烁。
 *       每个时基只做 3 次比较 + 一次 GPIOB->BSRR 写入（低半字=置高=灭，
 *       高半字=置低=亮）；按键扫描与色相计算降频到每 1ms 一次。
 *       注：本机 ARMCC 库目录缺 libattrs.map，Keil 直接链接会报 L6366E/L6242E；
 *       工程的 Linker Misc controls 已加入 mc_w.l（Cortex-M3 microlib，随工程放置）。
 * 编码：UTF-8。Keil 中文环境若注释乱码，另存为 ANSI/GBK 即可，不影响编译。
 *
 * 可调参数：RAINBOW_MS 改变颜色流动快慢，PWM_STEPS 改变渐变细腻度，
 *           Rainbow_Calc 里把某一路固定为 0 即可去掉该基色。
 * ========================================================================== */

#include "stm32f10x.h"

/* ---------------------------- 可配置参数 ---------------------------- */
#define KEY_DEBOUNCE_MS   20U      /* 按键软件消抖时间（ms） */

#define TICK_US           2U                      /* SysTick 时基步长（us） */
#define TICKS_PER_MS      (1000U / TICK_US)     /* 多少个时基 = 1ms */
#define PWM_STEPS         64U                    /* 软件 PWM 级数，64×2us=128us */
#define PWM_FULL          PWM_STEPS             /* 满占空比（= 常亮） */
#define HUE_MAX           (6U * PWM_STEPS)      /* 6 段色相环，共 384 步 */
#define RAINBOW_MS        8U                    /* 每 8ms 走一色相步，一圈约 3.1s */

/* 按键输入位 */
#define KEY1_BIT          (1UL << 0)    /* PA0  */
#define KEY2_BIT          (1UL << 13)   /* PC13 */

/* 蜂鸣器输出位 */
#define BEEP_BIT          (1UL << 8)    /* PA8  */

/* 灯：共阳 RGB，低电平点亮 */
#define LED_R_BIT         (1UL << 5)   /* PB5 */
#define LED_G_BIT         (1UL << 0)   /* PB0 */
#define LED_B_BIT         (1UL << 1)   /* PB1 */
#define LED_BITS          (LED_R_BIT | LED_G_BIT | LED_B_BIT)

#define BEEP_ON()         (GPIOA->BSRR = BEEP_BIT)   /* PA8 = 1 响 */
#define BEEP_OFF()        (GPIOA->BRR  = BEEP_BIT)   /* PA8 = 0 停 */
#define LED_ALL_OFF()     (GPIOB->BSRR = LED_BITS)   /* 三路输出高 -> 全灭 */
/* -------------------------------------------------------------------- */

/* 按键消抖状态 */
typedef struct {
    uint8_t  last_raw;   /* 上一次读到的原始电平 */
    uint8_t  fired;      /* 本次按住是否已触发，防止连发 */
    uint16_t hold_ms;    /* 当前电平已持续的时间 */
} KeyState;

static KeyState k1, k2;   /* 静态变量自动清零 */

/* --------------------------- SysTick 时基 --------------------------- */
static void SysTick_Init(void)
{
    /* 2us 重装值：SystemCoreClock/(1000000/TICK_US) - 1（72MHz 时为 143） */
    SysTick->LOAD = SystemCoreClock / (1000000UL / TICK_US) - 1UL;
    SysTick->VAL  = 0UL;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk         /* HCLK 作时钟源 */
                  | SysTick_CTRL_ENABLE_Msk;            /* 启动，不使能中断 */
}

static void Delay_Tick(void)
{
    /* 读 CTRL 会清除 COUNTFLAG，等它再次置位即经过一个时基 */
    while ((SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk) == 0UL) {
    }
}

/* ---------------------------- 硬件初始化 ---------------------------- */
static void Hardware_Init(void)
{
    /* 1) 开启 GPIOA / GPIOB / GPIOC / AFIO 时钟（APB2） */
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPBEN
                  | RCC_APB2ENR_IOPCEN | RCC_APB2ENR_AFIOEN;

    /* 2) 按键：PA0 / PC13 浮空输入（外部已有 4.7K 下拉 + 104 电容消抖）
     *    CRL/CRH 中 MODE=00、CNF=01 即 0x4；复位默认就是浮空输入，这里显式写出 */
    GPIOA->CRL = (GPIOA->CRL & ~0x0000000FUL) | 0x00000004UL;   /* PA0  */
    GPIOC->CRH = (GPIOC->CRH & ~0x00F00000UL) | 0x00400000UL;   /* PC13 */

    /* 3) 蜂鸣器：PA8 通用推挽输出 50MHz（MODE=11 CNF=00 -> 0x3） */
    GPIOA->CRH = (GPIOA->CRH & ~0x0000000FUL) | 0x00000003UL;
    BEEP_OFF();                       /* 上电默认不响 */

    /* 4) 灯：PB0 / PB1 / PB5 通用推挽输出 50MHz
     *    PB0 -> CRL[3:0]，PB1 -> CRL[7:4]，PB5 -> CRL[23:20] */
    GPIOB->CRL = (GPIOB->CRL & ~0x00F000FFUL) | 0x00300033UL;
    LED_ALL_OFF();                    /* 上电默认灭 */
}

/* ------------------------------ 按键扫描 ------------------------------ */
/* 每 1ms 调用一次。返回 1 表示检测到一次有效的「按下」事件。
 * 电平变化就重新计时，稳定按下超过消抖时间才触发；按住期间不再重复触发，
 * 松开后复位，因此按一下只切换一次状态。 */
static uint8_t Key_Scan(KeyState *k, uint8_t raw)
{
    uint8_t event = 0U;

    if (raw == k->last_raw) {
        if (k->hold_ms < 0xFFFFU) {
            k->hold_ms++;
        }
    } else {
        k->last_raw = raw;
        k->hold_ms  = 0U;
    }

    if (raw != 0U) {                                  /* 按下：高电平 */
        if ((k->hold_ms >= KEY_DEBOUNCE_MS) && (k->fired == 0U)) {
            k->fired = 1U;
            event    = 1U;
        }
    } else {                                          /* 松开：低电平 */
        k->fired = 0U;
    }

    return event;
}

/* ------------------------------ 彩虹色相 ------------------------------ */
/* hue: 0 .. HUE_MAX-1，分 6 段；输出三路占空比 0 .. PWM_FULL。
 * 除以/取模 64 均为常量，编译器会优化成移位与按位与，无除法开销。 */
static void Rainbow_Calc(uint16_t hue, uint8_t *r, uint8_t *g, uint8_t *b)
{
    uint8_t sector = (uint8_t)(hue >> 6);      /* 0..5  */
    uint8_t frac   = (uint8_t)(hue & 63U);    /* 0..63 */

    switch (sector) {
    case 0:  /* 红 -> 黄 */
        *r = (uint8_t)PWM_FULL;
        *g = frac;
        *b = 0U;
        break;
    case 1:  /* 黄 -> 绿 */
        *r = (uint8_t)(PWM_FULL - frac);
        *g = (uint8_t)PWM_FULL;
        *b = 0U;
        break;
    case 2:  /* 绿 -> 青 */
        *r = 0U;
        *g = (uint8_t)PWM_FULL;
        *b = frac;
        break;
    case 3:  /* 青 -> 蓝 */
        *r = 0U;
        *g = (uint8_t)(PWM_FULL - frac);
        *b = (uint8_t)PWM_FULL;
        break;
    case 4:  /* 蓝 -> 品红 */
        *r = frac;
        *g = 0U;
        *b = (uint8_t)PWM_FULL;
        break;
    default: /* 品红 -> 红 */
        *r = (uint8_t)PWM_FULL;
        *g = 0U;
        *b = (uint8_t)(PWM_FULL - frac);
        break;
    }
}

/* -------------------------------- 主循环 -------------------------------- */
int main(void)
{
    uint8_t  led_on  = 0U;      /* 灯状态：0 = 灭，1 = 彩虹流动 */
    uint8_t  beep_on = 0U;      /* 蜂鸣器状态：0 = 不响，1 = 响 */
    uint8_t  duty_r = 0U, duty_g = 0U, duty_b = 0U;   /* 三路当前占空比 */
    uint8_t  phase  = 0U;      /* 软件 PWM 相位 0..PWM_STEPS-1 */
    uint16_t hue    = 0U;      /* 当前色相 */
    uint16_t hue_ms = 0U;      /* 色相步进计时 */
    uint16_t ms_tick = 0U;     /* 时基累计，满 TICKS_PER_MS 即 1ms */

    Hardware_Init();
    SysTick_Init();
    Rainbow_Calc(hue, &duty_r, &duty_g, &duty_b);   /* 起始为红色 */

    while (1) {
        /* ---- 每个时基（2us）：刷新一次 RGB 口，只用一条 BSRR 写 ---- */
        if (led_on) {
            uint32_t bsrr = 0UL;
            /* BSRR 高 16 位写 1 -> 输出低 -> 亮；低 16 位写 1 -> 输出高 -> 灭 */
            if (phase < duty_r) { bsrr |= (LED_R_BIT << 16); } else { bsrr |= LED_R_BIT; }
            if (phase < duty_g) { bsrr |= (LED_G_BIT << 16); } else { bsrr |= LED_G_BIT; }
            if (phase < duty_b) { bsrr |= (LED_B_BIT << 16); } else { bsrr |= LED_B_BIT; }
            GPIOB->BSRR = bsrr;
        } else {
            LED_ALL_OFF();
        }
        if (++phase >= PWM_STEPS) {
            phase = 0U;
        }

        /* ---- 每 1ms：按键扫描、蜂鸣器、彩虹色相推进 ---- */
        if (++ms_tick >= TICKS_PER_MS) {
            ms_tick = 0U;

            /* K1：切换彩虹灯开 / 关 */
            if (Key_Scan(&k1, (GPIOA->IDR & KEY1_BIT) ? 1U : 0U)) {
                led_on = (uint8_t)(!led_on);
            }

            /* K2：切换蜂鸣器响 / 不响 */
            if (Key_Scan(&k2, (GPIOC->IDR & KEY2_BIT) ? 1U : 0U)) {
                beep_on = (uint8_t)(!beep_on);
                if (beep_on) { BEEP_ON(); } else { BEEP_OFF(); }
            }

            /* 灯亮时颜色平滑流动；关灯时保持当前色相，下次开灯接着走 */
            if (led_on) {
                if (++hue_ms >= RAINBOW_MS) {
                    hue_ms = 0U;
                    if (++hue >= HUE_MAX) {
                        hue = 0U;
                    }
                    Rainbow_Calc(hue, &duty_r, &duty_g, &duty_b);
                }
            }
        }

        Delay_Tick();
    }
}
