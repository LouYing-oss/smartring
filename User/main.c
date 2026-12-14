/* ==========================================================================
 * 中断机制控制 LED 灯的按键（K1）+ 彩虹灯 / K2 控制蜂鸣器
 * 板卡：野火「指南者」STM32F103VET6（本工程 uvprojx 选 STM32F103ZE，HD 系列）
 * 硬件依据：《野火_指南者原理图_2020-05-06》第 2 页（按键 / LED）、第 3 页（蜂鸣器）
 *
 * 引脚与有效电平：
 *   K1   = PA0   经 1K 到按键节点，节点有 4.7K 下拉到 GND、104 电容到 GND，
 *                按键另一端接 3V3  -> 按下为高电平（高有效，上升沿）
 *   K2   = PC13  电路同 K1          -> 按下为高电平（高有效）
 *   BEEP = PA8   经 1K 到 NPN(Q4/S8050) 基极，蜂鸣器另一端接 3V3
 *                -> PA8 = 1 响，PA8 = 0 不响
 *   LED  = 板载共阳 RGB 灯(RGBLED_5MM)：R=PB5、G=PB0、B=PB1，阳极接 3V3
 *                -> 引脚输出低电平点亮、高电平熄灭
 *
 * 行为：按一下 K1，灯在「彩虹流动 / 灭」之间切换一次，松开后状态保持；
 *       按一下 K2，蜂鸣器在「响 / 不响」之间切换一次，松开后状态保持。
 *       两路互相独立；20ms 消抖 + 防连发，按住不会连续触发。
 *
 * ★ 本版新增的中断机制（三处）
 *   1) EXTI0 外部中断：K1(PA0) 上升沿触发，在 EXTI0_IRQHandler 里只置
 *      g_k1_irq 标志并清 EXTI->PR；LED 的切换由主循环在确认电平稳定后执行。
 *      —— 这就是「用中断控制 LED 灯的按键」，不再是纯轮询检测 K1。
 *   2) SysTick 中断：替代原来的轮询 COUNTFLAG。25us 进一次中断，在
 *      SysTick_Handler 里刷新软件 PWM 并累计出 1ms 节拍标志 g_flag_1ms。
 *   3) 中断服务函数写在 main.c 内，覆盖启动文件 startup_stm32f10x_hd.s
 *      中 EXPORT ... [WEAK] 的同名空函数；无需改动 Keil 工程文件。
 *      注意：User\stm32f10x_it.c 未加入本工程，若以后把它加进工程，
 *      需删除其中空的 SysTick_Handler，否则重复定义。
 *   原则：ISR 尽量短，只做「刷 PWM / 置标志 / 清挂起」；消抖计时、状态
 *        切换、蜂鸣器输出、色相计算都放在主循环里做。
 *
 * 彩虹灯：软件 PWM 分别控制 R/G/B 三路亮度，按 HSV 色相环平滑循环
 *         红 -> 黄 -> 绿 -> 青 -> 蓝 -> 品红 -> 红，饱和度/亮度恒为 1。
 *         共阳极，低电平为亮，故占空比 = 输出低电平的时间比例。
 *         64 级 × 25us = 1.6ms 周期（约 625Hz），肉眼无闪烁。
 *         每个 SysTick 中断只用一条 GPIOB->BSRR 写刷新三路
 *         （低半字=置高=灭，高半字=置低=亮）。
 *
 * 实现：全部用寄存器直写，不调用 FWLib 标准外设库函数（零库依赖）。
 *       注：本机 ARMCC 库目录缺 libattrs.map，Keil 直接链接会报 L6366E/L6242E；
 *       工程的 Linker Misc controls 已加入 mc_w.l（Cortex-M3 microlib，随工程放置）。
 * 编码：UTF-8。Keil 中文环境若注释乱码，另存为 ANSI/GBK 即可，不影响编译。
 *
 * 可调参数：RAINBOW_MS 改变颜色流动快慢，TICK_US/PWM_STEPS 改变 PWM 频率，
 *           KEY_DEBOUNCE_MS 改变中断按键的消抖时间。
 * ========================================================================== */

#include "stm32f10x.h"

/* ---------------------------- 可配置参数 ---------------------------- */
#define KEY_DEBOUNCE_MS   20U      /* 按键软件消抖时间（ms） */

#define TICK_US           25U                     /* SysTick 中断周期（us） */
#define TICKS_PER_MS      (1000U / TICK_US)      /* 40 次中断 = 1ms */
#define PWM_STEPS         64U                     /* 软件 PWM 级数，64×25us=1.6ms */
#define PWM_FULL          PWM_STEPS              /* 满占空比（= 常亮） */
#define HUE_MAX           (6U * PWM_STEPS)       /* 6 段色相环，共 384 步 */
#define RAINBOW_MS        8U                     /* 每 8ms 走一色相步，一圈约 3.1s */

/* 按键输入位 */
#define KEY1_BIT          (1UL << 0)    /* PA0  -> EXTI0 外部中断 */
#define KEY2_BIT          (1UL << 13)   /* PC13 -> 1ms 轮询消抖   */
#define EXTI_LINE_K1      (1UL << 0)    /* EXTI0 */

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

/* --------------- ISR 与主循环共享的状态，必须 volatile --------------- */
static volatile uint8_t  g_led_on    = 0U;   /* 灯：0 = 灭，1 = 彩虹流动 */
static volatile uint8_t  g_duty_r    = 0U;   /* 三路当前占空比，ISR 只读 */
static volatile uint8_t  g_duty_g    = 0U;
static volatile uint8_t  g_duty_b    = 0U;
static volatile uint8_t  g_flag_1ms  = 0U;   /* SysTick 产生的 1ms 节拍 */
static volatile uint8_t  g_k1_irq    = 0U;   /* EXTI0 中断事件标志 */
static volatile uint8_t  g_phase     = 0U;   /* 软件 PWM 相位（ISR 内） */
static volatile uint16_t g_tick_cnt  = 0U;   /* 中断计数（ISR 内） */

/* 仅主循环使用 */
static uint16_t g_hue    = 0U;
static uint16_t g_hue_ms = 0U;

/* --------------------- SysTick 中断时基（不再轮询） --------------------- */
static void SysTick_Init(void)
{
    /* 25us 重装值：SystemCoreClock/(1000000/TICK_US) - 1（72MHz 时为 1799） */
    SysTick->LOAD = SystemCoreClock / (1000000UL / TICK_US) - 1UL;
    SysTick->VAL  = 0UL;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk         /* HCLK 作时钟源 */
                  | SysTick_CTRL_TICKINT_Msk            /* 使能 SysTick 中断 */
                  | SysTick_CTRL_ENABLE_Msk;            /* 启动计数器 */
}

/* -------------------- K1 外部中断 EXTI0 初始化 -------------------- */
static void EXTI_K1_Init(void)
{
    /* AFIO 时钟已在 Hardware_Init 中开启 */
    AFIO->EXTICR[0] &= ~0x0000000FUL;        /* EXTI0 输入源 = PA0（0000b = PA） */

    EXTI->RTSR |= EXTI_LINE_K1;               /* 上升沿触发：按下接 3V3 变高 */
    EXTI->FTSR &= ~EXTI_LINE_K1;              /* 不用下降沿 */
    EXTI->PR    = EXTI_LINE_K1;               /* 写 1 清掉可能残留的挂起位 */
    EXTI->IMR  |= EXTI_LINE_K1;               /* 使能 EXTI0 中断（非事件） */

    NVIC_SetPriority(EXTI0_IRQn, 1U);         /* 优先级低于 SysTick */
    NVIC_EnableIRQ(EXTI0_IRQn);               /* 在 NVIC 中使能 EXTI0（IRQ6） */
}

/* ---------------------------- 硬件初始化 ---------------------------- */
static void Hardware_Init(void)
{
    /* 1) 开启 GPIOA / GPIOB / GPIOC / AFIO 时钟（APB2） */
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPBEN
                  | RCC_APB2ENR_IOPCEN | RCC_APB2ENR_AFIOEN;

    /* 2) 按键：PA0 / PC13 浮空输入（外部已有 4.7K 下拉 + 104 电容消抖） */
    GPIOA->CRL = (GPIOA->CRL & ~0x0000000FUL) | 0x00000004UL;   /* PA0  */
    GPIOC->CRH = (GPIOC->CRH & ~0x00F00000UL) | 0x00400000UL;   /* PC13 */

    /* 3) 蜂鸣器：PA8 通用推挽输出 50MHz（MODE=11 CNF=00 -> 0x3） */
    GPIOA->CRH = (GPIOA->CRH & ~0x0000000FUL) | 0x00000003UL;
    BEEP_OFF();                       /* 上电默认不响 */

    /* 4) 灯：PB0 / PB1 / PB5 通用推挽输出 50MHz */
    GPIOB->CRL = (GPIOB->CRL & ~0x00F000FFUL) | 0x00300033UL;
    LED_ALL_OFF();                    /* 上电默认灭 */
}

/* ------------------------------ 按键扫描 ------------------------------ */
/* K2 用：每 1ms 调用一次，纯电平扫描 + 20ms 消抖 + 防连发。 */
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

    if (raw != 0U) {
        if ((k->hold_ms >= KEY_DEBOUNCE_MS) && (k->fired == 0U)) {
            k->fired = 1U;
            event    = 1U;
        }
    } else {
        k->fired = 0U;
    }

    return event;
}

/* K1 用：中断驱动版。只有 EXTI0 中断置了 g_k1_irq（即发生过上升沿），
 * 且随后电平稳定保持 KEY_DEBOUNCE_MS，才产生一次切换事件并消费该标志。
 * 这样既由中断触发，又保留软件消抖与防连发；ISR 里不做延时。 */
static uint8_t Key_Scan_IRQ(KeyState *k, uint8_t raw)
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

    if (raw != 0U) {
        if ((k->hold_ms >= KEY_DEBOUNCE_MS) && (k->fired == 0U)
            && (g_k1_irq != 0U)) {
            k->fired  = 1U;
            g_k1_irq  = 0U;      /* 消费这次中断事件 */
            event     = 1U;
        }
    } else {
        k->fired  = 0U;
        g_k1_irq  = 0U;         /* 松开时清掉残留标志，避免下次误触发 */
    }

    return event;
}

/* ------------------------------ 彩虹色相 ------------------------------ */
/* hue: 0 .. HUE_MAX-1，分 6 段；输出三路占空比 0 .. PWM_FULL。
 * 除以/取模 64 均为常量，编译器会优化成移位与按位与，无除法开销。 */
static void Rainbow_Calc(uint16_t hue, volatile uint8_t *r,
                         volatile uint8_t *g, volatile uint8_t *b)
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

/* ============================== 中断服务函数 ==============================
 * 定义在 main.c 内，覆盖 startup_stm32f10x_hd.s 里 [WEAK] 的同名空函数。
 * ====================================================================== */

/* SysTick 中断：25us 一次。刷新软件 PWM，并累计出 1ms 节拍。 */
void SysTick_Handler(void)
{
    if (g_led_on) {
        uint32_t bsrr = 0UL;
        /* BSRR 高 16 位写 1 -> 输出低 -> 亮；低 16 位写 1 -> 输出高 -> 灭 */
        if (g_phase < g_duty_r) { bsrr |= (LED_R_BIT << 16); } else { bsrr |= LED_R_BIT; }
        if (g_phase < g_duty_g) { bsrr |= (LED_G_BIT << 16); } else { bsrr |= LED_G_BIT; }
        if (g_phase < g_duty_b) { bsrr |= (LED_B_BIT << 16); } else { bsrr |= LED_B_BIT; }
        GPIOB->BSRR = bsrr;
    } else {
        LED_ALL_OFF();
    }

    if (++g_phase >= PWM_STEPS) {
        g_phase = 0U;
    }

    if (++g_tick_cnt >= TICKS_PER_MS) {
        g_tick_cnt = 0U;
        g_flag_1ms = 1U;      /* 主循环据此执行 1ms 任务 */
    }
}

/* EXTI0 外部中断：K1(PA0) 按下瞬间（上升沿）进入。只置标志，不做切换。 */
void EXTI0_IRQHandler(void)
{
    if ((EXTI->PR & EXTI_LINE_K1) != 0UL) {
        EXTI->PR = EXTI_LINE_K1;   /* 写 1 清挂起，否则会反复进入中断 */
        g_k1_irq = 1U;             /* 交给主循环做消抖与 LED 切换 */
    }
}

/* -------------------------------- 主循环 -------------------------------- */
int main(void)
{
    uint8_t beep_on = 0U;      /* 蜂鸣器状态：0 = 不响，1 = 响 */

    Hardware_Init();
    EXTI_K1_Init();
    Rainbow_Calc(g_hue, &g_duty_r, &g_duty_g, &g_duty_b);   /* 起始为红色 */
    SysTick_Init();            /* 最后再开中断，避免初始化未完就进 ISR */

    while (1) {
        if (g_flag_1ms != 0U) {
            g_flag_1ms = 0U;

            /* K1：EXTI0 外部中断控制 LED 灯（彩虹开 / 关） */
            if (Key_Scan_IRQ(&k1, (GPIOA->IDR & KEY1_BIT) ? 1U : 0U)) {
                g_led_on = (uint8_t)(!g_led_on);
            }

            /* K2：仍用 1ms 轮询消抖，控制蜂鸣器响 / 不响 */
            if (Key_Scan(&k2, (GPIOC->IDR & KEY2_BIT) ? 1U : 0U)) {
                beep_on = (uint8_t)(!beep_on);
                if (beep_on) { BEEP_ON(); } else { BEEP_OFF(); }
            }

            /* 灯亮时颜色平滑流动；关灯时保持当前色相 */
            if (g_led_on) {
                if (++g_hue_ms >= RAINBOW_MS) {
                    g_hue_ms = 0U;
                    if (++g_hue >= HUE_MAX) {
                        g_hue = 0U;
                    }
                    Rainbow_Calc(g_hue, &g_duty_r, &g_duty_g, &g_duty_b);
                }
            }
        }
    }
}
