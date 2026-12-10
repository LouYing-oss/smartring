/* ==========================================================================
 * 【存档副本】第一版作业：K1 控制灯亮灭 / K2 控制蜂鸣器响与不响（白光版）
 * 本文件仅作源码留档，**不要加入 Keil 工程参与编译**（否则会与 main.c
 * 重复定义 main 函数）。需要编译时，把内容复制回 User\main.c 即可。
 *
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
 * 行为：按一下 K1，灯在「亮(白光)/灭」之间切换一次，松开后状态保持；
 *       按一下 K2，蜂鸣器在「响/不响」之间切换一次，松开后状态保持。
 *       两路互相独立，可同时打开；按住不会连续触发（20ms 消抖 + 防连发）。
 *
 * 实现：全部用寄存器直写，不调用 FWLib 标准外设库函数（零库依赖）。
 *       时基用 SysTick 轮询 COUNTFLAG 得到 1ms，不开中断。
 *       注：本机 ARMCC 库目录缺 libattrs.map，Keil 直接链接会报 L6366E/L6242E；
 *       工程的 Linker Misc controls 已加入 mc_w.l（Cortex-M3 microlib，随工程放置）。
 * 编码：UTF-8。Keil 中文环境若注释乱码，另存为 ANSI/GBK 即可，不影响编译。
 *
 * 附：若需要「按住亮、松开灭」的点动效果，把下面主循环里的 Key_Scan 调用
 *     换成直接读 GPIOA->IDR / GPIOC->IDR 判断电平即可。
 * ========================================================================== */

#include "stm32f10x.h"

/* ---------------------------- 可配置参数 ---------------------------- */
#define KEY_DEBOUNCE_MS   20U      /* 按键软件消抖时间（ms） */

/* 按键输入位 */
#define KEY1_BIT          (1UL << 0)    /* PA0  */
#define KEY2_BIT          (1UL << 13)   /* PC13 */

/* 蜂鸣器输出位 */
#define BEEP_BIT          (1UL << 8)    /* PA8  */

/* 灯：共阳 RGB，低电平点亮；三路全亮呈白光，改成单个位即可只亮某一种颜色 */
#define LED_BITS          ((1UL << 5) | (1UL << 0) | (1UL << 1))  /* PB5 PB0 PB1 */

#define BEEP_ON()         (GPIOA->BSRR = BEEP_BIT)   /* PA8 = 1 响 */
#define BEEP_OFF()        (GPIOA->BRR  = BEEP_BIT)   /* PA8 = 0 停 */
#define LED_ON()          (GPIOB->BRR  = LED_BITS)   /* 输出低 -> 亮 */
#define LED_OFF()         (GPIOB->BSRR = LED_BITS)   /* 输出高 -> 灭 */
/* -------------------------------------------------------------------- */

/* 按键消抖状态 */
typedef struct {
    uint8_t  last_raw;   /* 上一次读到的原始电平 */
    uint8_t  fired;      /* 本次按住是否已触发，防止连发 */
    uint16_t hold_ms;    /* 当前电平已持续的时间 */
} KeyState;

static KeyState k1, k2;   /* 静态变量自动清零 */

/* ------------------------------ 1ms 时基 ------------------------------ */
static void SysTick_Init(void)
{
    SysTick->LOAD = SystemCoreClock / 1000UL - 1UL;   /* 1ms 重装值 */
    SysTick->VAL  = 0UL;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk         /* HCLK 作时钟源 */
                  | SysTick_CTRL_ENABLE_Msk;            /* 启动，不使能中断 */
}

static void Delay_1ms(void)
{
    /* 读 CTRL 会清除 COUNTFLAG，等它再次置位即经过 1ms */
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
    LED_OFF();                        /* 上电默认灭 */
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

/* -------------------------------- 主循环 -------------------------------- */
int main(void)
{
    uint8_t led_on  = 0U;      /* 灯状态：0 = 灭，1 = 亮 */
    uint8_t beep_on = 0U;      /* 蜂鸣器状态：0 = 不响，1 = 响 */

    Hardware_Init();
    SysTick_Init();

    while (1) {
        /* K1：切换灯亮 / 灭 */
        if (Key_Scan(&k1, (GPIOA->IDR & KEY1_BIT) ? 1U : 0U)) {
            led_on = (uint8_t)(!led_on);
        }

        /* K2：切换蜂鸣器响 / 不响 */
        if (Key_Scan(&k2, (GPIOC->IDR & KEY2_BIT) ? 1U : 0U)) {
            beep_on = (uint8_t)(!beep_on);
        }

        /* 刷新输出（BSRR/BRR 只影响写 1 的位，每毫秒重复写无副作用） */
        if (led_on)  { LED_ON();  } else { LED_OFF();  }
        if (beep_on) { BEEP_ON(); } else { BEEP_OFF(); }

        Delay_1ms();
    }
}
