/* ==========================================================================
 * 中断机制控制 LED 灯的按键（K1）+ 彩虹灯 / K2 控制蜂鸣器 + USART1 整行回显
 * 板卡：野火「指南者」STM32F103VET6（本工程 uvprojx 选 STM32F103ZE，HD 系列）
 * 硬件依据：《野火_指南者原理图_2020-05-06》第 2 页（按键 / LED）、第 3 页（蜂鸣器）
 *
 * 引脚与有效电平：
 *   K1   = PA0   经 1K 到按键节点，节点有 4.7K 下拉到 GND、104 电容到 GND，
 *                按键另一端接 3V3  -> 按下为高电平（高有效，上升沿）
 *   K2   = PC13  电路同 K1          -> 按下为高电平（高有效）
 *   BEEP = PA8   NPN 低边驱动        -> PA8 = 1 响，PA8 = 0 不响
 *   LED  = 板载共阳 RGB 灯：R=PB5、G=PB0、B=PB1，低电平点亮
 *   USART1 = PA9(TX) / PA10(RX)，115200 8-N-1，接野火多功能调试助手 COM3
 *
 * 行为：按一下 K1 切换彩虹灯开/关；按一下 K2 切换蜂鸣器响/不响；
 *       串口助手发 123 -> 收齐整行后回显 Echo: 123 并给出数值 Val=123。
 *       各路互相独立；20ms 消抖 + 防连发。
 *
 * ★ 为什么加串口整行缓冲：char 只有 1 字节，串口是字节流，115200 8-N-1
 *   下一个字节就是一帧。RXNE 中断每收到 1 个字节进一次，若中断里直接
 *   回显，发 "123" 只会一个字符一个字符地回，看起来「只回一个数」。
 *   本版在中断里只把字节攒进缓冲区，收齐一行（回车 或 30ms 无新字节）
 *   才在主循环里整行回显并转成整数，所以能得到完整的 123。
 *
 * ★ 中断机制（四处，全部写在 main.c 内覆盖启动文件 [WEAK] 同名空函数）
 *   1) EXTI0 外部中断：K1(PA0) 上升沿 -> EXTI0_IRQHandler 只置 g_k1_irq
 *      并清 EXTI->PR；LED 切换由主循环确认电平稳定 20ms 后执行。
 *   2) SysTick 中断：25us 一次，在 SysTick_Handler 里刷软件 PWM、
 *      累计出 1ms 节拍 g_flag_1ms，并做串口帧超时判定。
 *   3) USART1 RXNE 中断：USART1_IRQHandler 只收字节进缓冲区 + 置帧结束标志。
 *   4) 无需改动 Keil 工程文件；User\stm32f10x_it.c 未加入工程，若以后加入
 *      需删掉其中空的 SysTick_Handler，否则重复定义。
 *   原则：ISR 尽量短，只刷 PWM / 攒字节 / 置标志 / 清挂起；消抖、状态切换、
 *        蜂鸣器、色相计算、串口发送都放主循环。共享变量一律 volatile。
 *
 * 彩虹灯：软件 PWM 控制 R/G/B 三路，HSV 色相环平滑循环
 *         红 -> 黄 -> 绿 -> 青 -> 蓝 -> 品红 -> 红；64 级 × 25us ≈ 625Hz。
 *         共阳低电平亮，每个 SysTick 中断只用一条 GPIOB->BSRR 写刷新三路。
 *
 * 实现：全部寄存器直写，零 FWLib 库依赖（不调用 atoi/sprintf，转换自己写）。
 *       注：本机 ARMCC 库目录缺 libattrs.map，Keil 直接链接会报 L6366E/L6242E；
 *       工程的 Linker Misc controls 已加入 mc_w.l（Cortex-M3 microlib，随工程放置）。
 * 编码：UTF-8。Keil 中文环境若注释乱码，另存为 ANSI/GBK 即可，不影响编译。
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

#define RX_BUF_SIZE       32U                    /* 串口行缓冲区（字节） */
#define RX_IDLE_MS        30U                    /* 无新字节超过 30ms 视为一行结束 */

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

#define BEEP_ON()         (GPIOA->BSRR = BEEP_BIT)
#define BEEP_OFF()        (GPIOA->BRR  = BEEP_BIT)
#define LED_ALL_OFF()     (GPIOB->BSRR = LED_BITS)
/* -------------------------------------------------------------------- */

/* 按键消抖状态 */
typedef struct {
    uint8_t  last_raw;
    uint8_t  fired;
    uint16_t hold_ms;
} KeyState;

static KeyState k1, k2;

/* --------------- ISR 与主循环共享的状态，必须 volatile --------------- */
static volatile uint8_t  g_led_on    = 0U;
static volatile uint8_t  g_duty_r    = 0U;
static volatile uint8_t  g_duty_g    = 0U;
static volatile uint8_t  g_duty_b    = 0U;
static volatile uint8_t  g_flag_1ms  = 0U;
static volatile uint8_t  g_k1_irq    = 0U;
static volatile uint8_t  g_phase     = 0U;
static volatile uint16_t g_tick_cnt  = 0U;

/* 串口行缓冲 */
static volatile char     g_rx_buf[RX_BUF_SIZE];
static volatile uint8_t  g_rx_len     = 0U;
static volatile uint8_t  g_rx_done   = 0U;
static volatile uint16_t g_rx_idle_ms = 0U;

/* 仅主循环使用 */
static uint16_t g_hue    = 0U;
static uint16_t g_hue_ms = 0U;

/* --------------------- SysTick 中断时基（不再轮询） --------------------- */
static void SysTick_Init(void)
{
    SysTick->LOAD = SystemCoreClock / (1000000UL / TICK_US) - 1UL;
    SysTick->VAL  = 0UL;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_TICKINT_Msk
                  | SysTick_CTRL_ENABLE_Msk;
}

/* -------------------- K1 外部中断 EXTI0 初始化 -------------------- */
static void EXTI_K1_Init(void)
{
    AFIO->EXTICR[0] &= ~0x0000000FUL;        /* EXTI0 输入源 = PA0 */
    EXTI->RTSR |= EXTI_LINE_K1;               /* 上升沿触发 */
    EXTI->FTSR &= ~EXTI_LINE_K1;
    EXTI->PR    = EXTI_LINE_K1;               /* 写 1 清挂起 */
    EXTI->IMR  |= EXTI_LINE_K1;
    NVIC_SetPriority(EXTI0_IRQn, 1U);
    NVIC_EnableIRQ(EXTI0_IRQn);
}

/* --------------------- USART1 接收中断初始化 --------------------- */
static void USART1_Init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_USART1EN | RCC_APB2ENR_IOPAEN;

    /* PA9(TX) 复用推挽 50MHz = 0xB 在 CRH[7:4]；PA10(RX) 浮空输入 = 0x4 在 CRH[11:8]
     * 掩码 0x00000FF0 保留 CRH[3:0] 的 PA8（蜂鸣器）配置不变 */
    GPIOA->CRH = (GPIOA->CRH & ~0x00000FF0UL) | 0x000004B0UL;

    USART1->BRR = (uint16_t)(SystemCoreClock / 115200UL);   /* 72MHz -> 625 */
    USART1->CR1 = USART_CR1_RXNEIE | USART_CR1_TE
                | USART_CR1_RE | USART_CR1_UE;
    NVIC_SetPriority(USART1_IRQn, 2U);
    NVIC_EnableIRQ(USART1_IRQn);
}

/* --------------------- 串口发送（主循环轮询，不进中断） --------------------- */
static void USART1_SendChar(char c)
{
    while ((USART1->SR & USART_SR_TXE) == 0U) {
    }
    USART1->DR = (uint16_t)c;
}

static void USART1_SendStr(const char *s)
{
    while (*s != '\0') {
        USART1_SendChar(*s++);
    }
}

/* 不用 sprintf，自己把整数拆成字符发出去 */
static void USART1_SendInt(int32_t v)
{
    char t[12];
    uint8_t n = 0U;
    uint32_t u;

    if (v < 0) {
        USART1_SendChar('-');
        u = (uint32_t)(-v);
    } else {
        u = (uint32_t)v;
    }
    if (u == 0U) { USART1_SendChar('0'); return; }
    while (u > 0U) {
        t[n++] = (char)('0' + (u % 10U));
        u /= 10U;
    }
    while (n > 0U) {
        USART1_SendChar(t[--n]);
    }
}

/* 不用 atoi，自己把缓冲区里的数字字符转成整数 */
static int32_t RxBuf_ToInt(void)
{
    int32_t v = 0;
    uint8_t i;
    for (i = 0U; i < g_rx_len; i++) {
        char c = g_rx_buf[i];
        if ((c >= '0') && (c <= '9')) {
            v = v * 10 + (c - '0');
        }
    }
    return v;
}

/* ---------------------------- 硬件初始化 ---------------------------- */
static void Hardware_Init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPBEN
                  | RCC_APB2ENR_IOPCEN | RCC_APB2ENR_AFIOEN;

    GPIOA->CRL = (GPIOA->CRL & ~0x0000000FUL) | 0x00000004UL;   /* PA0  */
    GPIOC->CRH = (GPIOC->CRH & ~0x00F00000UL) | 0x00400000UL;   /* PC13 */

    GPIOA->CRH = (GPIOA->CRH & ~0x0000000FUL) | 0x00000003UL;   /* PA8  */
    BEEP_OFF();

    GPIOB->CRL = (GPIOB->CRL & ~0x00F000FFUL) | 0x00300033UL;   /* PB0/1/5 */
    LED_ALL_OFF();
}

/* ------------------------------ 按键扫描 ------------------------------ */
/* K2 用：每 1ms 调用，纯电平扫描 + 20ms 消抖 + 防连发。 */
static uint8_t Key_Scan(KeyState *k, uint8_t raw)
{
    uint8_t event = 0U;

    if (raw == k->last_raw) {
        if (k->hold_ms < 0xFFFFU) { k->hold_ms++; }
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

/* K1 用：中断驱动。只有 EXTI0 中断置了 g_k1_irq 且电平稳定 20ms 才切换，
 * 触发后消费标志；松开清残留，防连发。ISR 里不做延时。 */
static uint8_t Key_Scan_IRQ(KeyState *k, uint8_t raw)
{
    uint8_t event = 0U;

    if (raw == k->last_raw) {
        if (k->hold_ms < 0xFFFFU) { k->hold_ms++; }
    } else {
        k->last_raw = raw;
        k->hold_ms  = 0U;
    }

    if (raw != 0U) {
        if ((k->hold_ms >= KEY_DEBOUNCE_MS) && (k->fired == 0U)
            && (g_k1_irq != 0U)) {
            k->fired = 1U;
            g_k1_irq = 0U;
            event    = 1U;
        }
    } else {
        k->fired = 0U;
        g_k1_irq = 0U;
    }
    return event;
}

/* ------------------------------ 彩虹色相 ------------------------------ */
static void Rainbow_Calc(uint16_t hue, volatile uint8_t *r,
                         volatile uint8_t *g, volatile uint8_t *b)
{
    uint8_t sector = (uint8_t)(hue >> 6);
    uint8_t frac   = (uint8_t)(hue & 63U);

    switch (sector) {
    case 0:
        *r = (uint8_t)PWM_FULL; *g = frac; *b = 0U; break;
    case 1:
        *r = (uint8_t)(PWM_FULL - frac); *g = (uint8_t)PWM_FULL; *b = 0U; break;
    case 2:
        *r = 0U; *g = (uint8_t)PWM_FULL; *b = frac; break;
    case 3:
        *r = 0U; *g = (uint8_t)(PWM_FULL - frac); *b = (uint8_t)PWM_FULL; break;
    case 4:
        *r = frac; *g = 0U; *b = (uint8_t)PWM_FULL; break;
    default:
        *r = (uint8_t)PWM_FULL; *g = 0U; *b = (uint8_t)(PWM_FULL - frac); break;
    }
}

/* ============================== 中断服务函数 ============================== */

/* SysTick 中断：25us 一次。刷新软件 PWM + 累计 1ms 节拍 + 串口帧超时判定。 */
void SysTick_Handler(void)
{
    if (g_led_on) {
        uint32_t bsrr = 0UL;
        if (g_phase < g_duty_r) { bsrr |= (LED_R_BIT << 16); } else { bsrr |= LED_R_BIT; }
        if (g_phase < g_duty_g) { bsrr |= (LED_G_BIT << 16); } else { bsrr |= LED_G_BIT; }
        if (g_phase < g_duty_b) { bsrr |= (LED_B_BIT << 16); } else { bsrr |= LED_B_BIT; }
        GPIOB->BSRR = bsrr;
    } else {
        LED_ALL_OFF();
    }

    if (++g_phase >= PWM_STEPS) { g_phase = 0U; }

    if (++g_tick_cnt >= TICKS_PER_MS) {
        g_tick_cnt = 0U;
        g_flag_1ms = 1U;

        /* 串口助手的「手动发送」通常不带换行，所以加空闲超时：
         * 收到字节后 RX_IDLE_MS 内没有新字节，就认为一行收齐了 */
        if (g_rx_len > 0U) {
            if (++g_rx_idle_ms >= RX_IDLE_MS) { g_rx_done = 1U; }
        }
    }
}

/* EXTI0 外部中断：K1(PA0) 上升沿。只置标志，不做切换。 */
void EXTI0_IRQHandler(void)
{
    if ((EXTI->PR & EXTI_LINE_K1) != 0UL) {
        EXTI->PR = EXTI_LINE_K1;
        g_k1_irq = 1U;
    }
}

/* USART1 接收中断：RXNE 每收到 1 个字节进一次，只把字节攒进缓冲区。 */
void USART1_IRQHandler(void)
{
    if ((USART1->SR & USART_SR_RXNE) != 0U) {
        char c = (char)(USART1->DR & 0xFFU);     /* 读 DR 会自动清 RXNE */
        g_rx_idle_ms = 0U;                       /* 有新字节，重新计时 */
        if ((c == '\r') || (c == '\n')) {
            if (g_rx_len > 0U) { g_rx_done = 1U; }  /* 回车换行 = 一行结束 */
        } else if (g_rx_len < (RX_BUF_SIZE - 1U)) {
            g_rx_buf[g_rx_len++] = c;
        }
    }
}

/* -------------------------------- 主循环 -------------------------------- */
int main(void)
{
    uint8_t beep_on = 0U;

    Hardware_Init();
    EXTI_K1_Init();
    USART1_Init();
    USART1_SendStr("=== USART1 RXNE line echo (K1 LED / K2 BEEP / rainbow kept) ===\r\n");
    USART1_SendStr("Baud 115200 8-N-1. Type 123, MCU echoes the whole line.\r\n");
    Rainbow_Calc(g_hue, &g_duty_r, &g_duty_g, &g_duty_b);
    SysTick_Init();            /* 最后再开中断，避免初始化未完就进 ISR */

    while (1) {
        if (g_flag_1ms != 0U) {
            g_flag_1ms = 0U;

            /* K1：EXTI0 外部中断控制 LED 灯 */
            if (Key_Scan_IRQ(&k1, (GPIOA->IDR & KEY1_BIT) ? 1U : 0U)) {
                g_led_on = (uint8_t)(!g_led_on);
            }

            /* K2：1ms 轮询消抖，控制蜂鸣器 */
            if (Key_Scan(&k2, (GPIOC->IDR & KEY2_BIT) ? 1U : 0U)) {
                beep_on = (uint8_t)(!beep_on);
                if (beep_on) { BEEP_ON(); } else { BEEP_OFF(); }
            }

            /* 灯亮时颜色平滑流动 */
            if (g_led_on) {
                if (++g_hue_ms >= RAINBOW_MS) {
                    g_hue_ms = 0U;
                    if (++g_hue >= HUE_MAX) { g_hue = 0U; }
                    Rainbow_Calc(g_hue, &g_duty_r, &g_duty_g, &g_duty_b);
                }
            }
        }

        /* 串口收齐一整行：整行回显 + 转成整数打印，得到完整的 123 */
        if (g_rx_done != 0U) {
            uint8_t i;
            USART1_SendStr("Echo: ");
            for (i = 0U; i < g_rx_len; i++) {
                USART1_SendChar(g_rx_buf[i]);
            }
            USART1_SendStr("\r\nVal=");
            USART1_SendInt(RxBuf_ToInt());
            USART1_SendStr("\r\n");
            g_rx_len     = 0U;
            g_rx_done    = 0U;
            g_rx_idle_ms = 0U;
        }
    }
}
