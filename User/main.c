/* ==========================================================================
 * 七色彩虹灯（逐个点亮）—— 野火「指南者」STM32F103VET6
 *
 * 效果：红 -> 橙 -> 黄 -> 绿 -> 青 -> 蓝 -> 紫 依次点亮，不断循环；
 *       每色亮 ON_MS(600ms)，熄灭 OFF_MS(200ms) 后切换下一色。
 *
 * 板载硬件（依据《野火_指南者原理图_2020-05-06》）：
 *   RGBLED_5MM 全彩灯，共阳：3.3V 接阳极，阴极经限流电阻接 MCU
 *   => 低电平点亮、高电平熄灭
 *   LED_R = PB5 = TIM3_CH2 （需 AFIO TIM3 部分重映射）
 *   LED_G = PB0 = TIM3_CH3
 *   LED_B = PB1 = TIM3_CH4
 *   BEEP  = PA8 （本程序未使用）
 *
 * 实现：TIM3 三路硬件 PWM 调光（8 位亮度），因此橙/紫等中间色也能显示，
 *       不是简单的 GPIO 亮灭组合。与 Output/七色彩虹灯逐个亮.hex 同一套逻辑。
 *
 * 注意：本文件只用寄存器直写，不调用标准外设库函数，
 *       所以不依赖 FWLib 的 .o（该工程构建日志曾出现 94 条库对象链接错误）。
 *
 * 编码：UTF-8。若在 Keil 中中文注释显示乱码，用记事本另存为 ANSI/GBK 即可，
 *       注释编码不影响编译结果。
 * ========================================================================== */

#include "stm32f10x.h"

/* ------------------------- 可配置参数 ------------------------- */
#define SYSCLK_HZ       72000000UL  /* 本工程 system_stm32f10x.c 配置为 72MHz；
                                       若用裸机默认 HSI 8MHz，改为 8000000UL */
#define TIM3_CLK_HZ     SYSCLK_HZ   /* APB1 预分频 != 1 时，TIM3 时钟 = SYSCLK */
#define PWM_TIMER_HZ    8000000UL   /* 计数时钟，配合 ARR=255 得 31.25kHz PWM */
#define PWM_MAX         255U        /* 8 位亮度上限 */
#define ON_MS           600U        /* 每色点亮时间 (ms) */
#define OFF_MS          200U        /* 每色之间熄灭时间 (ms) */
/* ---------------------------------------------------------------- */

/* 七色亮度表：R / G / B，取值 0~255 */
typedef struct {
    uint8_t r;
    uint8_t g;
    uint8_t b;
} RGB_Color;

static const RGB_Color RAINBOW7[7] = {
    {255,   0,   0},   /* 红 */
    {255, 128,   0},   /* 橙 */
    {255, 255,   0},   /* 黄 */
    {  0, 255,   0},   /* 绿 */
    {  0, 255, 255},   /* 青 */
    {  0,   0, 255},   /* 蓝 */
    {160,   0, 255},   /* 紫 */
};

/**
 * @brief SysTick 毫秒延时（轮询 COUNTFLAG，不占用中断）
 * @note  读 SysTick->CTRL 会自动清除 COUNTFLAG，与固件中的延时实现一致
 */
static void Delay_ms(uint32_t ms)
{
    SysTick->LOAD = SYSCLK_HZ / 1000UL - 1UL;      /* 1ms 时基 */
    SysTick->VAL  = 0UL;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk      /* 时钟源 = AHB */
                  | SysTick_CTRL_ENABLE_Msk;        /* 启动计数 */

    while (ms--) {
        while ((SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk) == 0UL) {
            /* 等待本次 1ms 到时 */
        }
    }

    SysTick->CTRL = 0UL;                            /* 关闭 SysTick */
}

/**
 * @brief 初始化 RGB 全彩灯的三路 PWM
 */
static void RGB_PWM_Init(void)
{
    /* 1) 使能 GPIOB / AFIO（APB2）与 TIM3（APB1）时钟 */
    RCC->APB2ENR |= (1UL << 0)     /* AFIOEN */
                  | (1UL << 3);    /* IOPBEN */
    RCC->APB1ENR |= (1UL << 1);    /* TIM3EN */

    /* 2) TIM3 部分重映射：CH1->PB4 CH2->PB5 CH3->PB0 CH4->PB1
     *    AFIO->MAPR 的 TIM3_REMAP[1:0] (bits[11:10]) = 10 */
    AFIO->MAPR = (AFIO->MAPR & ~(3UL << 10)) | (2UL << 10);

    /* 3) PB0 / PB1 / PB5 = 复用推挽输出 50MHz
     *    CRL 每引脚 4 位：CNF=10 MODE=11 -> 0xB；其余保持浮空输入 0x4
     *    复位值 0x44444444，改完应为 0x44B444BB
     *    （PB5 是 bits[23:20]，务必不要错写成 PB4 的 bits[19:16]） */
    GPIOB->CRL = (GPIOB->CRL & ~0x00F000FFUL) | 0x00B000BBUL;

    /* 4) TIM3 时基与 CH2/CH3/CH4 PWM */
    TIM3->PSC   = (uint16_t)(TIM3_CLK_HZ / PWM_TIMER_HZ - 1UL);
    TIM3->ARR   = PWM_MAX;          /* 8 位分辨率，PWM 约 31.25kHz，无频闪 */
    TIM3->CCMR1 = 0x6800U;         /* CH2: PWM 模式1 + 预装载（CH1 未用） */
    TIM3->CCMR2 = 0x6868U;         /* CH3 / CH4: PWM 模式1 + 预装载 */
    TIM3->CCER  = 0x1110U;         /* CC2E | CC3E | CC4E，高电平有效 */
    TIM3->CCR2  = PWM_MAX;         /* 初始全灭 */
    TIM3->CCR3  = PWM_MAX;
    TIM3->CCR4  = PWM_MAX;
    TIM3->CR1   = 0x0081U;         /* ARPE(自动重装载预装载) + CEN(启动计数) */
    TIM3->EGR   = 0x0001U;         /* UG: 产生更新事件，装载 PSC/ARR */
}

/**
 * @brief 设置 RGB 颜色（亮度 0~255）
 * @note  共阳低电平点亮：PWM 模式1 下高电平占空 = CCR/255，
 *        故点亮占空 = (255 - CCR)/255，令 CCR = 255 - 亮度
 */
static void RGB_SetColor(uint8_t r, uint8_t g, uint8_t b)
{
    TIM3->CCR2 = (uint16_t)(PWM_MAX - r);   /* PB5 -> 红 */
    TIM3->CCR3 = (uint16_t)(PWM_MAX - g);   /* PB0 -> 绿 */
    TIM3->CCR4 = (uint16_t)(PWM_MAX - b);   /* PB1 -> 蓝 */
}

int main(void)
{
    uint8_t i;

    RGB_PWM_Init();

    while (1) {
        for (i = 0U; i < 7U; i++) {
            RGB_SetColor(RAINBOW7[i].r, RAINBOW7[i].g, RAINBOW7[i].b);
            Delay_ms(ON_MS);
            RGB_SetColor(0U, 0U, 0U);       /* 熄灭，形成颜色间隔 */
            Delay_ms(OFF_MS);
        }
    }
}
