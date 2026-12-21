/*
 * 野火"指南者" STM32F103VET6 —— FreeRTOS 两级任务架构版
 *              主任务统管 6 个子任务：七彩灯 + 蜂鸣器 + 按键 + 串口 + DHT11 + TFT LCD
 *
 * 任务架构（main -> App_Task 主任务 -> 5 个功能子任务）：
 *   main()          : 硬件初始化 + 建 RTOS 对象 + 创建主任务 + 启动调度器
 *   App_Task(主任务): 打印提示 -> 创建 5 个子任务 -> 进入管理循环，统管各功能模块
 *     Task_LED      : 子任务1 —— 七彩灯 亮500ms/灭500ms 交替（vTaskDelay 精准节拍）
 *     Task_BEEP     : 子任务2 —— 蜂鸣器开关（TIM1_CH1 PA8 硬件 PWM 2kHz）
 *     Task_KEY      : 子任务3 —— K1(PA0)/K2(PC13) 按键消抖与动作
 *     Task_CMD      : 子任务4 —— 串口中断实验：命令 1/2/3/4/0 解析（从队列取字符）
 *     Task_DHT11    : 子任务5 —— DHT11 温湿度采集上传（DWT 周期计时）
 *     Task_OLED     : 子任务6 —— ILI9341 TFT LCD 3.2" 显示（黑屏=温湿度，蓝屏=IMUN/LouYing/学号）
 *   K1: 短按=原功能开关七彩灯；长按(>1s)=切换屏幕蓝屏/黑屏。K2/串口功能不变。
 *
 * 层次关系：5 个功能子任务全部由主任务 App_Task 创建；整个应用由 FreeRTOS 调度器统一管理。
 *
 * 任务间通信：
 *   队列 g_qCmd   —— USART1 接收 ISR 写入，Task_CMD 读取（串口命令）
 *   队列 g_qKey   —— EXTI 按键 ISR 写入，Task_KEY 读取（按键事件）
 *   互斥量 g_mtxPrint —— 串口打印互斥，多任务打印不串台
 *
 * 说明：队列/互斥量在 main 中、使能中断之前创建，保证 ISR 使用的句柄有效；
 *       5 个子任务由主任务创建，体现"主任务管理子任务"的两级架构。
 *
 * 硬件与旧版完全一致：
 *   LED  : PB5=R(TIM3_CH2) PB0=G(TIM3_CH3) PB1=B(TIM3_CH4) 共阳极+CCxP反相
 *   BEEP : PA8=TIM1_CH1, 72MHz/36000=2kHz, CCR1=18000 为 50% 占空比
 *   KEY  : K1=PA0(EXTI0), K2=PC13(EXTI13), 按下为高(上升沿)
 *   UART : PA9=TX, PA10=RX, USART1 115200-8N1 -> CH340G
 *   LCD  : 3.2" TFT ILI9341 320x240, FSMC NE1 16bit; RS=PD11 CS=PD7 RD=PD4 WR=PD5 RST=PE1 BL=PD12
 *   DHT11: OUT 可能在 PE6(JP4 pin6 IO2) 或 PE4(E4)，固件自动识别
 *
 * 时钟：SystemInit() HSE 8MHz -> PLL 72MHz。FreeRTOS SysTick 节拍 = 1000Hz。
 *       DHT11 的微秒计时用内核 DWT->CYCCNT(72MHz)，与 RTOS 节拍互不干扰。
 */

#include <stdint.h>
#include <stddef.h>

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"

/* ---------------- 寄存器类型定义（不依赖 CMSIS / 标准外设库） ---------------- */
typedef struct { volatile uint32_t CR,CFGR,CIR,APB2RSTR,APB1RSTR,AHBENR,APB2ENR,APB1ENR,BDCR,CSR; } RCC_TypeDef;
typedef struct { volatile uint32_t CRL,CRH,IDR,ODR,BSRR,BRR,LCKR; } GPIO_TypeDef;
typedef struct { volatile uint32_t EVCR,MAPR,EXTICR1,EXTICR2,EXTICR3,EXTICR4; } AFIO_TypeDef;
typedef struct { volatile uint32_t IMR,EMR,RTSR,FTSR,SWIER,PR; } EXTI_TypeDef;
typedef struct { volatile uint32_t ACR,KEY0,KEY1,SR; } FLASH_TypeDef;
typedef struct {
    volatile uint32_t CR1,CR2,SMCR,DIER,SR,EGR,CCMR1,CCMR2,CCER,CNT,PSC,ARR,RCR,
                      CCR1,CCR2,CCR3,CCR4,BDTR,DCR,DMAR;
} TIM_TypeDef;
typedef struct { volatile uint32_t SR,DR,BRR,CR1,CR2,CR3,GTPR; } USART_TypeDef;

#define RCC_BASE        ((uint32_t)0x40021000UL)
#define AFIO_BASE       ((uint32_t)0x40010000UL)
#define EXTI_BASE       ((uint32_t)0x40010400UL)
#define GPIOA_BASE      ((uint32_t)0x40010800UL)
#define GPIOB_BASE      ((uint32_t)0x40010C00UL)
#define GPIOC_BASE      ((uint32_t)0x40011000UL)
#define GPIOE_BASE      ((uint32_t)0x40011800UL)
#define GPIOD_BASE      ((uint32_t)0x40011400UL)
#define FLASH_BASE      ((uint32_t)0x40022000UL)
#define TIM3_BASE       ((uint32_t)0x40000400UL)
#define TIM1_BASE       ((uint32_t)0x40012C00UL)
#define USART1_BASE     ((uint32_t)0x40013800UL)

#define RCC     ((RCC_TypeDef *)RCC_BASE)
#define AFIO    ((AFIO_TypeDef *)AFIO_BASE)
#define EXTI    ((EXTI_TypeDef *)EXTI_BASE)
#define GPIOA   ((GPIO_TypeDef *)GPIOA_BASE)
#define GPIOB   ((GPIO_TypeDef *)GPIOB_BASE)
#define GPIOC   ((GPIO_TypeDef *)GPIOC_BASE)
#define GPIOE   ((GPIO_TypeDef *)GPIOE_BASE)
#define GPIOD   ((GPIO_TypeDef *)GPIOD_BASE)
#define FLASH   ((FLASH_TypeDef *)FLASH_BASE)
#define TIM3    ((TIM_TypeDef *)TIM3_BASE)
#define TIM1    ((TIM_TypeDef *)TIM1_BASE)
#define USART1  ((USART_TypeDef *)USART1_BASE)

#define NVIC_ISER0      (*((volatile uint32_t *)0xE000E100UL))
#define NVIC_ISER1      (*((volatile uint32_t *)0xE000E104UL))
#define NVIC_ICER1      (*((volatile uint32_t *)0xE000E180UL))
#define DEMCR           (*((volatile uint32_t *)0xE000EDFCUL))
#define DWT_CTRL        (*((volatile uint32_t *)0xE0001000UL))
#define DWT_CYCCNT      (*((volatile uint32_t *)0xE0001004UL))
#define RCC_AHBENR     (*((volatile uint32_t *)(RCC_BASE + 0x14UL)))
#define FSMC_BCR1      (*((volatile uint32_t *)0xA0000000UL))
#define FSMC_BTR1      (*((volatile uint32_t *)0xA0000004UL))
#define FSMC_BWTR1     (*((volatile uint32_t *)0xA0000104UL))

/* 编译期寄存器偏移检查 */
typedef char chk_apb2enr[(offsetof(RCC_TypeDef,APB2ENR)==0x18UL)?1:-1];
typedef char chk_apb1enr[(offsetof(RCC_TypeDef,APB1ENR)==0x1CUL)?1:-1];
typedef char chk_exticr4[(offsetof(AFIO_TypeDef,EXTICR4)==0x14UL)?1:-1];
typedef char chk_tim1_bdtr[(offsetof(TIM_TypeDef,BDTR)==0x44UL)?1:-1];
typedef char chk_usart_brr[(offsetof(USART_TypeDef,BRR)==0x08UL)?1:-1];

/* RCC 位定义 */
#define AFIO_EN         ((uint32_t)(1UL<<0))
#define GPIOA_EN        ((uint32_t)(1UL<<2))
#define GPIOB_EN        ((uint32_t)(1UL<<3))
#define GPIOC_EN        ((uint32_t)(1UL<<4))
#define GPIOE_EN        ((uint32_t)(1UL<<6))
#define TIM1_EN         ((uint32_t)(1UL<<11))
#define USART1_EN       ((uint32_t)(1UL<<14))
#define TIM3_EN         ((uint32_t)(1UL<<1))
#define GPIOD_EN        ((uint32_t)(1UL<<5))
#define FSMC_EN         ((uint32_t)(1UL<<8))   /* AHBENR bit8 */
#define TIM3_PARTIAL_REMAP ((uint32_t)(2UL<<10))

/* 引脚/中断线 */
#define KEY1_PIN        ((uint32_t)(1UL<<0))    /* PA0  / K1 / EXTI0 */
#define KEY2_PIN        ((uint32_t)(1UL<<13))   /* PC13 / K2 / EXTI13 */
#define BEEP_PIN        ((uint32_t)(1UL<<8))    /* PA8 / TIM1_CH1 */
#define LED_R_PIN       ((uint32_t)(1UL<<5))    /* PB5 / TIM3_CH2 */
#define LED_G_PIN       ((uint32_t)(1UL<<0))    /* PB0 / TIM3_CH3 */
#define LED_B_PIN       ((uint32_t)(1UL<<1))    /* PB1 / TIM3_CH4 */
/* TFT LCD 3.2" ILI9341 (FSMC NE1 16bit): RST=PE1, BL=PD12 */
#define LCD_RST_PIN     ((uint32_t)(1UL<<1))    /* PE1 */
#define LCD_BL_PIN      ((uint32_t)(1UL<<12))   /* PD12 */
#define LCD_CMD         (*((volatile uint16_t *)0x60000000UL))  /* RS=0 命令 */
#define LCD_DATA        (*((volatile uint16_t *)0x60020000UL))  /* RS=1 数据 (A16->HADDR17) */
/* 【颜色反相补偿】屏幕输出把写入 GRAM 的 16bit 数据按位取反(蓝0x001F->黄0xFFE0)。
   写像素前先反一次即可抵消，显示的就是原本要的颜色。
   只用于 GRAM 像素写入；初始化命令参数/窗口坐标走 lcd_wr_dat()，绝不能取反。 */
#define LCD_PIX(c)      ((uint16_t)(~(uint16_t)(c) & 0xFFFFu))
#define PWM_PERIOD      ((uint32_t)256UL)
#define BEEP_TIM_ARR    ((uint32_t)35999UL)
#define BEEP_TIM_CCR    ((uint32_t)18000UL)
#define EXTI0_LINE      ((uint32_t)(1UL<<0))
#define EXTI13_LINE     ((uint32_t)(1UL<<13))
#define EXTI_SRC_PA     ((uint32_t)0x0UL)
#define EXTI_SRC_PC     ((uint32_t)0x2UL)
#define EXTI0_IRQn      ((uint32_t)6UL)
#define USART1_IRQn     ((uint32_t)37UL)
#define EXTI15_10_IRQn  ((uint32_t)40UL)

/* USART1 115200-8N1 @ PCLK2=72MHz */
#define USART_BRR_115200 ((uint32_t)0x271UL)
#define USART_SR_RXNE    ((uint32_t)(1UL<<5))
#define USART_SR_TXE     ((uint32_t)(1UL<<7))
#define USART_CR1_UE     ((uint32_t)(1UL<<13))
#define USART_CR1_TE     ((uint32_t)(1UL<<3))
#define USART_CR1_RE     ((uint32_t)(1UL<<2))
#define USART_CR1_RXNEIE ((uint32_t)(1UL<<5))
#define USART_CR1_TXEIE  ((uint32_t)(1UL<<7))
#define TX_BUF_SIZE      ((uint32_t)512UL)

/* DHT11 时序常量（DWT 周期，72MHz 时 1us=72 周期） */
#define DHT_20MS        ((uint32_t)1440000UL)
#define DHT_200US       ((uint32_t)14400UL)
#define DHT_ONE_MIN     ((uint32_t)3600UL)
#define DHT_RES_LOW_MIN ((uint32_t)3600UL)
#define DHT_RES_LOW_MAX ((uint32_t)9360UL)
#define DHT_RES_HIGH_MIN ((uint32_t)3600UL)
#define DHT_RES_HIGH_MAX ((uint32_t)9360UL)

/* 七色 */
#define RAINBOW_COLORS  ((uint32_t)7UL)
static const uint8_t rainbow[RAINBOW_COLORS][3] = {
    {255u,  0u,  0u}, {255u,128u, 0u}, {255u,255u, 0u},
    {  0u,255u,  0u}, {  0u,255u,255u}, {  0u,  0u,255u},
    {128u,  0u,255u}
};

/* ---------------- 全局状态（任务/ISR 共享，volatile） ---------------- */
static volatile uint8_t  g_ledRun;      /* 1=七彩闪烁运行中 */
static volatile uint8_t  g_ledIdx;      /* 当前颜色序号 */
static volatile uint8_t  g_beeperOn;    /* 1=蜂鸣器响 */
static volatile uint8_t  g_echoStarted; /* 收到首个字符后置 1 */

/* LCD 屏幕状态与 DHT11 最新值（DHT11任务写，LCD任务读） */
static volatile uint8_t  g_oledMode;    /* Smart Band 3页: 0=1/3 Smart Band, 1=2/3 Motion, 2=3/3 About */
static volatile uint8_t  g_oledLast;    /* 上次实际绘制的页号，用于"换页才整页重绘" */
static volatile uint32_t g_steps;      /* 总步数：接上 MPU6050 计步算法后由任务更新 */
static volatile uint8_t  g_blPolarity;  /* 背光极性: 0=低电平点亮(野火默认), 1=高电平点亮 */
static volatile uint8_t  g_dhtValid;    /* 1=已有有效温湿度数据 */
static volatile uint8_t  g_tempInt, g_tempDec, g_humiInt, g_humiDec;

/* 串口发送环形缓冲（中断发送 + 互斥保护写入） */
static volatile uint8_t  g_txBuf[TX_BUF_SIZE];
static volatile uint32_t g_txHead;
static volatile uint32_t g_txTail;

/* DHT11 引脚自动识别状态 */
static uint8_t  g_dhtSel;
static uint8_t  g_dhtShownSel;
static uint32_t g_dhtMask;
static uint32_t g_dhtShift;

/* FreeRTOS 对象 */
static QueueHandle_t  g_qCmd;      /* 串口命令队列，元素=uint8_t 字符 */
static QueueHandle_t  g_qKey;      /* 按键事件队列，元素=uint8_t (1=K1,2=K2) */
static SemaphoreHandle_t g_mtxPrint; /* 串口打印互斥量 */

/* 5 个子任务句柄：由主任务保存，便于统一管理（挂起/恢复/删除） */
static TaskHandle_t g_hLED, g_hBEEP, g_hKEY, g_hCMD, g_hDHT, g_hOLED;

/* ---------------- 底层输出 ---------------- */
static void set_rgb(uint8_t red, uint8_t green, uint8_t blue)
{
    TIM3->CCR2 = (uint32_t)red;
    TIM3->CCR3 = (uint32_t)green;
    TIM3->CCR4 = (uint32_t)blue;
}

static void beep_hw_set(uint8_t on)
{
    if (on != 0u) { TIM1->CCR1 = BEEP_TIM_CCR; }
    else          { TIM1->CCR1 = 0UL; }
    TIM1->EGR = 1UL;                    /* 立即装入影子寄存器 */
}

/* ---------------- 串口发送 ---------------- */
static void tx_push(uint8_t c)
{
    uint32_t next = g_txHead + 1UL;
    if (next >= TX_BUF_SIZE) { next = 0UL; }
    if (next != g_txTail) {
        g_txBuf[g_txHead] = c;
        g_txHead = next;
        USART1->CR1 |= USART_CR1_TXEIE;
    }
}

/* 输出 0~99 十进制（纯减法，不用除法/取模，规避 Cortex-M3 UDIV） */
static void uart_put_u8(uint8_t v)
{
    uint32_t x = (uint32_t)v, tens = 0UL;
    while (x >= 10UL) { x -= 10UL; tens++; }
    if (tens > 0UL) { tx_push((uint8_t)('0' + (int)tens)); }
    tx_push((uint8_t)('0' + (int)x));
}

/* 带互斥的整串发送：多任务调用不串台 */
static void uart_print(const char *s)
{
    xSemaphoreTake(g_mtxPrint, portMAX_DELAY);
    while (*s != '\0') { tx_push((uint8_t)*s); s++; }
    xSemaphoreGive(g_mtxPrint);
}

static void dht_print_value(const uint8_t *d)
{
    uint8_t humi_int=d[0], humi_dec=d[1], temp_int=d[2];
    uint8_t temp_dec=(uint8_t)(d[3] & 0x7FU);

    /* 单次持有互斥量，整条信息一次压入，避免多任务串台；
       整数用 uart_put_u8 输出（纯减法，不用除法/取模） */
    xSemaphoreTake(g_mtxPrint, portMAX_DELAY);
    {
        const char *p;
        p = "[CLASSROOM] TEMP: "; while (*p) { tx_push((uint8_t)*p++); }
        if ((d[3] & 0x80u) != 0u) { tx_push((uint8_t)'-'); }
        uart_put_u8(temp_int);
        tx_push((uint8_t)'.');
        uart_put_u8(temp_dec);
        p = " C   HUMI: "; while (*p) { tx_push((uint8_t)*p++); }
        uart_put_u8(humi_int);
        tx_push((uint8_t)'.');
        uart_put_u8(humi_dec);
        p = " %RH\r\n"; while (*p) { tx_push((uint8_t)*p++); }
    }
    xSemaphoreGive(g_mtxPrint);
}

/* ---------------- DHT11 单总线驱动（DWT 计时，不占 RTOS 节拍） ---------------- */
static void dwt_init(void)
{
    DEMCR |= ((uint32_t)1UL << 24);     /* TRCENA */
    DWT_CYCCNT = 0UL;
    DWT_CTRL |= 1UL;                    /* CYCCNTENA: 72MHz */
}

static void dht_select(uint8_t idx)
{
    if (idx == 0u) { g_dhtMask=(1UL<<6);  g_dhtShift=24UL; }  /* PE6 */
    else           { g_dhtMask=(1UL<<4);  g_dhtShift=16UL; }  /* PE4 */
}

static void dht_bus_low(void)
{
    GPIOE->BRR = g_dhtMask;
    GPIOE->CRL &= ~((uint32_t)0xFUL << g_dhtShift);
    GPIOE->CRL |=  ((uint32_t)0x3UL << g_dhtShift);
}

static void dht_delay_cycles(uint32_t cycles)
{
    uint32_t start = DWT_CYCCNT;
    while ((uint32_t)(DWT_CYCCNT - start) < cycles) { }
}

static int dht_wait_level(uint32_t level, uint32_t timeout)
{
    uint32_t start = DWT_CYCCNT;
    while (((GPIOE->IDR & g_dhtMask)!=0UL) != (level!=0UL)) {
        if ((uint32_t)(DWT_CYCCNT-start) >= timeout) { return 0; }
    }
    return 1;
}

static int dht_measure_level(uint32_t level, uint32_t timeout, uint32_t *elapsed)
{
    uint32_t start;
    if (dht_wait_level(level, timeout) == 0) { return 0; }
    start = DWT_CYCCNT;
    while (((GPIOE->IDR & g_dhtMask)!=0UL) == (level!=0UL)) {
        if ((uint32_t)(DWT_CYCCNT-start) >= timeout) { return 0; }
    }
    *elapsed = (uint32_t)(DWT_CYCCNT - start);
    return 1;
}

static int dht11_read(uint8_t *buf)
{
    uint32_t i, dur;
    uint8_t byte=0u, idx=0u;
    uint32_t sum;

    dht_bus_low();
    dht_delay_cycles(DHT_20MS);
    /* 释放为输入上拉 */
    GPIOE->BSRR = g_dhtMask;
    GPIOE->CRL &= ~((uint32_t)0xFUL << g_dhtShift);
    GPIOE->CRL |=  ((uint32_t)0x8UL << g_dhtShift);

    if (dht_measure_level(0UL, DHT_200US, &dur)==0) { return 0; }
    if ((dur<DHT_RES_LOW_MIN)||(dur>DHT_RES_LOW_MAX)) { return 0; }
    if (dht_measure_level(1UL, DHT_200US, &dur)==0) { return 0; }
    if ((dur<DHT_RES_HIGH_MIN)||(dur>DHT_RES_HIGH_MAX)) { return 0; }

    for (i=0UL; i<40UL; i++) {
        if (dht_measure_level(0UL, DHT_200US, &dur)==0) { return 0; }
        if (dht_measure_level(1UL, DHT_200US, &dur)==0) { return 0; }
        byte <<= 1;
        if (dur > DHT_ONE_MIN) { byte |= 1u; }
        if ((i & 7UL)==7UL) { buf[idx++]=byte; byte=0u; }
    }
    sum = ((uint32_t)buf[0]+buf[1]+buf[2]+buf[3]) & 0xFFUL;
    return (sum==(uint32_t)buf[4]) ? 1 : 0;
}

static void classroom_task(void)
{
    uint8_t d[5];
    uint8_t first=g_dhtSel, second=(g_dhtSel==0u)?1u:0u, ok=0u;

    dht_select(first);
    if (dht11_read(d)!=0) { ok=1u; }
    else {
        dht_select(second);
        if (dht11_read(d)!=0) { g_dhtSel=second; ok=1u; }
        else { dht_select(first); }
    }
    if (ok==0u) { uart_print("DHT11 ERROR: no valid data\r\n"); return; }

    if (g_dhtSel != g_dhtShownSel) {
        if (g_dhtSel==0u) { uart_print("DHT11 OK: OUT = PE6 (JP4 IO2)\r\n"); }
        else              { uart_print("DHT11 OK: OUT = PE4 (E4)\r\n"); }
        g_dhtShownSel = g_dhtSel;
    }
    dht_print_value(d);
    /* 保存最新温湿度供 LCD 任务显示 */
    g_humiInt  = d[0]; g_humiDec  = d[1];
    g_tempInt  = d[2]; g_tempDec  = (uint8_t)(d[3] & 0x7FU);
    g_dhtValid = 1u;
}

/* ---------------- 硬件初始化 ---------------- */
static void gpio_init(void)
{
    RCC->APB2ENR |= AFIO_EN|GPIOA_EN|GPIOB_EN|GPIOC_EN|GPIOE_EN;
    GPIOA->CRL &= ~((uint32_t)0xFUL);           GPIOA->CRL |= 0x4UL;             /* PA0 输入浮空 */
    GPIOA->CRH &= ~((uint32_t)0xFUL);           GPIOA->CRH |= 0xBUL;             /* PA8 复用推挽 */
    GPIOC->CRH &= ~((uint32_t)0xFUL<<20);       GPIOC->CRH |= ((uint32_t)0x4UL<<20); /* PC13 输入浮空 */
    GPIOB->BSRR = LED_R_PIN|LED_G_PIN|LED_B_PIN;
    GPIOB->CRL &= ~(((uint32_t)0xFUL<<0)|((uint32_t)0xFUL<<4)|((uint32_t)0xFUL<<20));
    GPIOB->CRL |=  (((uint32_t)0x2UL<<0)|((uint32_t)0x2UL<<4)|((uint32_t)0x2UL<<20));
}

static void tim1_beep_init(void)
{
    RCC->APB2ENR |= TIM1_EN;
    TIM1->CR1=0UL; TIM1->PSC=0UL; TIM1->ARR=BEEP_TIM_ARR; TIM1->CCR1=0UL;
    TIM1->CCMR1 = ((uint32_t)6UL<<4)|((uint32_t)1UL<<3);
    TIM1->CCER  = ((uint32_t)1UL<<0);
    TIM1->BDTR  = ((uint32_t)1UL<<15);            /* MOE=1 */
    TIM1->EGR   = 1UL;
    TIM1->CR1   = ((uint32_t)1UL<<7)|((uint32_t)1UL<<0);
}

static void tim3_pwm_init(void)
{
    RCC->APB2ENR|=AFIO_EN; RCC->APB1ENR|=TIM3_EN;
    AFIO->MAPR &= ~((uint32_t)(0x3UL<<10));
    AFIO->MAPR |= TIM3_PARTIAL_REMAP;
    TIM3->PSC=0UL; TIM3->ARR=PWM_PERIOD-1UL;
    TIM3->CCR2=0UL; TIM3->CCR3=0UL; TIM3->CCR4=0UL;
    TIM3->CCMR1 = ((uint32_t)6UL<<12)|((uint32_t)1UL<<11);
    TIM3->CCMR2 = ((uint32_t)6UL<<12)|((uint32_t)1UL<<11)|((uint32_t)6UL<<4)|((uint32_t)1UL<<3);
    TIM3->CCER  = ((uint32_t)1UL<<4)|((uint32_t)1UL<<5)|
                  ((uint32_t)1UL<<8)|((uint32_t)1UL<<9)|
                  ((uint32_t)1UL<<12)|((uint32_t)1UL<<13);
    TIM3->EGR=1UL;
    TIM3->CR1 = ((uint32_t)1UL<<7)|((uint32_t)1UL<<0);
}

static void rgb_gpio_to_af(void)
{
    GPIOB->CRL &= ~(((uint32_t)0xFUL<<0)|((uint32_t)0xFUL<<4)|((uint32_t)0xFUL<<20));
    GPIOB->CRL |=  (((uint32_t)0xBUL<<0)|((uint32_t)0xBUL<<4)|((uint32_t)0xBUL<<20));
}

/* ================= ILI9341 TFT LCD 驱动（FSMC NE1 16位并口）=================
 * 3.2" 320x240 TFT, 控制器 ILI9341。
 * 黑屏 = 黑底显示温湿度；蓝屏 = 蓝底显示 IMUN/LouYing/249051191048。
 * FSMC: D0-D15 = PD14/PD15/PD0/PD1/PE7-PE15/PD8-PD10
 *       RS=PD11(A16) CS=PD7(NE1) RD=PD4(NOE) WR=PD5(NWE) RST=PE1 BL=PD12
 * 命令地址 0x60000000 (RS=0)，数据地址 0x60020000 (RS=1)。
 * ========================================================================== */
#define LCD_RST_H()   (GPIOE->BSRR = LCD_RST_PIN)
#define LCD_RST_L()   (GPIOE->BRR  = LCD_RST_PIN)
#define LCD_BL_H()    (GPIOD->BSRR = LCD_BL_PIN)
#define LCD_BL_L()    (GPIOD->BRR  = LCD_BL_PIN)
/* 依极性点亮背光：默认低电平点亮(野火指南者屏幕BL低有效) */
#define LCD_BL_ON()   do { if (g_blPolarity != 0u) { LCD_BL_H(); } else { LCD_BL_L(); } } while (0)

/* RGB565 */
#define CLR_BLACK   ((uint16_t)0x0000u)
#define CLR_BLUE    ((uint16_t)0x001Fu)
#define CLR_WHITE   ((uint16_t)0xFFFFu)
#define CLR_RED     ((uint16_t)0xF800u)
#define CLR_GREEN   ((uint16_t)0x07E0u)
#define CLR_YELLOW  ((uint16_t)0xFFE0u)
#define CLR_CYAN    ((uint16_t)0x07FFu)   /* 青色：标签/湿度 */
#define CLR_LBLUE   ((uint16_t)0x05DFu)   /* 浅蓝：进度条底 */
/* 【Smart Band 3页 UI 新增配色】仿参考照片 */
#define CLR_PANEL   ((uint16_t)0xAC19u)   /* 淡紫卡片底 */
#define CLR_BTN     ((uint16_t)0xFF72u)   /* 浅黄按钮底 */
#define CLR_GRASS   ((uint16_t)0x8FE2u)   /* 亮绿：STEPS 数字 */

#define LCD_W   240u
#define LCD_H   320u
/* 5x7 ASCII 点阵字库 (0x20~0x7E)，每字符 5 字节 */
static const uint8_t font5x7[95][5] = {
 {0x00,0x00,0x00,0x00,0x00},{0x00,0x00,0x5F,0x00,0x00},{0x00,0x07,0x00,0x07,0x00},
 {0x14,0x7F,0x14,0x7F,0x14},{0x24,0x2A,0x7F,0x2A,0x12},{0x23,0x13,0x08,0x64,0x62},
 {0x36,0x49,0x55,0x22,0x50},{0x00,0x05,0x03,0x00,0x00},{0x00,0x1C,0x22,0x41,0x00},
 {0x00,0x41,0x22,0x1C,0x00},{0x14,0x08,0x3E,0x08,0x14},{0x08,0x08,0x3E,0x08,0x08},
 {0x00,0x50,0x30,0x00,0x00},{0x08,0x08,0x08,0x08,0x08},{0x00,0x60,0x60,0x00,0x00},
 {0x20,0x10,0x08,0x04,0x02},{0x3E,0x51,0x49,0x45,0x3E},{0x00,0x42,0x7F,0x40,0x00},
 {0x42,0x61,0x51,0x49,0x46},{0x21,0x41,0x45,0x4B,0x31},{0x18,0x14,0x12,0x7F,0x10},
 {0x27,0x45,0x45,0x45,0x39},{0x3C,0x4A,0x49,0x49,0x30},{0x01,0x71,0x09,0x05,0x03},
 {0x36,0x49,0x49,0x49,0x36},{0x06,0x49,0x49,0x29,0x1E},{0x00,0x36,0x36,0x00,0x00},
 {0x00,0x56,0x36,0x00,0x00},{0x00,0x08,0x14,0x22,0x41},{0x14,0x14,0x14,0x14,0x14},
 {0x41,0x22,0x14,0x08,0x00},{0x02,0x01,0x51,0x09,0x06},{0x32,0x49,0x79,0x41,0x3E},
 {0x7E,0x11,0x11,0x11,0x7E},{0x7F,0x49,0x49,0x49,0x36},{0x3E,0x41,0x41,0x41,0x22},
 {0x7F,0x41,0x41,0x22,0x1C},{0x7F,0x49,0x49,0x49,0x41},{0x7F,0x09,0x09,0x09,0x01},
 {0x3E,0x41,0x49,0x49,0x7A},{0x7F,0x08,0x08,0x08,0x7F},{0x00,0x41,0x7F,0x41,0x00},
 {0x20,0x40,0x41,0x3F,0x01},{0x7F,0x08,0x14,0x22,0x41},{0x7F,0x40,0x40,0x40,0x40},
 {0x7F,0x02,0x0C,0x02,0x7F},{0x7F,0x04,0x08,0x10,0x7F},{0x3E,0x41,0x41,0x41,0x3E},
 {0x7F,0x09,0x09,0x09,0x06},{0x3E,0x41,0x51,0x21,0x5E},{0x7F,0x09,0x19,0x29,0x46},
 {0x46,0x49,0x49,0x49,0x31},{0x01,0x01,0x7F,0x01,0x01},{0x3F,0x40,0x40,0x40,0x3F},
 {0x1F,0x20,0x40,0x20,0x1F},{0x3F,0x40,0x38,0x40,0x3F},{0x63,0x14,0x08,0x14,0x63},
 {0x07,0x08,0x70,0x08,0x07},{0x61,0x51,0x49,0x45,0x43},{0x00,0x7F,0x41,0x41,0x00},
 {0x02,0x04,0x08,0x10,0x20},{0x00,0x41,0x41,0x7F,0x00},{0x04,0x02,0x01,0x02,0x04},
 {0x40,0x40,0x40,0x40,0x40},{0x00,0x01,0x02,0x04,0x00},{0x20,0x54,0x54,0x54,0x78},
 {0x7F,0x48,0x44,0x44,0x38},{0x38,0x44,0x44,0x44,0x20},{0x38,0x44,0x44,0x48,0x7F},
 {0x38,0x54,0x54,0x54,0x18},{0x08,0x7E,0x09,0x01,0x02},{0x0C,0x52,0x52,0x52,0x3E},
 {0x7F,0x08,0x04,0x04,0x78},{0x00,0x44,0x7D,0x40,0x00},{0x20,0x40,0x44,0x3D,0x00},
 {0x7F,0x10,0x28,0x44,0x00},{0x00,0x41,0x7F,0x40,0x00},{0x7C,0x04,0x18,0x04,0x78},
 {0x7C,0x08,0x04,0x04,0x78},{0x38,0x44,0x44,0x44,0x38},{0x7C,0x14,0x14,0x14,0x08},
 {0x08,0x14,0x14,0x18,0x7C},{0x7C,0x08,0x04,0x04,0x08},{0x48,0x54,0x54,0x54,0x20},
 {0x04,0x3F,0x44,0x40,0x20},{0x3C,0x40,0x40,0x20,0x7C},{0x1C,0x20,0x40,0x20,0x1C},
 {0x3C,0x40,0x30,0x40,0x3C},{0x44,0x28,0x10,0x28,0x44},{0x0C,0x50,0x50,0x50,0x3C},
 {0x44,0x64,0x54,0x4C,0x44},{0x00,0x08,0x36,0x41,0x00},{0x00,0x00,0x7F,0x00,0x00},
 {0x00,0x41,0x36,0x08,0x00},{0x08,0x08,0x2A,0x1C,0x08}
};

/* 32x32 中文字模（黑体），每行 4 字节，共 128 字节/字。
   索引: 0='娄'  1='颖'  —— 用于 P2 学生信息页姓名大字 */
static const uint8_t hz32[][128] = {
  { /* 娄 */
    0x00,0x00,0x00,0x00,0x00,0x03,0x00,0x00,0x01,0x03,0x03,0x00,0x03,0x83,0x07,0x80,
    0x03,0xC3,0x07,0x00,0x01,0xE3,0x0E,0x00,0x00,0xC3,0x0C,0x00,0x20,0x03,0x00,0x10,
    0x3F,0xFF,0xFF,0xF0,0x3C,0x1B,0x60,0x70,0x00,0x33,0x30,0x00,0x00,0x63,0x38,0x00,
    0x01,0xC3,0x1E,0x00,0x07,0x83,0x07,0xF0,0x3F,0x08,0x03,0xF0,0x1C,0x1C,0x00,0x60,
    0x00,0x1C,0x00,0x00,0x7F,0xFF,0xFF,0xF8,0x7F,0xFF,0xFF,0xF8,0x00,0x70,0x1C,0x00,
    0x00,0xE0,0x38,0x00,0x00,0xF0,0x30,0x00,0x00,0xFF,0xE0,0x00,0x00,0x0F,0xF0,0x00,
    0x00,0x07,0xFE,0x00,0x00,0x3F,0x1F,0xC0,0x0F,0xFC,0x03,0xE0,0x3F,0xE0,0x00,0xC0,
    0x1C,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
  },
  { /* 颖 */
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x1C,0x00,0x00,0x00,0x1C,0x10,0x00,0x00,
    0x1C,0x7B,0xFF,0xF0,0x0D,0xF3,0xDC,0xF0,0x0F,0x80,0x1C,0x00,0x0C,0x00,0x18,0x00,
    0x0C,0x08,0x18,0x00,0x0F,0xF9,0xFF,0xE0,0x0F,0xF9,0xFF,0xE0,0x00,0x01,0xC0,0x60,
    0x00,0x01,0xC0,0x60,0x00,0xF9,0xCC,0x60,0x1F,0xF9,0xCC,0x60,0x1F,0xC1,0xCC,0x60,
    0x01,0xC1,0xCC,0x60,0x01,0xC1,0xCC,0x60,0x3F,0xFD,0xCC,0x60,0x3F,0xFD,0xCC,0x60,
    0x03,0xC1,0xCC,0x60,0x03,0xD1,0xD8,0x60,0x07,0xF8,0x18,0x00,0x0F,0xDC,0x39,0x00,
    0x0D,0xCC,0x33,0x80,0x19,0xC0,0x71,0xE0,0x79,0xC1,0xE0,0xF0,0x11,0xC7,0xC0,0x70,
    0x01,0xC3,0x00,0x20,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
  },
};


static void lcd_delay_ms(uint32_t ms)
{
    while (ms-- > 0u) { dht_delay_cycles(72000UL); }   /* 72MHz: 1ms=72000周期 */
}

static void lcd_wr_cmd(uint16_t c) { LCD_CMD  = c; }
static void lcd_wr_dat(uint16_t d) { LCD_DATA = d; }

/* ILI9341 初始化序列表：[命令, 数据个数, 数据...]，0xFF 结束 */
static const uint8_t ili9341_seq[] = {
    0xCF, 3, 0x00,0x83,0x30,
    0xED, 4, 0x64,0x03,0x12,0x81,
    0xE8, 3, 0x85,0x01,0x79,
    0xCB, 5, 0x39,0x2C,0x00,0x34,0x02,
    0xF7, 1, 0x20,
    0xEA, 2, 0x00,0x00,
    0xC0, 1, 0x1D,              /* PWCTR1 */
    0xC1, 1, 0x12,              /* PWCTR2 */
    0xC5, 2, 0x33,0x3F,         /* VMCTR1 */
    0xC7, 1, 0xB5,              /* VMCTR2 */
    0x36, 1, 0x48,              /* MADCTL: 竖屏 240x320 (MX=1,BGR=1) 与野火官方例程一致 */
    0x3A, 1, 0x55,              /* COLMOD: 16bit/pixel */
    0xB1, 2, 0x00,0x1B,         /* FRCTRL1 */
    0xB6, 4, 0x0A,0x82,0x27,0x00,
    0xF2, 1, 0x00,              /* 关闭 3Gamma */
    0x26, 1, 0x01,              /* Gamma set */
    0xE0, 16, 0x1F,0x1A,0x18,0x0A,0x0F,0x09,0x4B,0x66,0x3F,0x0B,0x1A,0x05,0x06,0x17,0x02,0x00,
    0xE1, 16, 0x00,0x19,0x1B,0x05,0x10,0x06,0x34,0x66,0x30,0x04,0x12,0x16,0x15,0x2E,0x34,0x1F,
    0xFF
};

static void lcd_init(void)
{
    uint32_t k = 0UL;

    /* 时钟：GPIOD/GPIOE(APB2) + FSMC(AHB) */
    RCC->APB2ENR |= GPIOD_EN | GPIOE_EN;
    RCC_AHBENR   |= FSMC_EN;

    /* GPIOD CRL: PD0,PD1,PD4,PD5,PD7 = 复用推挽50MHz(0xB) */
    GPIOD->CRL &= ~((0xFUL<<0)|(0xFUL<<4)|(0xFUL<<16)|(0xFUL<<20)|(0xFUL<<28));
    GPIOD->CRL |=  ((0xBUL<<0)|(0xBUL<<4)|(0xBUL<<16)|(0xBUL<<20)|(0xBUL<<28));
    /* GPIOD CRH: PD8,PD9,PD10,PD11,PD14,PD15 复用推挽; PD12 推挽输出(背光) */
    GPIOD->CRH &= ~((0xFUL<<0)|(0xFUL<<4)|(0xFUL<<8)|(0xFUL<<12)|
                    (0xFUL<<16)|(0xFUL<<24)|(0xFUL<<28));
    GPIOD->CRH |=  ((0xBUL<<0)|(0xBUL<<4)|(0xBUL<<8)|(0xBUL<<12)|
                    (0x3UL<<16)|(0xBUL<<24)|(0xBUL<<28));

    /* 【查LCD驱动·步骤2】GPIO 一配好就点亮背光(低电平点亮, 野火官方一致)。
       提前点亮既排除"卡在 lcd_init 后半段导致背光永远不亮", 也作为执行流程探针。 */
    LCD_BL_L();

    /* GPIOE CRL: PE1 通用推挽(RST, 与野火官方 GPIO_Mode_Out_PP 一致),
       PE7 复用推挽(FSMC_D4); PE4/PE6(DHT11) 不动。
       PE1 若配成 0xB(复用推挽), 引脚由外设驱动, LCD_RST_H/L 的 BSRR/BRR 将失效。 */
    GPIOE->CRL &= ~((0xFUL<<4)|(0xFUL<<28));
    GPIOE->CRL |=  ((0x3UL<<4)|(0xBUL<<28));
    /* GPIOE CRH: PE8-PE15 复用推挽50MHz (FSMC D5-D12) */
    GPIOE->CRH = 0xBBBBBBBBUL;

    /* FSMC Bank1 NE1: SRAM, 16bit, 写使能, 扩展模式(读写时序独立), 模式A */
    FSMC_BCR1  = (1UL<<0)|(1UL<<4)|(1UL<<12)|(1UL<<14);
    FSMC_BTR1  = (0x0FUL<<8)|(0x0FUL<<0);   /* 读: DATAST=15 ADDSET=15 */
    FSMC_BWTR1 = (0x0FUL<<8)|(0x0FUL<<0);   /* 写: DATAST=15 ADDSET=15 */

    /* 硬件复位 */
    LCD_RST_H(); lcd_delay_ms(5u);
    LCD_RST_L(); lcd_delay_ms(20u);
    LCD_RST_H(); lcd_delay_ms(120u);

    /* 关键①：ILI9341 上电默认处于睡眠模式(SLEEP IN)，必须先发 0x11 退出睡眠，
       再延时 120ms 等内部稳压/振荡稳定，然后才能配置寄存器、开显示。
       顺序按数据手册：复位 -> SLEEP OUT -> 配置 -> DISPLAY ON。
       缺这一步会导致背光亮但整屏纯白、GRAM 刷不进任何内容。 */
    lcd_wr_cmd(0x11u);          /* SLEEP OUT: 退出睡眠模式 */
    lcd_delay_ms(120u);

    /* 下发初始化序列 */
    while (ili9341_seq[k] != 0xFFu) {
        uint8_t cmd = ili9341_seq[k++];
        uint8_t n   = ili9341_seq[k++];
        lcd_wr_cmd((uint16_t)cmd);
        while (n-- > 0u) { lcd_wr_dat((uint16_t)ili9341_seq[k++]); }
    }
    lcd_delay_ms(20u);
    /* 【修黄屏】ILI9341 一旦处于显示反相(INVON 0x21)，写进 GRAM 的 0x001F(蓝)
       会被按位取反成 0xFFE0 输出，整屏就变成纯黄——这正是现在看到的现象。
       显式关闭反相 + 回到正常显示模式，保证颜色按写入值原样输出。 */
    lcd_wr_cmd(0x20u);          /* DISPLAY INVERSION OFF */
    lcd_wr_cmd(0x13u);          /* NORMAL DISPLAY MODE ON */
    lcd_delay_ms(10u);
    lcd_wr_cmd(0x29u);          /* DISPLAY ON */
    LCD_BL_ON();                /* 背光点亮(按极性) */
}

static void lcd_set_window(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1)
{
    lcd_wr_cmd(0x2Au);
    lcd_wr_dat((uint16_t)(x0 >> 8)); lcd_wr_dat((uint16_t)(x0 & 0xFFu));
    lcd_wr_dat((uint16_t)(x1 >> 8)); lcd_wr_dat((uint16_t)(x1 & 0xFFu));
    lcd_wr_cmd(0x2Bu);
    lcd_wr_dat((uint16_t)(y0 >> 8)); lcd_wr_dat((uint16_t)(y0 & 0xFFu));
    lcd_wr_dat((uint16_t)(y1 >> 8)); lcd_wr_dat((uint16_t)(y1 & 0xFFu));
    lcd_wr_cmd(0x2Cu);          /* 写 GRAM */
}

static void lcd_fill_rect(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1, uint16_t color)
{
    uint32_t n = (uint32_t)(x1 - x0 + 1u) * (uint32_t)(y1 - y0 + 1u);
    lcd_set_window(x0, y0, x1, y1);
    while (n-- > 0UL) { LCD_DATA = LCD_PIX(color); }
}

static uint16_t g_lcdBg = CLR_BLACK;   /* 当前背景色：字符绘制时用它填背景 */

static void lcd_clear(uint16_t color)
{
    g_lcdBg = color;
    lcd_fill_rect(0u, 0u, (uint16_t)(LCD_W-1u), (uint16_t)(LCD_H-1u), color);
}

/* 单字符：5x7 点阵按 scale 倍放大。
 * 关键改进：一次 set_window 覆盖整个字符区域后连续写 GRAM。
 * 旧实现每个亮点都 set_window 一次，大字时上万次命令交互，极慢且易失败。 */
static void lcd_draw_char(uint16_t x, uint16_t y, char ch, uint16_t fg, uint8_t scale)
{
    uint8_t c, i, j, k, m;
    uint8_t rowbits;
    uint16_t px, py, color;
    if ((uint8_t)ch < 0x20u || (uint8_t)ch > 0x7Eu) { ch = ' '; }
    c = (uint8_t)((uint8_t)ch - 0x20u);
    px = (uint16_t)(x + 5u*scale - 1u);
    py = (uint16_t)(y + 7u*scale - 1u);
    if (px >= LCD_W || py >= LCD_H) { return; }
    lcd_set_window(x, y, px, py);              /* 一次设置整个字符窗口 */
    for (j=0u; j<7u; j++) {                    /* 逐行 */
        rowbits = 0u;
        for (i=0u; i<5u; i++) {                /* 字库按列存：取第i列在第j行的位 */
            if ((font5x7[c][i] & (uint8_t)(1u<<j)) != 0u) { rowbits |= (uint8_t)(1u<<i); }
        }
        for (m=0u; m<scale; m++) {             /* 行方向放大 */
            for (i=0u; i<5u; i++) {
                color = ((rowbits & (uint8_t)(1u<<i)) != 0u) ? fg : g_lcdBg;
                for (k=0u; k<scale; k++) { LCD_DATA = LCD_PIX(color); }   /* 列方向放大 */
            }
        }
    }
}

static void lcd_show_string(uint16_t x, uint16_t y, const char *str, uint16_t fg, uint8_t scale)
{
    uint16_t cx = x;
    while (*str != '\0') {
        if ((uint32_t)cx + 6u*scale > LCD_W) { break; }
        lcd_draw_char(cx, y, *str, fg, scale);
        cx = (uint16_t)(cx + 6u*scale);
        str++;
    }
}

/* 绘制一个 32x32 汉字（idx: 0=娄 1=颖），一次设窗口连续写 GRAM */
static void lcd_draw_hz(uint16_t x, uint16_t y, uint8_t idx, uint16_t fg)
{
    uint8_t row, byte, colbits;
    uint16_t col;
    if (idx > 1u) { return; }
    if ((uint32_t)x + 32u > LCD_W || (uint32_t)y + 32u > LCD_H) { return; }
    lcd_set_window(x, y, (uint16_t)(x+31u), (uint16_t)(y+31u));
    for (row=0u; row<32u; row++) {
        for (col=0u; col<4u; col++) {
            byte = hz32[idx][row*4u + col];
            for (colbits=0u; colbits<8u; colbits++) {
                LCD_DATA = LCD_PIX(((byte & (uint8_t)(1u<<(7u-colbits)))!=0u) ? fg : g_lcdBg);
            }
        }
    }
}

/* 字符串居中显示：按字符数估算宽度 */
static void lcd_show_string_center(uint16_t y, const char *str, uint16_t fg, uint8_t scale)
{
    uint16_t len=0u, w;
    const char *p = str;
    while (*p != '\0') { len++; p++; }
    w = (uint16_t)(len * 6u * scale);
    if (w >= LCD_W) { w = LCD_W - 1u; }
    lcd_show_string((uint16_t)((LCD_W - w)/2u), y, str, fg, scale);
}

static uint8_t fmt_u8(char *out, uint8_t v)
{
    uint8_t n=0u, t=0u;
    uint16_t x = (uint16_t)v;
    while (x >= 10u) { x -= 10u; t++; }
    if (t > 0u) { out[n++] = (char)('0' + t); }
    out[n++] = (char)('0' + x);
    return n;
}
static uint8_t ones_u8(uint8_t v)
{
    while (v >= 10u) { v = (uint8_t)(v - 10u); }
    return v;
}
static void oled_line_value(char *out, const char *label, uint8_t iv, uint8_t dv, const char *unit)
{
    uint8_t k=0u;
    while (*label != '\0') { out[k++] = *label++; }
    k = (uint8_t)(k + fmt_u8(&out[k], iv));
    out[k++] = '.';
    out[k++] = (char)('0' + ones_u8(dv));
    while (*unit != '\0') { out[k++] = *unit++; }
    out[k] = '\0';
}
/* 设置某个 IRQ 的抢占优先级（4 位，高 4 位有效）；必须 >=5 才能在 ISR 调 FreeRTOS API */
static void nvic_set_priority(uint32_t irqn, uint32_t prio)
{
    volatile uint8_t *ip = (volatile uint8_t *)0xE000E400UL;
    ip[irqn] = (uint8_t)(prio << 4);
}

static void exti_key_init(void)
{
    RCC->APB2ENR |= AFIO_EN;
    AFIO->EXTICR1 &= ~((uint32_t)0xFUL);        AFIO->EXTICR1 |= (EXTI_SRC_PA<<0);
    AFIO->EXTICR4 &= ~((uint32_t)0xFUL<<4);     AFIO->EXTICR4 |= (EXTI_SRC_PC<<4);
    EXTI->RTSR |= EXTI0_LINE|EXTI13_LINE;
    EXTI->FTSR &= ~(EXTI0_LINE|EXTI13_LINE);
    EXTI->IMR  |= EXTI0_LINE|EXTI13_LINE;
    EXTI->PR    = EXTI0_LINE|EXTI13_LINE;

    nvic_set_priority(EXTI0_IRQn, 6);
    nvic_set_priority(EXTI15_10_IRQn, 6);
    NVIC_ISER0 = (1UL<<(EXTI0_IRQn & 0x1FUL));
    NVIC_ISER1 = (1UL<<((EXTI15_10_IRQn-32UL)&0x1FUL));
}

static void usart1_init(void)
{
    RCC->APB2ENR |= USART1_EN;
    GPIOA->CRH &= ~(((uint32_t)0xFUL<<4)|((uint32_t)0xFUL<<8));
    GPIOA->CRH |=  (((uint32_t)0xBUL<<4)|((uint32_t)0x4UL<<8));
    g_txHead=0UL; g_txTail=0UL;
    USART1->BRR = USART_BRR_115200;
    USART1->CR1 = USART_CR1_UE|USART_CR1_TE|USART_CR1_RE|USART_CR1_RXNEIE;
    nvic_set_priority(USART1_IRQn, 6);          /* >=5，可在 ISR 用 FromISR API */
    NVIC_ISER1 = (1UL<<(USART1_IRQn-32UL));
}

/* ---------------- 中断服务：只做最轻量的入队 ---------------- */
void USART1_IRQHandler(void)
{
    uint32_t sr = USART1->SR;
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    uint8_t c;

    if ((sr & USART_SR_RXNE) != 0UL) {
        c = (uint8_t)USART1->DR;
        tx_push(c);                                       /* 回显 */
        xQueueSendFromISR(g_qCmd, &c, &xHigherPriorityTaskWoken);
        g_echoStarted = 1u;
    }
    if ((sr & USART_SR_TXE) != 0UL) {
        if (g_txTail != g_txHead) {
            USART1->DR = (uint32_t)g_txBuf[g_txTail];
            g_txTail++;
            if (g_txTail >= TX_BUF_SIZE) { g_txTail = 0UL; }
        } else {
            USART1->CR1 &= ~USART_CR1_TXEIE;
        }
    }
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

void EXTI0_IRQHandler(void)
{
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    uint8_t ev = 1u;
    if ((EXTI->PR & EXTI0_LINE)!=0UL) {
        EXTI->PR = EXTI0_LINE;
        EXTI->IMR &= ~EXTI0_LINE;
        xQueueSendFromISR(g_qKey, &ev, &xHigherPriorityTaskWoken);
    }
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

void EXTI15_10_IRQHandler(void)
{
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    uint8_t ev = 2u;
    if ((EXTI->PR & EXTI13_LINE)!=0UL) {
        EXTI->PR = EXTI13_LINE;
        EXTI->IMR &= ~EXTI13_LINE;
        xQueueSendFromISR(g_qKey, &ev, &xHigherPriorityTaskWoken);
    }
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

/* ================= 五个功能子任务（由主任务 App_Task 创建）================= */

/* 子任务1：LED —— 亮 500ms / 灭 500ms 交替，每轮换色 */
static void Task_LED(void *arg)
{
    TickType_t xLastWake = xTaskGetTickCount();
    (void)arg;
    for (;;) {
        if (g_ledRun != 0u) {
            uint8_t r,g,b;
            taskENTER_CRITICAL();
            g_ledIdx++;
            if (g_ledIdx >= RAINBOW_COLORS) { g_ledIdx = 0u; }
            r = rainbow[g_ledIdx][0]; g = rainbow[g_ledIdx][1]; b = rainbow[g_ledIdx][2];
            set_rgb(r,g,b);
            taskEXIT_CRITICAL();
            vTaskDelayUntil(&xLastWake, pdMS_TO_TICKS(500));

            set_rgb(0u,0u,0u);
            vTaskDelayUntil(&xLastWake, pdMS_TO_TICKS(500));
        } else {
            xLastWake = xTaskGetTickCount();
            set_rgb(0u,0u,0u);
            vTaskDelay(pdMS_TO_TICKS(50));
        }
    }
}

/* 子任务2：BEEP —— 根据全局标志周期性同步硬件状态 */
static void Task_BEEP(void *arg)
{
    (void)arg;
    for (;;) {
        beep_hw_set(g_beeperOn);
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

/* 子任务4：CMD（串口中断实验）—— 命令 1 灯亮/2 灯灭/3 蜂鸣/4 停/0 全关 */
static void Task_CMD(void *arg)
{
    uint8_t c;
    (void)arg;
    for (;;) {
        if (xQueueReceive(g_qCmd, &c, portMAX_DELAY) == pdTRUE) {
            switch (c) {
                case '1': g_ledRun=1u; g_ledIdx=(uint8_t)(RAINBOW_COLORS-1u); break;
                case '2': g_ledRun=0u; set_rgb(0u,0u,0u); break;
                case '3': g_beeperOn=1u; break;
                case '4': g_beeperOn=0u; break;
                case '0': g_ledRun=0u; g_beeperOn=0u; set_rgb(0u,0u,0u); break;
                case '5': g_blPolarity = (g_blPolarity==0u)?1u:0u; LCD_BL_ON(); break;  /* 背光极性反转(保险) */
                default: break;
            }
        }
    }
}

/* 子任务3：KEY —— 20ms 消抖后动作，与串口命令等效 */
static void Task_KEY(void *arg)
{
    uint8_t ev;
    (void)arg;
    for (;;) {
        if (xQueueReceive(g_qKey, &ev, portMAX_DELAY) == pdTRUE) {
            vTaskDelay(pdMS_TO_TICKS(20));
            if (ev == 1u) {
                /* K1 = 蜂鸣器开关（原 K2 功能移过来） */
                if ((GPIOA->IDR & KEY1_PIN)!=0UL) {
                    g_beeperOn = (g_beeperOn!=0u) ? 0u : 1u;
                }
                EXTI->PR=EXTI0_LINE; EXTI->IMR|=EXTI0_LINE;
            } else if (ev == 2u) {
                /* K2 = 切换 Smart Band 3 页（与触屏换页共用同一页号，循环 +1）
                 *      同时翻转七彩灯开关：按一次开灯/换页，再按一次关灯/换页 */
                if ((GPIOC->IDR & KEY2_PIN)!=0UL) {
                    g_oledMode = (uint8_t)((g_oledMode + 1u) % 3u);
                    g_ledRun   = (g_ledRun != 0u) ? 0u : 1u;
                    if (g_ledRun == 0u) { set_rgb(0u, 0u, 0u); }
                }
                EXTI->PR=EXTI13_LINE; EXTI->IMR|=EXTI13_LINE;
            }
        }
    }
}

/* 子任务5：DHT11 —— 每 2s 读一次并上传温湿度 */
static void Task_DHT11(void *arg)
{
    TickType_t xLastWake = xTaskGetTickCount();
    (void)arg;
    vTaskDelayUntil(&xLastWake, pdMS_TO_TICKS(2000));
    for (;;) {
        taskENTER_CRITICAL();
        classroom_task();
        taskEXIT_CRITICAL();
        vTaskDelayUntil(&xLastWake, pdMS_TO_TICKS(2000));
    }
}


/* ============ 【验证步骤5】XPT2046 电阻触摸（软件模拟 SPI，全部写在 main.c） ============
 * 野火指南者官方引脚：PENIRQ=PE4(低=按下), CS=PD13, CLK=PE0, MOSI=PE2, MISO=PE3
 * 插入位置：main.c 约 890 行，Task_DHT11 之后、lcd_hline 之前。
 * 本步只做"点屏幕任意位置切页"，不做坐标校准/蓝条热区，避免校准误差点不中。 */
#define TP_CS_H()     (GPIOD->BSRR = (1UL<<13))
#define TP_CS_L()     (GPIOD->BRR  = (1UL<<13))
#define TP_CLK_H()    (GPIOE->BSRR = (1UL<<0))
#define TP_CLK_L()    (GPIOE->BRR  = (1UL<<0))
#define TP_MOSI_H()   (GPIOE->BSRR = (1UL<<2))
#define TP_MOSI_L()   (GPIOE->BRR  = (1UL<<2))
#define TP_MISO       ((GPIOE->IDR & (1UL<<3)) != 0UL)
#define TP_PRESSED()  ((GPIOE->IDR & (1UL<<4)) == 0UL)

static void tp_spi_delay(void)
{
    volatile uint32_t i;
    for (i=0UL; i<8UL; i++) { }
}

static uint8_t tp_spi_rw(uint8_t tx)
{
    uint8_t i, rx=0u;
    for (i=0u; i<8u; i++) {
        TP_CLK_L();
        if ((tx & 0x80u)!=0u) { TP_MOSI_H(); } else { TP_MOSI_L(); }
        tx = (uint8_t)(tx<<1);
        tp_spi_delay();
        TP_CLK_H();
        rx = (uint8_t)((rx<<1) | (TP_MISO ? 1u : 0u));
        tp_spi_delay();
    }
    TP_CLK_L();
    return rx;
}

static uint16_t tp_read_adc(uint8_t cmd)
{
    uint8_t hi, lo;
    uint16_t v;
    TP_CS_L();
    (void)tp_spi_rw(cmd);
    hi = tp_spi_rw(0x00u);
    lo = tp_spi_rw(0x00u);
    TP_CS_H();
    v = (uint16_t)(((uint16_t)hi<<8) | (uint16_t)lo);
    return (uint16_t)(v >> 3);          /* 12bit 有效值 */
}

static void touch_init(void)
{
    /* 【触屏换页】XPT2046 软件 SPI 四脚 + PENIRQ 精确按位配置。
       只动 GPIOE->CRL 的 PE0/PE2/PE3/PE4 (bit0-19) 和 GPIOD->CRH 的 PD13(bit20-23)，
       完全不碰 PE7/PE8-15 (FSMC 数据线) 与 PD0/1/4/5/7/8-11/12/14/15 (FSMC/背光)，
       所以不会破坏 LCD 显示。GPIOD 时钟已由 lcd_init() 打开。 */
    GPIOE->CRL &= ~((0xFUL<<0)|(0xFUL<<8)|(0xFUL<<12)|(0xFUL<<16));
    GPIOE->CRL |=  ((0x3UL<<0)|(0x3UL<<8)|(0x8UL<<12)|(0x8UL<<16));
    /* PE0=CLK 推挽, PE2=MOSI 推挽, PE3=MISO 上拉输入, PE4=PENIRQ 上拉输入 */
    GPIOE->BSRR = (1UL<<4);
    GPIOD->CRH &= ~(0xFUL<<20);
    GPIOD->CRH |=  (0x3UL<<20);        /* PD13 = TP_CS 通用推挽 */
    GPIOD->BSRR = (1UL<<13);           /* CS 空闲高 */
}

/* 【触屏换页】按下判定双保险：PENIRQ 低，或 XPT2046 X 坐标落在有效区间。
   即使 PENIRQ 引脚没接好/接触不良，也能靠读坐标判断按下；
   无按下时 ADC 值接近 0 或 0xFFF，落在 200~4000 之外。 */
static uint8_t tp_pressed(void)
{
    uint16_t x;
    if (TP_PRESSED()) { return 1u; }
    x = tp_read_adc(0xD0u);
    if ((x > 200u) && (x < 4000u)) { return 1u; }
    return 0u;
}

/* 返回 1 = 检测到一次按下（靠 PENIRQ 硬件信号，不依赖坐标/校准/ADC），并等松手防连切 */
static uint8_t touch_tap(void)
{
    uint32_t guard;
    if (!TP_PRESSED()) { return 0u; }
    guard=0UL;
    while (TP_PRESSED() && guard<200000UL) { guard++; }
    return 1u;
}


/* ============ MPU6050 软件 I2C + 计步（PB6=SCL, PB7=SDA）============
 * 目标：只有实际晃动时 g_steps 才 +1，静止时绝不增加。
 * 算法：50Hz 读三轴加速度，合量 |ax|+|ay|+|az| 与缓慢跟随的基线比较；
 *       差值超阈值 + 距上步 >250ms + 必须先回落到低阈值重新武装，才记一步。
 *       静止时基线收敛到当前姿态 -> 差值≈0 -> 不触发；温度漂移/放置角度也被吸收。
 * 阈值调整：STEP_THR 调大=更不灵敏，调小=更灵敏；STEP_MIN_MS 防一次晃动连计。 */
#define MPU_SCL_H()   (GPIOB->BSRR = (1UL<<6))
#define MPU_SCL_L()   (GPIOB->BRR  = (1UL<<6))
#define MPU_SDA_H()   (GPIOB->BSRR = (1UL<<7))   /* 开漏：写 1 = 释放总线，靠上拉变高 */
#define MPU_SDA_L()   (GPIOB->BRR  = (1UL<<7))
#define MPU_SDA_GET() ((GPIOB->IDR & (1UL<<7)) != 0UL)
#define MPU_ADDR      0xD0u        /* 0x68<<1, AD0=GND */
#define STEP_THR      3500L        /* 晃动判定阈值(LSB)，越大越不灵敏 */
#define STEP_REARM    1800L        /* 差值回落到该值以下才允许下一步 */
#define STEP_MIN_MS   250u        /* 两步最小间隔(ms) */

static volatile uint8_t g_mpuOk;   /* 1=MPU6050 在线(WHO_AM_I=0x68) */

static void i2c_d(void) { dht_delay_cycles(360UL); }   /* ~5us @72MHz，约 100kHz */

static void i2c_start(void)
{
    MPU_SDA_H(); MPU_SCL_H(); i2c_d();
    MPU_SDA_L(); i2c_d();
    MPU_SCL_L();
}

static void i2c_stop(void)
{
    MPU_SCL_L(); MPU_SDA_L(); i2c_d();
    MPU_SCL_H(); i2c_d();
    MPU_SDA_H(); i2c_d();
}

/* 返回 0 = 收到 ACK */
static uint8_t i2c_wr(uint8_t b)
{
    uint8_t i, ack;
    for (i=0u; i<8u; i++) {
        MPU_SCL_L();
        if ((b & 0x80u)!=0u) { MPU_SDA_H(); } else { MPU_SDA_L(); }
        i2c_d(); MPU_SCL_H(); i2c_d();
        b = (uint8_t)(b<<1);
    }
    MPU_SCL_L(); MPU_SDA_H(); i2c_d(); MPU_SCL_H(); i2c_d();
    ack = MPU_SDA_GET() ? 1u : 0u;
    MPU_SCL_L(); i2c_d();
    return ack;
}

/* nack=1 发 NACK(最后一字节)，nack=0 发 ACK */
static uint8_t i2c_rd(uint8_t nack)
{
    uint8_t i, b=0u;
    MPU_SDA_H();
    for (i=0u; i<8u; i++) {
        MPU_SCL_L(); i2c_d();
        MPU_SCL_H(); i2c_d();
        b = (uint8_t)((b<<1) | (MPU_SDA_GET() ? 1u : 0u));
    }
    MPU_SCL_L();
    if (nack!=0u) { MPU_SDA_H(); } else { MPU_SDA_L(); }
    i2c_d(); MPU_SCL_H(); i2c_d();
    MPU_SCL_L(); MPU_SDA_H(); i2c_d();
    return b;
}

static uint8_t mpu_wr_reg(uint8_t reg, uint8_t val)
{
    uint8_t ack;
    i2c_start(); ack = i2c_wr(MPU_ADDR);
    if (ack==0u) { ack = i2c_wr(reg); }
    if (ack==0u) { ack = i2c_wr(val); }
    i2c_stop();
    return ack;
}

static uint8_t mpu_rd_buf(uint8_t reg, uint8_t *buf, uint8_t n)
{
    uint8_t i, ack;
    i2c_start(); ack = i2c_wr(MPU_ADDR);
    if (ack==0u) { ack = i2c_wr(reg); }
    if (ack!=0u) { i2c_stop(); return 1u; }
    i2c_start(); ack = i2c_wr((uint8_t)(MPU_ADDR | 1u));
    if (ack!=0u) { i2c_stop(); return 1u; }
    for (i=0u; i<n; i++) { buf[i] = i2c_rd((uint8_t)(i==(uint8_t)(n-1u))); }
    i2c_stop();
    return 0u;
}

static void mpu_init(void)
{
    uint8_t id = 0u;
    /* 只动 PB6(bit24-27)/PB7(bit28-31)，不碰 RGB 用的 PB0/PB1/PB5 */
    GPIOB->CRL &= ~((0xFUL<<24)|(0xFUL<<28));
    GPIOB->CRL |=  ((0x3UL<<24)|(0x7UL<<28));   /* PB6 通用推挽, PB7 开漏 50MHz */
    MPU_SCL_H(); MPU_SDA_H();
    lcd_delay_ms(50u);
    /* 【触屏修复】mpu_init() 在调度器启动之前被调用，绝不能在这里用 uart_print()
       —— 它内部会 xSemaphoreTake(g_mtxPrint, portMAX_DELAY)，属于在调度器未启动时
       调用 FreeRTOS API，会把系统拖死/触发断言。只置标志，打印交给 App_Task。 */
    if ((mpu_rd_buf(0x75u, &id, 1u)!=0u) || (id!=0x68u)) {
        g_mpuOk = 0u;
        return;
    }
    (void)mpu_wr_reg(0x6Bu, 0x00u);   /* PWR_MGMT_1: 唤醒，时钟用内部 8M */
    (void)mpu_wr_reg(0x1Cu, 0x08u);   /* ACCEL_CONFIG: ±4g (8192 LSB/g) */
    (void)mpu_wr_reg(0x1Au, 0x04u);   /* CONFIG: DLPF 20Hz */
    g_mpuOk = 1u;
}

/* 子任务7：STEP —— 50Hz 采样 + 动态基线阈值计步，只在晃动时更新 g_steps */
static void Task_STEP(void *arg)
{
    uint8_t b[6];
    int32_t ax, ay, az, mag, base = 0, diff;
    uint32_t last = 0u, now;
    uint8_t armed = 1u;
    (void)arg;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(20));
        if (g_mpuOk == 0u) { continue; }
        if (mpu_rd_buf(0x3Bu, b, 6u) != 0u) { continue; }
        ax = (int32_t)(int16_t)(((uint16_t)b[0]<<8) | b[1]);
        ay = (int32_t)(int16_t)(((uint16_t)b[2]<<8) | b[3]);
        az = (int32_t)(int16_t)(((uint16_t)b[4]<<8) | b[5]);
        if (ax<0) { ax=-ax; } if (ay<0) { ay=-ay; } if (az<0) { az=-az; }
        mag = ax+ay+az;
        if (base == 0) { base = mag; continue; }    /* 首帧建立基线 */
        base += (mag - base) / 16;                   /* 缓慢跟随静止姿态(约 320ms) */
        diff = mag - base;
        if (diff<0) { diff=-diff; }
        now = xTaskGetTickCount();
        if ((diff > STEP_THR) && (armed!=0u) && ((now-last) >= pdMS_TO_TICKS(STEP_MIN_MS))) {
            g_steps++;
            last = now;
            armed = 0u;
        }
        if (diff < STEP_REARM) { armed = 1u; }       /* 必须先回落，防一次晃动连计 */
    }
}


/* 画一条水平分隔线 */
static void lcd_hline(uint16_t y, uint16_t color)
{
    lcd_fill_rect(0u, y, (uint16_t)(LCD_W-1u), (uint16_t)(y+1u), color);
}

/* 画进度条：外框浅蓝底 + 内部深蓝滑块（仿参考图） */
static void lcd_progress(uint16_t y, uint8_t percent)
{
    uint16_t fill;
    lcd_fill_rect(20u, y, 220u, (uint16_t)(y+22u), CLR_LBLUE);
    if (percent > 100u) { percent = 100u; }
    fill = (uint16_t)((200u * percent) / 100u);
    if (fill > 0u) { lcd_fill_rect(20u, y, (uint16_t)(20u+fill), (uint16_t)(y+22u), CLR_BLUE); }
}

/* ================= Smart Band 3页 UI 公共绘制件 =================
 * 只调用已有 lcd_fill_rect / lcd_show_string / lcd_draw_hz，不改底层驱动。
 * 注意：lcd_draw_char 用全局 g_lcdBg 填字符背景，所以每画完一块底色就要把
 * g_lcdBg 同步成该块底色，否则文字会带深蓝色方块。                        */

/* 标题条：8 段横向橙色渐变（仿参考照片左橙右浅橙） */
static const uint16_t s_orange[8] = {
    0xFA80u, 0xFAC0u, 0xFB00u, 0xFB40u, 0xFB80u, 0xFBC0u, 0xFC00u, 0xFC40u
};

/* 数字定宽格式化：width 位，不足用 pad 补齐 */
static uint8_t fmt_num(char *out, uint32_t v, uint8_t width, char pad)
{
    char t[10];
    uint8_t k = 0u, i, n = 0u;
    do { t[k++] = (char)('0' + (v % 10u)); v /= 10u; } while (v > 0u);
    for (i = k; i < width; i++) { out[n++] = pad; }
    while (k > 0u) { out[n++] = t[--k]; }
    out[n] = '\0';
    return n;
}

/* 橙色渐变标题条 + 标题 + 右上 "n/3" 蓝底页码 */
static void lcd_title_bar(const char *title, const char *num)
{
    uint8_t i;
    for (i = 0u; i < 8u; i++) {
        lcd_fill_rect((uint16_t)(20u + i*25u), 8u, (uint16_t)(44u + i*25u), 40u, s_orange[i]);
    }
    g_lcdBg = 0xFC00u;
    lcd_show_string(28u, 16u, title, CLR_WHITE, 2u);
    lcd_fill_rect(182u, 12u, 222u, 36u, CLR_BLUE);
    g_lcdBg = CLR_BLUE;
    lcd_show_string(184u, 18u, num, CLR_WHITE, 2u);
}

/* 淡紫卡片：白色细边框 + 淡紫底，y0..y1 为外框范围 */
static void lcd_panel(uint16_t y0, uint16_t y1)
{
    lcd_fill_rect(20u, y0, 220u, y1, CLR_WHITE);
    lcd_fill_rect(22u, (uint16_t)(y0+2u), 218u, (uint16_t)(y1-2u), CLR_PANEL);
    g_lcdBg = CLR_PANEL;
}

/* 浅黄按钮 + 居中蓝字（scale=2, 字宽 12px / 字高 14px） */
static void lcd_button(uint16_t x0, uint16_t x1, uint16_t y0, uint16_t y1, const char *s)
{
    uint16_t len = 0u, w, tx, ty;
    const char *p = s;
    while (*p != '\0') { len++; p++; }
    w  = (uint16_t)(len * 12u);
    tx = (uint16_t)((x0 + x1 - w) / 2u);
    ty = (uint16_t)((y0 + y1 - 14u) / 2u);
    lcd_fill_rect(x0, y0, x1, y1, CLR_BTN);
    g_lcdBg = CLR_BTN;
    lcd_show_string(tx, ty, s, CLR_BLUE, 2u);
}

/* ===== 1/3 页：Smart Band 计步主页（仿照片1） =====
 * STEPS / ENVIRONMENT(HUMI来自真实DHT11) / 传感器状态 / Motion > 按钮 */
static void lcd_show_page1(void)
{
    char buf[12];
    uint32_t secs = xTaskGetTickCount() / 1000UL;
    lcd_clear(CLR_BLUE);
    lcd_title_bar("Smart Band", "1/3");

    /* 卡片1：STEPS */
    lcd_panel(52u, 132u);
    lcd_show_string(28u, 60u, "STEPS", CLR_WHITE, 2u);
    fmt_num(buf, g_steps, 5u, '0');
    lcd_show_string(28u, 82u, buf, CLR_GRASS, 5u);       /* 绿色大字 00150 */
    lcd_fill_rect(28u, 114u, 212u, 128u, CLR_LBLUE);      /* 进度条底 */
    lcd_fill_rect(28u, 114u, 138u, 128u, CLR_BLUE);      /* 60% 填充 */
    g_lcdBg = CLR_LBLUE;
    lcd_show_string_center(116u, "12", CLR_BLUE, 1u);

    /* 卡片2：ENVIRONMENT */
    lcd_panel(138u, 212u);
    lcd_show_string(28u, 144u, "ENVIRONMENT", CLR_WHITE, 2u);
    lcd_show_string(28u, 168u, "HUMI", CLR_CYAN, 2u);
    if (g_dhtValid != 0u) { fmt_num(buf, g_humiInt, 2u, ' '); }
    else                  { buf[0]='-'; buf[1]='-'; buf[2]='\0'; }
    lcd_show_string(100u, 168u, buf, CLR_CYAN, 2u);
    lcd_show_string(28u, 190u, "RUN", CLR_WHITE, 2u);
    fmt_num(buf, secs, 6u, '0');
    lcd_show_string(100u, 190u, buf, CLR_WHITE, 2u);

    /* 卡片3：传感器状态 */
    lcd_panel(218u, 256u);
    lcd_show_string(28u, 230u, (g_dhtValid != 0u) ? "DHT11 OK" : "DHT11 --", CLR_GRASS, 2u);
    lcd_show_string(140u, 234u, (g_mpuOk!=0u) ? "MPU6050 OK" : "MPU6050 --", CLR_GRASS, 1u);

    /* 右下角 Motion > 按钮 */
    lcd_button(120u, 220u, 268u, 300u, "Motion >");
}

/* ===== 2/3 页：Motion（仿照片2） =====
 * 加速度/陀螺仪/温度/步数为占位显示，接上 MPU6050 后由数据替换 */
static void lcd_show_page2(void)
{
    char buf[12];
    lcd_clear(CLR_BLUE);
    lcd_title_bar("Motion", "2/3");

    lcd_panel(48u, 122u);
    lcd_show_string(28u, 54u, "ACCELEROMETER (raw)", CLR_CYAN, 1u);
    lcd_show_string(28u, 84u, "X-3842 Y 15908 Z -284", CLR_WHITE, 1u);

    lcd_panel(128u, 202u);
    lcd_show_string(28u, 134u, "GYROSCOPE (raw)", CLR_CYAN, 1u);
    lcd_show_string(28u, 164u, "X -54 Y 31 Z 1", CLR_WHITE, 1u);

    lcd_panel(208u, 256u);
    lcd_show_string(28u, 224u, "TEMP", CLR_CYAN, 2u);
    if (g_dhtValid != 0u) { fmt_num(buf, g_tempInt, 2u, ' '); }
    else                  { buf[0]='-'; buf[1]='-'; buf[2]='\0'; }
    lcd_show_string(84u, 224u, buf, CLR_WHITE, 2u);
    lcd_show_string(112u, 224u, ".0 C", CLR_WHITE, 2u);
    lcd_show_string(152u, 224u, "STEP", CLR_GRASS, 2u);
    fmt_num(buf, g_steps, 5u, '0');
    lcd_show_string(160u, 244u, buf, CLR_GRASS, 1u);

    lcd_button(24u, 108u, 268u, 300u, "< Back");
    lcd_button(132u, 220u, 268u, 300u, "About >");
}

/* ===== 3/3 页：About 学生信息（保留原 P2 全部内容） ===== */
static void lcd_show_page3(void)
{
    lcd_clear(CLR_BLUE);
    lcd_title_bar("About", "3/3");

    lcd_panel(48u, 128u);
    lcd_draw_hz(88u, 56u, 0u, CLR_YELLOW);              /* 娄 */
    lcd_draw_hz(120u, 56u, 1u, CLR_YELLOW);             /* 颖 */
    lcd_show_string_center(98u, " LouYing ", CLR_CYAN, 2u);

    lcd_panel(134u, 186u);
    lcd_show_string(28u, 140u, "STUDENT ID", CLR_CYAN, 2u);
    lcd_show_string_center(162u, "249051191048", CLR_WHITE, 2u);

    lcd_panel(192u, 256u);
    lcd_show_string(28u, 200u, "IMUN", CLR_YELLOW, 2u);
    lcd_show_string(28u, 222u, "MAJOR", CLR_CYAN, 2u);
    lcd_show_string(28u, 242u, "APPLIED PHYSICS", CLR_WHITE, 1u);

    lcd_button(24u, 108u, 268u, 300u, "< Back");
}

/* ===== 消除闪烁：局部刷新动态数值 =====
 * 旧做法每 300ms lcd_clear() 全屏清屏 + 整页重画，76800 像素逐点写 GRAM 的过程
 * 肉眼可见，就是"老是闪"的根因。现在整页只在换页时画一次，平时只重画几个
 * 定宽数字块。lcd_draw_char 本身会用 g_lcdBg 填满整个字符矩形，等于自动擦掉
 * 旧数字，所以这里不需要额外的 lcd_fill_rect 擦除（少一次写屏 = 更不容易闪）。 */
static void lcd_refresh_dynamic(void)
{
    char buf[12];
    uint32_t secs;
    g_lcdBg = CLR_PANEL;               /* 所有动态数字都在淡紫卡片上 */
    if (g_oledMode == 0u) {
        fmt_num(buf, g_steps, 5u, '0');
        lcd_show_string(28u, 82u, buf, CLR_GRASS, 5u);          /* STEPS */
        if (g_dhtValid != 0u) { fmt_num(buf, g_humiInt, 2u, ' '); }
        else                  { buf[0]='-'; buf[1]='-'; buf[2]='\0'; }
        lcd_show_string(100u, 168u, buf, CLR_CYAN, 2u);         /* HUMI */
        secs = xTaskGetTickCount() / 1000UL;
        fmt_num(buf, secs, 6u, '0');
        lcd_show_string(100u, 190u, buf, CLR_WHITE, 2u);         /* RUN */
        lcd_show_string(28u, 230u, (g_dhtValid != 0u) ? "DHT11 OK" : "DHT11 --", CLR_GRASS, 2u);
    } else if (g_oledMode == 1u) {
        if (g_dhtValid != 0u) { fmt_num(buf, g_tempInt, 2u, ' '); }
        else                  { buf[0]='-'; buf[1]='-'; buf[2]='\0'; }
        lcd_show_string(84u, 224u, buf, CLR_WHITE, 2u);          /* TEMP */
        fmt_num(buf, g_steps, 5u, '0');
        lcd_show_string(160u, 244u, buf, CLR_GRASS, 1u);          /* STEP */
    }
    /* 3/3 About 页全静态，不需要刷新 */
}

/* 上电自检：lcd_init() 之后立即画一次 1/3 首页，确认整条绘制链路可用 */
static void lcd_show_blue_page(void)
{
    lcd_show_page1();
}

/* 子任务6：TFT LCD —— Smart Band 3页，触屏换页 + K2 换页（防闪版）。
 * 换页检测：触屏用 tp_pressed()（PENIRQ 低 或 XPT2046 X 坐标有效）边沿触发，
 *           点屏任意处 -> 下一页循环 1/3->2/3->3/3->1/3；20ms 轮询、连续 2 周期确认。
 *           K2 在 Task_KEY 里改同一个 g_oledMode，这里比较 g_oledLast 统一捕获。
 * 防闪关键：只有页号变化才整页重绘一次；不换页时每 1s 只刷几个定宽数字块，
 *           绝不 lcd_clear() 全屏清屏。20ms 轮询只做检测，不写屏。 */
static void Task_OLED(void *arg)
{
    uint8_t tp_prev = 0u, tp_cnt = 0u;
    uint32_t last_refresh = 0u;
    (void)arg;
    for (;;) {
        uint8_t tp_now = tp_pressed();
        uint32_t now = xTaskGetTickCount();
        /* 【触屏修复】20ms 轮询 + 连续 2 周期按下确认：
           ① 不再调 touch_tap()，去掉忙等松手长时间占住 OLED 任务；
           ② 滤掉 DHT11 探测 PE4 时把 PENIRQ 拉低约 20ms 造成的假触摸毛刺；
           ③ tp_prev 保证按住不放只换一页，松手后才响应下一次按下。
           这里只做检测，不写屏，防闪逻辑完全不变。 */
        if (tp_now != 0u) {
            if (tp_cnt < 2u) { tp_cnt++; }
            if ((tp_cnt >= 2u) && (tp_prev == 0u)) {
                g_oledMode = (uint8_t)((g_oledMode + 1u) % 3u);
                tp_prev = 1u;
            }
        } else { tp_cnt = 0u; tp_prev = 0u; }
        if (g_oledMode != g_oledLast) {
            g_oledLast = g_oledMode;
            if      (g_oledMode == 0u) { lcd_show_page1(); }
            else if (g_oledMode == 1u) { lcd_show_page2(); }
            else                      { lcd_show_page3(); }
            last_refresh = now;         /* 刚整页画过，数值已是最新 */
        } else if ((now - last_refresh) >= pdMS_TO_TICKS(1000)) {
            last_refresh = now;
            lcd_refresh_dynamic();      /* 只重画数字小块，不清全屏 */
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

/* ================= 主任务 App_Task：创建并管理 6 个子任务 ================= */
static void App_Task(void *arg)
{
    (void)arg;

    uart_print("\r\n================================\r\n");
    uart_print(" STM32F103VET6  FreeRTOS  MAIN -> 5 CHILDREN\r\n");
    uart_print(" 1=LED ON  2=LED OFF  3=BEEP ON  4=BEEP OFF  0=ALL OFF\r\n");
    uart_print(" DHT11 TEMP/HUMI every 2s (PE6/JP4 or PE4/E4)\r\n");
    /* 【触屏修复】MPU6050 在线状态在调度器启动后打印（原在 mpu_init() 里违规调用 uart_print） */
    if (g_mpuOk != 0u) { uart_print("MPU6050 ONLINE - step counter ready\r\n"); }
    else               { uart_print("MPU6050 OFFLINE - check PB6/PB7\r\n"); }
    uart_print("================================\r\n");

    /* 主任务负责创建全部 5 个功能子任务 —— 体现"主任务管理子任务" */
    xTaskCreate(Task_LED,    "LED",    128, NULL, 3, &g_hLED);
    xTaskCreate(Task_BEEP,   "BEEP",   128, NULL, 2, &g_hBEEP);
    xTaskCreate(Task_KEY,    "KEY",    128, NULL, 3, &g_hKEY);
    xTaskCreate(Task_CMD,    "CMD",    128, NULL, 4, &g_hCMD);
    xTaskCreate(Task_DHT11,  "DHT",    256, NULL, 2, &g_hDHT);
    xTaskCreate(Task_OLED,    "OLED",   512, NULL, 2, &g_hOLED);
    xTaskCreate(Task_STEP,    "STEP",   256, NULL, 1, NULL);  /* 【触屏修复】降到 1，不与 OLED(2) 抢时间片 */

    /* 管理循环：主任务常驻，周期性打印 READY；子任务由调度器独立运行。
       需要时可在此用保存的句柄做 vTaskSuspend/vTaskResume/vTaskDelete。 */
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        if (g_echoStarted == 0u) {
            static uint8_t readyCnt = 0u;
            if (readyCnt < 3u) {
                uart_print("READY - send 1/2/3/4/0 to control\r\n");
                readyCnt++;
            }
        }
    }
}

/* ---------------- main：初始化硬件 + 建 RTOS 对象 + 创建主任务 + 启动调度器 ---------------- */
int main(void)
{
    /* 内核对象：必须在使能 USART1/EXTI 中断之前创建，保证 ISR 中句柄有效 */
    g_qCmd  = xQueueCreate(16, sizeof(uint8_t));
    g_qKey  = xQueueCreate(8,  sizeof(uint8_t));
    g_mtxPrint = xSemaphoreCreateMutex();

    gpio_init();
    tim3_pwm_init();
    tim1_beep_init();
    rgb_gpio_to_af();
    exti_key_init();
    usart1_init();
    dwt_init();
    lcd_init();                        /* 初始化 ILI9341 TFT LCD (FSMC) */
    mpu_init();                        /* 软件 I2C(PB6/PB7) 探测 MPU6050，自检页据此显示在线状态 */
    g_oledMode=0u; g_oledLast=0u; g_dhtValid=0u; g_steps=0u;  /* 默认 1/3 页；自检已画首页，任务不再整页重绘 */
    /* 上电自检：不等 RTOS 任务，立即画一次 1/3 首页。
       若这样仍白屏，则问题在 LCD 驱动/硬件；若能看到，则任务调度正常。 */
    lcd_show_blue_page();
    g_blPolarity=0u;                   /* 背光默认低电平点亮 */

    g_ledRun=0u; g_ledIdx=(uint8_t)(RAINBOW_COLORS-1u); g_beeperOn=0u; g_echoStarted=0u;
    set_rgb(0u,0u,0u);
    beep_hw_set(0u);

    g_dhtSel=0u; g_dhtShownSel=0xFFu;
    dht_select(0u); GPIOE->BSRR=g_dhtMask; GPIOE->CRL &= ~((uint32_t)0xFUL<<g_dhtShift); GPIOE->CRL |= ((uint32_t)0x8UL<<g_dhtShift);
    dht_select(1u); GPIOE->BSRR=g_dhtMask; GPIOE->CRL &= ~((uint32_t)0xFUL<<g_dhtShift); GPIOE->CRL |= ((uint32_t)0x8UL<<g_dhtShift);

    /* 【验证步骤5】触摸初始化放在 DHT11 引脚探测之后，确保 PE4(PENIRQ) 最终配成上拉输入 */
    touch_init();

    /* 仅创建一个主任务；5 个子任务由主任务创建 */
    xTaskCreate(App_Task, "APP", 256, NULL, 5, NULL);

    vTaskStartScheduler();

    for (;;) { }
}
