/**
 * ************************************************************************
 * usart_cmd_all_in_one.c —— ?????:SysTick + ????(??????main ???????)
 * ---------------------------------------------------------------------------
 * ????????:?? main.c?bsp_key_beep*.c?bsp_usart_echo.c?
 *   bsp_usart_cmd.c/.h?app_main*.c ??????,?????
 *?????? main(),????????? .c ????,?????????
 *
 * ??(?????????,????):
 *   '1'  ??   '2'  ??   '3'  ????   '4'  ????   '0'  ??
 *
 * ???????? 100ms,? SysTick ???
 *   '1' ???:100ms ? / 100ms ???;'3' ?????:100ms ? / 100ms ??
 *   ???? CMD_PERIOD_MS=100 ? s_ms_ticks ??,??????,???????
 *   ???"??/?? 100ms ????",? CMD_ONESHOT ?? 1?
 *   ?????/???,? CMD_LED_PULSE ? CMD_BEEP_PULSE ?? 0?
 *
 * ?? SysTick ????????
 *   ?? bsp_key_beep.c / bsp_key_beep_exti.c ??
 *       while(1) { Delay_ms(1); s_tick++; ... }   (??????????,
 *       ????????????,??? CPU)
 *   ????? Cortex-M3 ?? SysTick:HCLK=72MHz,LOAD=71999,
 *       TICKINT ? 1ms ??? SysTick_Handler,s_ms_ticks++?
 *   ???????????????,???????
 *
 * ????? STM32F103VET6(???):
 *   USB???:J11 USB-MINI -> U6 CH340G -> PA9(USART1_TX) / PA10(USART1_RX)
 *   RGB LED :??? 3V3,PB5=? / PB0=? / PB1=?,?????(????=?)
 *   BEEP    :PA8,?????? / ????(BEEP_ACTIVE_LOW=0)
 *   ??    :system_stm32f10x.c ??? SYSCLK_FREQ_72MHz,
 *            PCLK2 ??? = 72MHz,BRR = 72000000/115200 = 625(???)
 *
 * ??????,??? STM32 ???,??????? stm32f10x_usart.c?
 * ??????? SysTick_Handler / USART1_IRQHandler ???????????
 * ************************************************************************
 */

#include <stdint.h>
/* ?????:??? bsp_usart_cmd.h ???????,?? <stdint.h> */

/* --------------------------- ????? ----------------------------------- */
#define CMD_HCLK             72000000UL  /* HCLK = SYSCLK = 72MHz */
#define CMD_SYSTICK_HZ       1000UL      /* SysTick ????:1000Hz = 1ms */
#define CMD_BAUD             115200UL
#define CMD_RX_SIZE          16u         /* ????,??? 2 ?? */
#define CMD_PERIOD_MS        100u        /* ??????????:100ms */
#define CMD_LED_PULSE        1u         /* 1='1' ??????;0=?? */
#define CMD_BEEP_PULSE       1u         /* 1='3' ???????;0=??? */
#define CMD_ONESHOT          0u         /* 1=??/???? 100ms ???? */
#define CMD_ECHO_REPLY       1u         /* 1=??????????,???? */
#define CMD_BANNER           1u         /* 1=???????? */
#define BEEP_ACTIVE_LOW      0u         /* ????:PA8 ????????? */

/* --------------------------- ????? ----------------------------------- */
#define RCC_BASE             0x40021000UL
#define GPIOA_BASE           0x40010800UL
#define GPIOB_BASE           0x40010C00UL
#define USART1_BASE           0x40013800UL
#define NVIC_BASE            0xE000E000UL
#define SYSTICK_BASE          0xE000E010UL

#define RCC_APB2ENR          (*(volatile uint32_t *)(RCC_BASE     + 0x18UL))
#define GPIOA_CRH            (*(volatile uint32_t *)(GPIOA_BASE   + 0x04UL))
#define GPIOA_ODR            (*(volatile uint32_t *)(GPIOA_BASE   + 0x0CUL))
#define GPIOA_BSRR           (*(volatile uint32_t *)(GPIOA_BASE   + 0x10UL))
#define GPIOB_CRL            (*(volatile uint32_t *)(GPIOB_BASE   + 0x00UL))
#define GPIOB_BSRR           (*(volatile uint32_t *)(GPIOB_BASE   + 0x10UL))

#define USART1_SR            (*(volatile uint32_t *)(USART1_BASE  + 0x00UL))
#define USART1_DR            (*(volatile uint32_t *)(USART1_BASE  + 0x04UL))
#define USART1_BRR           (*(volatile uint32_t *)(USART1_BASE  + 0x08UL))
#define USART1_CR1           (*(volatile uint32_t *)(USART1_BASE  + 0x0CUL))
#define USART1_CR2           (*(volatile uint32_t *)(USART1_BASE  + 0x10UL))
#define USART1_CR3           (*(volatile uint32_t *)(USART1_BASE  + 0x14UL))

#define NVIC_ISER1           (*(volatile uint32_t *)(NVIC_BASE    + 0x104UL)) /* IRQ 32~63 */

#define SYSTICK_CTRL         (*(volatile uint32_t *)(SYSTICK_BASE + 0x00UL))
#define SYSTICK_LOAD         (*(volatile uint32_t *)(SYSTICK_BASE + 0x04UL))
#define SYSTICK_VAL          (*(volatile uint32_t *)(SYSTICK_BASE + 0x08UL))

/* ----------------------------- ??? ------------------------------------- */
#define RCC_IOPAEN           (1UL << 2)
#define RCC_IOPBEN           (1UL << 3)
#define RCC_USART1EN         (1UL << 14)

#define SR_RXNE              (1UL << 5)
#define SR_TXE               (1UL << 7)

#define CR1_RE               (1UL << 2)
#define CR1_TE               (1UL << 3)
#define CR1_RXNEIE           (1UL << 5)
#define CR1_UE               (1UL << 13)

#define USART1_IRQn          37u
#define NVIC_ISER1_USART1    (1UL << (USART1_IRQn - 32u))

#define SYSTICK_ENABLE       (1UL << 0)
#define SYSTICK_TICKINT      (1UL << 1)
#define SYSTICK_CLKSOURCE    (1UL << 2)   /* 1=???? HCLK,0=HCLK/8 */

/* LED ??:BSRR ? 16 ?? 1 -> ??? -> ? */
#define LED_R_PIN            (1UL << 5)
#define LED_G_PIN            (1UL << 0)
#define LED_B_PIN            (1UL << 1)
#define LED_ALL              (LED_R_PIN | LED_G_PIN | LED_B_PIN)
#define LED_ON()             (GPIOB_BSRR = (LED_ALL << 16))
#define LED_OFF()            (GPIOB_BSRR =  LED_ALL)

#define BEEP_PIN             (1UL << 8)
#if BEEP_ACTIVE_LOW
#define BEEP_ON()            (GPIOA_BSRR = (BEEP_PIN << 16))  /* ??? = ? */
#define BEEP_OFF()           (GPIOA_BSRR =  BEEP_PIN)         /* ??? = ? */
#else
#define BEEP_ON()            (GPIOA_BSRR =  BEEP_PIN)
#define BEEP_OFF()           (GPIOA_BSRR = (BEEP_PIN << 16))
#endif

#define CMD_RX_MASK          (uint8_t)(CMD_RX_SIZE - 1u)

/* -------------------- ????????????? -------------------------- */
static volatile uint32_t s_ms_ticks   = 0UL;    /* SysTick 1ms ?? */
static volatile uint8_t  s_cmd_buf[CMD_RX_SIZE];
static volatile uint8_t  s_cmd_head   = 0u;     /* ??? */
static volatile uint8_t  s_cmd_tail   = 0u;     /* ???? */

static uint8_t  s_led_enable  = 0u;             /* '1' ? 1,'2'/'0' ? 0 */
static uint8_t  s_led_level   = 0u;             /* ??????? */
static uint32_t s_led_tick    = 0UL;            /* ????? SysTick ?? */

static uint8_t  s_beep_enable = 0u;             /* '3' ? 1,'4'/'0' ? 0 */
static uint8_t  s_beep_level  = 0u;             /* ???????? */
static uint32_t s_beep_tick   = 0UL;            /* ????? SysTick ?? */

/* ------------------------------ ???? ---------------------------------- */
static void Cmd_SendByte(uint8_t ch)
{
    while ((USART1_SR & SR_TXE) == 0UL) { }
    USART1_DR = (uint32_t)ch;
}

static void Cmd_Reply(const char *str)
{
#if CMD_ECHO_REPLY
    while (*str != '\0') {
        Cmd_SendByte((uint8_t)*str);
        str++;
    }
#else
    (void)str;
#endif
}

/* ?? SysTick ???????(?????;??????) */
static void Cmd_DelayMs(uint32_t ms)
{
    uint32_t start = s_ms_ticks;
    while ((uint32_t)(s_ms_ticks - start) < ms) { }
}

/* ?? 100ms ??:? SysTick ? s_ms_ticks ??,??? CPU ?? */
static void Cmd_LedPulsed(void)
{
    if ((s_led_enable == 0u) ||
        ((uint32_t)(s_ms_ticks - s_led_tick) < CMD_PERIOD_MS)) {
        return;
    }
#if CMD_ONESHOT
    s_led_enable = 0u;
    LED_OFF();                              /* ?? 100ms ???? */
#else
    s_led_tick  = s_ms_ticks;
    s_led_level = (uint8_t)(s_led_level == 0u);
    if (s_led_level != 0u) {
        LED_ON();
    } else {
        LED_OFF();
    }
#endif
}

/* ???? 100ms ??:??,?????? SysTick ?? */
static void Cmd_BeepPulsed(void)
{
    if ((s_beep_enable == 0u) ||
        ((uint32_t)(s_ms_ticks - s_beep_tick) < CMD_PERIOD_MS)) {
        return;
    }
#if CMD_ONESHOT
    s_beep_enable = 0u;
    BEEP_OFF();                             /* ?? 100ms ???? */
#else
    s_beep_tick  = s_ms_ticks;
    s_beep_level = (uint8_t)(s_beep_level == 0u);
    if (s_beep_level != 0u) {
        BEEP_ON();
    } else {
        BEEP_OFF();
    }
#endif
}

static void Cmd_Execute(uint8_t ch)
{
    switch (ch) {
    case '1':
        s_led_enable = 1u;
        s_led_level  = 1u;
        s_led_tick   = s_ms_ticks;
        LED_ON();                           /* ????,??? Process() ? SysTick ?? */
        Cmd_Reply("LED ON\r\n");
        break;
    case '2':
        s_led_enable = 0u;
        LED_OFF();
        Cmd_Reply("LED OFF\r\n");
        break;
    case '3':
        s_beep_enable = 1u;
        s_beep_level  = 1u;
        s_beep_tick   = s_ms_ticks;
        BEEP_ON();                          /* ????,??? Process() ? SysTick ?? */
        Cmd_Reply("BEEP ON\r\n");
        break;
    case '4':
        s_beep_enable = 0u;
        BEEP_OFF();
        Cmd_Reply("BEEP OFF\r\n");
        break;
    case '0':
        s_led_enable  = 0u;
        s_beep_enable = 0u;
        LED_OFF();
        BEEP_OFF();
        Cmd_Reply("ALL OFF\r\n");
        break;
    default:
        break;                              /* ????(? \r \n)?? */
    }
}

/* ------------------------------ ???? ---------------------------------- */
uint32_t UsartCmd_GetTick(void)
{
    return s_ms_ticks;
}

void UsartCmd_Init(void)
{
    /* 1. ???:GPIOA + GPIOB + USART1 */
    RCC_APB2ENR |= RCC_IOPAEN | RCC_IOPBEN | RCC_USART1EN;

    /* 2. ? GPIOA_CRH(pin8~15,?? 4 ?):
     *    PA8  -> bits[3:0]   ???? 50MHz = 0x3(BEEP)
     *    PA9  -> bits[7:4]   ????      = 0xB(USART1_TX)
     *    PA10 -> bits[11:8]  ????      = 0x8(USART1_RX)
     * ?????? 12 ?,??????? */
    GPIOA_CRH &= ~(0xFFFUL << 0);
    GPIOA_CRH |=  (0x3UL << 0) | (0xBUL << 4) | (0x8UL << 8);
    GPIOA_ODR |=  (1UL << 10);          /* ODR=1 ??? */

    /* 3. ? GPIOB_CRL:PB0/PB1/PB5 ???? 50MHz = 0x3
     *    PB0 -> bits[3:0],PB1 -> bits[7:4],PB5 -> bits[23:20] */
    GPIOB_CRL &= ~(0xFFUL << 0);
    GPIOB_CRL |=  (0x33UL << 0);
    GPIOB_CRL &= ~(0xFUL << 20);
    GPIOB_CRL |=  (0x3UL << 20);

    /* 4. ????(?? LED ???,PNP ??????) */
    LED_OFF();
    BEEP_OFF();

    /* 5. ? USART1:115200 8N1,?????,???? */
    USART1_CR1 = 0UL;
    USART1_CR2 = 0UL;                   /* 1 ??? */
    USART1_CR3 = 0UL;                   /* ? RTS/CTS */
    USART1_BRR = (CMD_HCLK / CMD_BAUD); /* 625 */
    USART1_CR1 = CR1_RE | CR1_TE | CR1_RXNEIE | CR1_UE;
    NVIC_ISER1 = NVIC_ISER1_USART1;

    /* 6. ? SysTick:1ms ????(????? Delay_ms ???)
     *    LOAD = HCLK/1000 - 1 = 71999;CLKSOURCE=1 ? HCLK ?? HCLK/8?
     *    SysTick ?????,??? NVIC_ISER,TICKINT ??????? */
    SYSTICK_CTRL = 0UL;
    SYSTICK_LOAD = (CMD_HCLK / CMD_SYSTICK_HZ) - 1UL;
    SYSTICK_VAL  = 0UL;
    SYSTICK_CTRL = SYSTICK_ENABLE | SYSTICK_TICKINT | SYSTICK_CLKSOURCE;

#if CMD_BANNER
    Cmd_Reply("SysTick 1ms + USART1 CMD Ready\r\n");
    Cmd_DelayMs(10);                    /* ??:????? SysTick ??,????? */
    Cmd_Reply("1:LED ON 2:LED OFF 3:BEEP ON 4:BEEP OFF 0:ALL OFF (100ms)\r\n");
#endif
}

void UsartCmd_Process(void)
{
    uint8_t ch;

    /* ????????????? */
    while (s_cmd_tail != s_cmd_head) {
        ch = s_cmd_buf[s_cmd_tail];
        s_cmd_tail = (uint8_t)((s_cmd_tail + 1u) & CMD_RX_MASK);
        Cmd_Execute(ch);
    }

    /* ?????? 100ms ??????? SysTick ????,?????? */
#if CMD_LED_PULSE
    Cmd_LedPulsed();
#endif
#if CMD_BEEP_PULSE
    Cmd_BeepPulsed();
#endif

    /* ??:????"?"??,????????????????
     * ??????????????,?????"???/???"? */
    if (s_beep_enable == 0u) {
        BEEP_OFF();
    }
    if (s_led_enable == 0u) {
        LED_OFF();
    }
}

/* --------------------------- ?????? --------------------------------- */
void SysTick_Handler(void)
{
    (void)SYSTICK_CTRL;                 /* ? CTRL ? COUNTFLAG */
    s_ms_ticks++;
}

void USART1_IRQHandler(void)
{
    uint8_t ch;
    uint8_t next;

    /* ? SR ?? DR ??????? RXNE / ORE ????? */
    if ((USART1_SR & SR_RXNE) != 0UL) {
        ch = (uint8_t)(USART1_DR & 0xFFUL);
        next = (uint8_t)((s_cmd_head + 1u) & CMD_RX_MASK);
        if (next != s_cmd_tail) {       /* ??????,????? */
            s_cmd_buf[s_cmd_head] = ch;
            s_cmd_head = next;
        }
    }
}

/* ------------------------------ ???? ---------------------------------- */
int main(void)
{
    UsartCmd_Init();

    while (1) {
        UsartCmd_Process();   /* ???:????????? 100ms ???? SysTick ?? */
    }
}