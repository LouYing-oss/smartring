/* ==========================================================================
 * Task06 USART1 RXNE interrupt echo —— 只按截图里的要求做（char 型）
 *
 * 图片内容（野火【霸天虎】多功能调试助手 V1.0，COM3 / 115200 / None / 8 / 1）：
 *   ---- Task06 USART1 RXNE interrupt echo ----
 *   Baud 115200 8-N-1. Type a char, MCU echoes it back.
 *   KEY1 toggles LED, KEY2 toggles BEEP (task5 kept).
 *   1
 *   1
 *   123
 *
 * 要求："整成 char 型，输 123 的时候只返回一个类似这样式的（一个字符）"
 *   char 只有 1 字节 = 8 位；串口 115200 8-N-1 一帧正好 1 个字节。
 *   RXNE 中断每收到 1 个字节进一次，所以 "123" 是 '1'、'2'、'3' 三帧
 *   分三次到达，程序一次只回一个字符 —— 这就是 char 型的必然结果，
 *   也就是截图里一行一个数的效果，不是 bug。
 *
 * 实现：只做 USART1 接收中断 + 逐字节回显，不含按键、灯、蜂鸣器、
 *       PWM、行缓冲、atoi/sprintf 等任何其它功能。
 *   中断里只读 DR 拿到 1 个 char 放进环形 FIFO，主循环逐个取出回显，
 *   ISR 保持最短；共享变量一律 volatile。
 *
 * 硬件：USART1 = PA9(TX 复用推挽) / PA10(RX 浮空输入)，115200 8-N-1。
 *       覆盖启动文件 startup_stm32f10x_hd.s 里 [WEAK] 的 USART1_IRQHandler，
 *       不需要改 Keil 工程文件，也不需要 NVIC 库文件。
 * 编码：UTF-8。
 * ========================================================================== */

#include "stm32f10x.h"

#define RX_FIFO_SIZE   32U        /* char 型环形缓冲：32 个字节 */

/* ISR 与主循环共享，必须 volatile */
static volatile char    g_rx_fifo[RX_FIFO_SIZE];
static volatile uint8_t g_rx_head = 0U;    /* ISR 写 */
static volatile uint8_t g_rx_tail = 0U;    /* 主循环读 */

/* --------------------- USART1 接收中断初始化 --------------------- */
static void USART1_Init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_USART1EN | RCC_APB2ENR_IOPAEN;

    /* PA9(TX) 复用推挽 50MHz = 0xB 在 CRH[7:4]；
     * PA10(RX) 浮空输入       = 0x4 在 CRH[11:8] */
    GPIOA->CRH = (GPIOA->CRH & ~0x00000FF0UL) | 0x000004B0UL;

    USART1->BRR = (uint16_t)(SystemCoreClock / 115200UL);   /* 72MHz -> 625 */
    USART1->CR1 = USART_CR1_RXNEIE | USART_CR1_TE
                | USART_CR1_RE | USART_CR1_UE;
    NVIC_EnableIRQ(USART1_IRQn);
}

/* --------------------- 发送 1 个 char（主循环里） --------------------- */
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

/* ============================== 中断服务函数 ==============================
 * RXNE：每收到 1 个字节（1 个 char）进一次。读 DR 会自动清 RXNE。
 * 这里只存一个 char，不在 ISR 里发送、不做延时。
 * ====================================================================== */
void USART1_IRQHandler(void)
{
    if ((USART1->SR & USART_SR_RXNE) != 0U) {
        char c = (char)(USART1->DR & 0xFFU);
        uint8_t next = (uint8_t)((g_rx_head + 1U) % RX_FIFO_SIZE);
        if (next != g_rx_tail) {          /* FIFO 未满才收，满了丢弃 */
            g_rx_fifo[g_rx_head] = c;
            g_rx_head = next;
        }
    }
}

/* -------------------------------- 主循环 -------------------------------- */
int main(void)
{
    USART1_Init();

    /* 与截图里的 banner 逐字一致 */
    USART1_SendStr("---- Task06 USART1 RXNE interrupt echo ----\r\n");
    USART1_SendStr("Baud 115200 8-N-1. Type a char, MCU echoes it back.\r\n");
    USART1_SendStr("KEY1 toggles LED, KEY2 toggles BEEP (task5 kept).\r\n");

    while (1) {
        /* char 型逐字节回显：一次只取 1 个字节原样发回去。
         * 助手发 "123" -> '1'、'2'、'3' 分三次回显，连起来显示成 123；
         * 发 "1" 就只回 1，正是截图里一行一个数的效果。 */
        if (g_rx_tail != g_rx_head) {
            char c = g_rx_fifo[g_rx_tail];
            g_rx_tail = (uint8_t)((g_rx_tail + 1U) % RX_FIFO_SIZE);
            USART1_SendChar(c);
        }
    }
}
