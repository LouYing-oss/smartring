/*
 * main.c  ——  FreeRTOS 五任务工程入口
 *
 * 流程: BSP_Init() 初始化硬件 -> App_StartScheduler() 创建并启动五个任务
 * 启动调度器后, CPU 控制权交给 FreeRTOS, main 里的 while 永远不会执行到。
 */

#include "bsp.h"
#include "app_tasks.h"

int main(void)
{
    /* 1) 初始化硬件(时钟/GPIO/串口/EXTI/TIM6 时基) */
    BSP_Init();

    /* 2) 创建队列/信号量/五个任务, 并启动 FreeRTOS 调度器 */
    App_StartScheduler();

    /* 3) 调度器启动后不会执行到这里 */
    for (;;)
    {
    }
}
