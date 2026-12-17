/*
 * FreeRTOSConfig.h — 野火“指南者” STM32F103VET6 (Cortex-M3, 72MHz)
 * 基于 FreeRTOS 官方 v202411.00，适配 Keil ARMCC (RVDS/ARM_CM3 port)。
 *
 * 关键：Cortex-M3 的中断优先级是“数值越小优先级越高”，且 STM32F103 只实现
 * 高 4 位。FreeRTOS 要求 SysTick/PendSV 为最低优先级，
 * 可调用 FreeRTOS API 的外设中断优先级必须 >= 5 (数值)。
 */
#ifndef FREERTOS_CONFIG_H
#define FREERTOS_CONFIG_H

/* 让 FreeRTOS 头文件知道使用了标准库（我们用 system_stm32f10x.c 提供 SystemInit） */
#define configUSE_PREEMPTION                    1
#define configUSE_IDLE_HOOK                     0
#define configUSE_TICK_HOOK                     0
#define configCPU_CLOCK_HZ                      (72000000UL)
#define configSYSTICK_CLOCK_HZ                   (9000000UL)  /* HCLK/8，port 默认用 CPU 时钟；这里显式给出 */
#define configTICK_RATE_HZ                       (1000)       /* 1ms 节拍 */
#define configMAX_PRIORITIES                     (7)
#define configMINIMAL_STACK_SIZE                 ((unsigned short)128)
#define configMAX_TASK_NAME_LEN                  (16)
#define configUSE_TRACE_FACILITY                 0
#define configUSE_16_BIT_TICKS                   0
#define configIDLE_SHOULD_YIELD                  1
#define configUSE_MUTEXES                        1
#define configUSE_RECURSIVE_MUTEXES              0
#define configUSE_COUNTING_SEMAPHORES            1
#define configQUEUE_REGISTRY_SIZE                0
#define configUSE_QUEUE_SETS                     0
#define configUSE_TIME_SLICING                   1
#define configUSE_APPLICATION_TASK_TAG           0
#define configUSE_TASK_NOTIFICATIONS             1
#define configTASK_NOTIFICATION_ARRAY_ENTRIES    1
#define configSUPPORT_DYNAMIC_ALLOCATION         1
#define configSUPPORT_STATIC_ALLOCATION          0
#define configCHECK_FOR_STACK_OVERFLOW           0
#define configUSE_TICKLESS_IDLE                  0

#define configTOTAL_HEAP_SIZE                    ((size_t)(20 * 1024))  /* F103VET6 64KB RAM，20KB 给 RTOS 堆 */

/* 软件定时器（本工程用到一次性的 LED 相位翻转，也可用任务延时替代，这里保留启用） */
#define configUSE_TIMERS                         1
#define configTIMER_TASK_PRIORITY                (3)
#define configTIMER_QUEUE_LENGTH                 8
#define configTIMER_TASK_STACK_DEPTH             128

/* Co-routine（不用） */
#define configUSE_CO_ROUTINES                    0
#define configMAX_CO_ROUTINE_PRIORITIES          (2)

/* INCLUDE 保护：按需裁剪 API */
#define INCLUDE_vTaskPrioritySet                 1
#define INCLUDE_uxTaskPriorityGet                1
#define INCLUDE_vTaskDelete                      1
#define INCLUDE_vTaskCleanUpResources            0
#define INCLUDE_vTaskSuspend                     1
#define INCLUDE_xTaskDelayUntil                  1
#define INCLUDE_vTaskDelay                       1
#define INCLUDE_eTaskGetState                    0
#define INCLUDE_xTaskGetIdleTaskHandle           0
#define INCLUDE_xTaskAbortDelay                  0
#define INCLUDE_xTaskGetHandle                   0
#define INCLUDE_uxTaskGetStackHighWaterMark       0
#define INCLUDE_xTaskGetCurrentTaskHandle        1
#define INCLUDE_xTaskGetSchedulerState           1
#define INCLUDE_vTaskKeyTakeFromISR              0

/* ============ Cortex-M3 中断优先级（必须） ============
 * STM32F103 只有 4 位优先级（0..15）。
 * configLIBRARY_LOWEST_INTERRUPT_PRIORITY = 15 → SysTick/PendSV 最低
 * configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY = 5 → 高于此优先级(数值<5)的
 *   中断里不能调用 FreeRTOS API；我们把 USART1/EXTI 设为 6，可安全用 FromISR API。
 */
#define configLIBRARY_LOWEST_INTERRUPT_PRIORITY           15
#define configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY      5

/* 以上为 lib 层优先级；下面把它们左移到寄存器高 4 位 */
#define configKERNEL_INTERRUPT_PRIORITY \
    ( configLIBRARY_LOWEST_INTERRUPT_PRIORITY << (8 - configPRIO_BITS) )
#define configMAX_SYSCALL_INTERRUPT_PRIORITY \
    ( configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY << (8 - configPRIO_BITS) )

/* configPRIO_BITS：STM32F103 = 4 位优先级 */
#ifndef configPRIO_BITS
  #define configPRIO_BITS 4
#endif

/* 断言：出错时停机，便于调试（不依赖 task.h，避免编译顺序问题） */
#define configASSERT( x )  if( ( x ) == 0 ) { for( ;; ); }

/* 新版本内核强制要求：任务通知数组长度显式定义 */
#define configTASK_NOTIFICATION_ARRAY_ENTRIES 1

/* 重定向：让 port 里的 SVC/PendSV/SysTick handler 名字与启动文件一致 */
#define vPortSVCHandler    SVC_Handler
#define xPortPendSVHandler PendSV_Handler
#define xPortSysTickHandler SysTick_Handler

#endif /* FREERTOS_CONFIG_H */
