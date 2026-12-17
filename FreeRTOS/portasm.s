;/*-----------------------------------------------------------
; * portasm.s — FreeRTOS Cortex-M3 (RVDS/Keil) 上下文切换汇编
; *
; * 从 port.c 抽出的 4 个嵌入式汇编函数，改用 armasm 汇编器编译。
; * 原因：本机 armcc V5.05 编译 __asm 函数会异常退出且不产出 .o。
; * 逻辑与官方 RVDS/ARM_CM3/port.c 完全一致。
; *----------------------------------------------------------*/

        AREA    |.text|, CODE, READONLY, ALIGN=2
        PRESERVE8
        THUMB

; configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY = 5, 左移 (8-4)=4 位 -> 0x50
configMAX_SYSCALL_INTERRUPT_PRIORITY EQU 0x50

;------- 外部全局符号 -------
        EXTERN  pxCurrentTCB
        EXTERN  uxCriticalNesting
        EXTERN  vTaskSwitchContext

;------- 导出符号 -------
; 注意：FreeRTOSConfig.h 里的 #define vPortSVCHandler SVC_Handler 等宏
; 只对 C 文件生效，对汇编文件无效。因此这里必须直接导出向量表所需的名字
; SVC_Handler / PendSV_Handler，否则会链接到 startup 的弱定义(B . 死循环)，
; 导致调度器启动后第一个任务无法运行（灯不亮、串口无输出的根因）。
        EXPORT  SVC_Handler             ; = vPortSVCHandler
        EXPORT  PendSV_Handler          ; = xPortPendSVHandler
        EXPORT  vPortGetIPSR
        EXPORT  prvStartFirstTask


;/*-----------------------------------------------------------
; * void SVC_Handler( void );  (原 vPortSVCHandler)
; * SVC 异常：恢复第一个任务的上下文并跳到线程模式
; *----------------------------------------------------------*/
SVC_Handler
        ldr     r3, =pxCurrentTCB       ; 取 pxCurrentTCB 地址
        ldr     r1, [r3]                ; TCB 指针
        ldr     r0, [r1]                ; TCB 首成员 = 任务栈顶
        ldmia   r0!, {r4-r11}           ; 弹出 r4-r11
        msr     psp, r0                 ; 恢复任务栈指针
        isb
        mov     r0, #0
        msr     basepri, r0             ; 开中断
        orr     r14, #0x0d              ; 返回线程模式, 使用 PSP
        bx      r14
        nop


;/*-----------------------------------------------------------
; * static void prvStartFirstTask( void );
; * 启动第一个任务：复位 MSP, 开中断, 触发 SVC
; *----------------------------------------------------------*/
prvStartFirstTask
        ldr     r0, =0xE000ED08         ; VTOR
        ldr     r0, [r0]
        ldr     r0, [r0]                ; 初始 MSP
        msr     msp, r0
        cpsie   i
        cpsie   f
        dsb
        isb
        svc     0
        nop
        nop


;/*-----------------------------------------------------------
; * void PendSV_Handler( void );  (原 xPortPendSVHandler)
; * PendSV 异常：保存当前任务上下文, 切换后恢复新任务上下文
; *----------------------------------------------------------*/
PendSV_Handler
        mrs     r0, psp
        isb
        ldr     r3, =pxCurrentTCB
        ldr     r2, [r3]

        stmdb   r0!, {r4-r11}           ; 保存 r4-r11
        str     r0, [r2]                ; 新栈顶存入 TCB 首成员

        stmdb   sp!, {r3, r14}
        mov     r0, #configMAX_SYSCALL_INTERRUPT_PRIORITY
        msr     basepri, r0
        dsb
        isb
        bl      vTaskSwitchContext
        mov     r0, #0
        msr     basepri, r0
        ldmia   sp!, {r3, r14}

        ldr     r1, [r3]
        ldr     r0, [r1]
        ldmia   r0!, {r4-r11}           ; 恢复 r4-r11
        msr     psp, r0
        isb
        bx      r14
        nop


;/*-----------------------------------------------------------
; * uint32_t vPortGetIPSR( void );
; * 读 IPSR 返回当前中断号（configASSERT 用）
; *----------------------------------------------------------*/
vPortGetIPSR
        mrs     r0, ipsr
        bx      r14

        ALIGN   2
        END
