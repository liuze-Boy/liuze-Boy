;*******************************************************************************
;  FreeRTOS Cortex-M3 移植层汇编（ARM_CM3）
;
;  为什么单独放 .s：
;    Keil ARMCC 5.05 update 2 编译 port.c 里的 "__asm void" 函数会直接崩溃
;    （0xC0000409），所以把 4 个汇编函数搬到本文件交给 armasm 汇编。
;    逻辑与 FreeRTOS V10.4.3 的 port.c 完全一致：
;      SVC_Handler        <- vPortSVCHandler
;      PendSV_Handler     <- xPortPendSVHandler
;      prvStartFirstTask  <- prvStartFirstTask
;      vPortGetIPSR       <- vPortGetIPSR
;*******************************************************************************

    PRESERVE8
    THUMB

    AREA |.text|, CODE, READONLY, ALIGN=2

    EXTERN  pxCurrentTCB
    EXTERN  vTaskSwitchContext

    EXPORT  SVC_Handler
    EXPORT  PendSV_Handler
    EXPORT  prvStartFirstTask
    EXPORT  vPortGetIPSR

;-----------------------------------------------------------
; 启动第一个任务：恢复它的寄存器上下文，然后跳过去
;-----------------------------------------------------------
SVC_Handler
    ldr     r3, =pxCurrentTCB
    ldr     r1, [r3]
    ldr     r0, [r1]
    ldmia   r0!, {r4-r11}
    msr     psp, r0
    isb
    mov     r0, #0
    msr     basepri, r0
    orr     r14, r14, #0xd
    bx      r14

;-----------------------------------------------------------
; 上下文切换：保存当前任务 r4-r11，切到下一个任务再恢复
; basepri = configMAX_SYSCALL_INTERRUPT_PRIORITY = 5 << 4 = 0x50
;-----------------------------------------------------------
PendSV_Handler
    mrs     r0, psp
    isb

    ldr     r3, =pxCurrentTCB
    ldr     r2, [r3]

    stmdb   r0!, {r4-r11}
    str     r0, [r2]

    stmdb   sp!, {r3, r14}
    mov     r0, #0x50
    msr     basepri, r0
    dsb
    isb
    bl      vTaskSwitchContext
    mov     r0, #0
    msr     basepri, r0
    ldmia   sp!, {r3, r14}

    ldr     r1, [r3]
    ldr     r0, [r1]
    ldmia   r0!, {r4-r11}
    msr     psp, r0
    isb
    bx      r14
    nop

;-----------------------------------------------------------
; 用 VTOR 找到栈顶，重置 MSP，开中断，再 svc 0 进第一个任务
;-----------------------------------------------------------
prvStartFirstTask
    ldr     r0, =0xE000ED08
    ldr     r0, [r0]
    ldr     r0, [r0]
    msr     msp, r0
    cpsie   i
    cpsie   f
    dsb
    isb
    svc     0
    nop
    nop

;-----------------------------------------------------------
; 读 IPSR，用于断言"中断优先级是否越界"
;-----------------------------------------------------------
vPortGetIPSR
    mrs     r0, ipsr
    bx      r14

    END
