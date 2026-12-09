/**
  ******************************************************************************
  * @file    main.c
  * @brief   野火 F103 指南者：蜂鸣器按摩尔斯码发出 SOS 求救信号
  *          硬件：蜂鸣器接 PA8，PA8 输出高电平时蜂鸣器响，低电平不响
  ******************************************************************************
  */

#include "stm32f10x.h"

/* ---------------------------- 硬件相关 ---------------------------- */
#define BEEP_PORT       GPIOA
#define BEEP_PIN        GPIO_Pin_8
#define BEEP_ON()       GPIO_SetBits(BEEP_PORT, BEEP_PIN)     /* 高电平：响   */
#define BEEP_OFF()      GPIO_ResetBits(BEEP_PORT, BEEP_PIN)   /* 低电平：不响 */

/* ------------------------- 摩尔斯码时间参数 ------------------------ */
/* 摩尔斯码以 1 个“点”的时长作为基本单位，其它时长都是它的整数倍       */
#define UNIT_MS         200u                  /* 1 个单位 = 200ms，调大整体变慢 */

#define T_DOT           (1u * UNIT_MS)        /* 点：响 1 个单位       */
#define T_DASH          (3u * UNIT_MS)        /* 划：响 3 个单位       */
#define T_GAP_SYMBOL    (1u * UNIT_MS)        /* 同字母内符号之间的停顿 */
#define T_GAP_LETTER    (3u * UNIT_MS)        /* 字母之间的停顿        */
#define T_GAP_WORD      (7u * UNIT_MS)        /* 两组 SOS 之间的停顿   */

/* ------------------------------------------------------------------
 * 说明：本工程已包含 stm32f10x_gpio.c、stm32f10x_rcc.c，
 *       因此直接使用标准外设库函数即可，无需额外添加文件。
 * ------------------------------------------------------------------ */

/* 毫秒级延时：用内核 SysTick 做 1ms 计时基准（不产生中断，不占用中断服务函数） */
static void delay_ms(uint32_t ms)
{
    SysTick->LOAD = SystemCoreClock / 1000u - 1u;
    SysTick->VAL  = 0u;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;

    while (ms > 0u)
    {
        /* COUNTFLAG 置位表示计满 1ms，读 CTRL 会自动清零该标志 */
        while ((SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk) == 0u)
        {
        }
        ms--;
    }

    SysTick->CTRL = 0u;
}

/* 蜂鸣器引脚初始化：PA8 推挽输出，默认不响 */
static void beep_init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

    GPIO_InitStructure.GPIO_Pin   = BEEP_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(BEEP_PORT, &GPIO_InitStructure);

    BEEP_OFF();
}

/* 响 ms 毫秒，然后关闭 */
static void beep_on_ms(uint32_t ms)
{
    BEEP_ON();
    delay_ms(ms);
    BEEP_OFF();
}

/* 摩尔斯“点”：嘀——响 1 个单位，再停顿 1 个单位（符号间隔） */
static void morse_dot(void)
{
    beep_on_ms(T_DOT);
    delay_ms(T_GAP_SYMBOL);
}

/* 摩尔斯“划”：嗒——响 3 个单位，再停顿 1 个单位（符号间隔） */
static void morse_dash(void)
{
    beep_on_ms(T_DASH);
    delay_ms(T_GAP_SYMBOL);
}

/* 一组 SOS：S(...) O(---) S(...) */
static void morse_sos(void)
{
    /* S：嘀 嘀 嘀 */
    morse_dot();
    morse_dot();
    morse_dot();
    /* 每个点后面已经停了 1 个单位，这里再补 2 个单位，凑成 3 个单位的字母间隔 */
    delay_ms(T_GAP_LETTER - T_GAP_SYMBOL);

    /* O：嗒 嗒 嗒 */
    morse_dash();
    morse_dash();
    morse_dash();
    delay_ms(T_GAP_LETTER - T_GAP_SYMBOL);

    /* S：嘀 嘀 嘀 */
    morse_dot();
    morse_dot();
    morse_dot();
    /* 再补 6 个单位，凑成 7 个单位的“词间隔”，即两组 SOS 之间的长停顿 */
    delay_ms(T_GAP_WORD - T_GAP_SYMBOL);
}

int main(void)
{
    beep_init();          /* 初始化 PA8 */

    while (1)
    {
        morse_sos();      /* 一直循环发送 SOS */
    }
}
