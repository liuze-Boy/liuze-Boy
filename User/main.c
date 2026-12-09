/**
  ******************************************************************************
  * @file    main.c
  * @brief   野火 F103 指南者：蜂鸣器 + 七彩 RGB 灯
  *
  *  现象：上电蜂鸣器“滴”一声，然后 RGB 灯在
  *        红→黄→绿→青→蓝→紫→白 之间平滑渐变，循环不停，
  *        每进入一种新颜色，蜂鸣器短鸣一次。
  *
  *  硬件连接（野火指南者 STM32F103VET6）：
  *    蜂鸣器 BEEP -> PA8    高电平鸣叫（经三极管驱动，有源蜂鸣器）
  *    RGB  R      -> PB5    TIM3_CH2（需要 TIM3 部分重映射）
  *    RGB  G      -> PB0    TIM3_CH3
  *    RGB  B      -> PB1    TIM3_CH4
  *    三个 LED 的阳极经限流电阻接 3V3，属于“低电平点亮”，
  *    所以亮度要反过来算：CCR 越大越暗，CCR=255 是全灭。
  ******************************************************************************
  */

#include "stm32f10x.h"

/* ------------------------------ 引脚定义 ------------------------------ */
#define BEEP_PORT       GPIOA
#define BEEP_PIN        GPIO_Pin_8
#define BEEP_ON()       GPIO_SetBits(BEEP_PORT, BEEP_PIN)      /* 高电平：响   */
#define BEEP_OFF()      GPIO_ResetBits(BEEP_PORT, BEEP_PIN)    /* 低电平：停   */

#define RGB_PORT        GPIOB
#define RGB_R_PIN       GPIO_Pin_5      /* TIM3_CH2 */
#define RGB_G_PIN       GPIO_Pin_0      /* TIM3_CH3 */
#define RGB_B_PIN       GPIO_Pin_1      /* TIM3_CH4 */

/* ------------------------------ 参数定义 ------------------------------ */
#define PWM_MAX         255u            /* 8 位 PWM，占空比 0~255 */
#define COLOR_STEPS     24u             /* 两种颜色之间的过渡步数，越大越顺滑 */
#define STEP_MS         20u             /* 每一步停留时间(ms) */

/* ------------------------------------------------------------------
 * 说明：GPIO、RCC 用标准库函数；
 *       TIM3 为了少往工程里加文件，这里用寄存器直接配置，
 *       每一条都标注了等价的库函数，对照着看就行。
 * ------------------------------------------------------------------ */

/* 毫秒级延时：SysTick 计数，不开中断 */
static void delay_ms(uint32_t ms)
{
    SysTick->LOAD = SystemCoreClock / 1000u - 1u;
    SysTick->VAL  = 0u;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;

    while (ms > 0u)
    {
        /* COUNTFLAG 置位说明数满 1ms，读 CTRL 会自动清标志 */
        while ((SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk) == 0u)
        {
        }
        ms--;
    }

    SysTick->CTRL = 0u;
}

/* ---------------------------- 蜂鸣器 ---------------------------- */
static void beep_init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

    GPIO_InitStructure.GPIO_Pin   = BEEP_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(BEEP_PORT, &GPIO_InitStructure);

    BEEP_OFF();                 /* 上电先不响 */
}

/* 响 ms 毫秒（阻塞式） */
static void beep_ms(uint32_t ms)
{
    BEEP_ON();
    delay_ms(ms);
    BEEP_OFF();
}

/* ------------------------- RGB 灯 PWM 初始化 ------------------------- */
static void led_pwm_init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    /* 1. 开时钟：GPIOB、AFIO（重映射必须开 AFIO）、TIM3 */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);

    /* 2. PB5 / PB0 / PB1 配成复用推挽，引脚交给 TIM3 输出波形 */
    GPIO_InitStructure.GPIO_Pin   = RGB_R_PIN | RGB_G_PIN | RGB_B_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(RGB_PORT, &GPIO_InitStructure);

    /* 3. TIM3_CH2 默认在 PA7，板子上接的是 PB5，所以要开“部分重映射” */
    GPIO_PinRemapConfig(GPIO_PartialRemap_TIM3, ENABLE);

    /* 4. 时基（等价于 TIM_TimeBaseInit）
     *    72MHz / 72 = 1MHz 计数，1MHz / 256 = 约 3.9kHz，看不出闪烁 */
    TIM3->PSC = 72 - 1;
    TIM3->ARR = PWM_MAX;

    /* 5. 通道 2/3/4 设成 PWM1 模式并开预装载（等价于 TIM_OCxInit）
     *    OCxM = 110 即 PWM 模式 1：计数值 < CCRx 时输出高电平 */
    TIM3->CCMR1 = (6u << 12) | (1u << 11);              /* OC2M=110, OC2PE=1 */
    TIM3->CCMR2 = (6u << 4)  | (1u << 3)                /* OC3M=110, OC3PE=1 */
                | (6u << 12) | (1u << 11);              /* OC4M=110, OC4PE=1 */

    /* 6. 打开三路输出，启动计数器 */
    TIM3->CCER  = TIM_CCER_CC2E | TIM_CCER_CC3E | TIM_CCER_CC4E;
    TIM3->CR1   = TIM_CR1_ARPE;
    TIM3->EGR   = TIM_EGR_UG;                           /* 立即装载 PSC/ARR */
    TIM3->CR1  |= TIM_CR1_CEN;

    /* 7. 上电先全灭（低电平点亮，CCR 给满才是灭） */
    TIM3->CCR2 = PWM_MAX;
    TIM3->CCR3 = PWM_MAX;
    TIM3->CCR4 = PWM_MAX;
}

/* 设置颜色，r/g/b 取 0~255，表示三路亮度 */
static void set_rgb(uint8_t r, uint8_t g, uint8_t b)
{
    /* 低电平点亮：亮度越大，CCR 越小 */
    TIM3->CCR2 = (uint16_t)(PWM_MAX - r);
    TIM3->CCR3 = (uint16_t)(PWM_MAX - g);
    TIM3->CCR4 = (uint16_t)(PWM_MAX - b);
}

/* ------------------------- 七种关键颜色 ------------------------- */
/* 红 黄 绿 青 蓝 紫 白 红（最后一个回到起点，用来首尾相接） */
static const uint8_t KeyColor[8][3] =
{
    {255u,   0u,   0u},     /* 红 */
    {255u, 255u,   0u},     /* 黄 */
    {  0u, 255u,   0u},     /* 绿 */
    {  0u, 255u, 255u},     /* 青 */
    {  0u,   0u, 255u},     /* 蓝 */
    {255u,   0u, 255u},     /* 紫 */
    {255u, 255u, 255u},     /* 白 */
    {255u,   0u,   0u}      /* 回到红 */
};

int main(void)
{
    uint8_t  i, step;
    uint16_t k1, k2;
    uint8_t  r, g, b;

    beep_init();                /* PA8 蜂鸣器 */
    led_pwm_init();             /* TIM3 三路 PWM */

    beep_ms(80);                /* 上电提示音 */
    delay_ms(300);

    while (1)
    {
        /* 依次走完 7 段颜色过渡：红→黄→绿→青→蓝→紫→白 */
        for (i = 0u; i < 7u; i++)
        {
            beep_ms(40);        /* 换颜色时“滴”一声 */

            for (step = 0u; step < COLOR_STEPS; step++)
            {
                k1 = (uint16_t)(COLOR_STEPS - 1u - step);   /* 起点颜色权重 */
                k2 = (uint16_t)step;                        /* 终点颜色权重 */

                r = (uint8_t)((KeyColor[i][0] * k1 + KeyColor[i + 1][0] * k2) / (COLOR_STEPS - 1u));
                g = (uint8_t)((KeyColor[i][1] * k1 + KeyColor[i + 1][1] * k2) / (COLOR_STEPS - 1u));
                b = (uint8_t)((KeyColor[i][2] * k1 + KeyColor[i + 1][2] * k2) / (COLOR_STEPS - 1u));

                set_rgb(r, g, b);
                delay_ms(STEP_MS);
            }
        }
    }
}
