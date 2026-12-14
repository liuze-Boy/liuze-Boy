/**
  ******************************************************************************
  * @file    main.c
  * @brief   野火 F103 指南者（STM32F103VET6）：K1 控制蜂鸣器，K2 控制七彩灯
  *
  *  功能（两路互不影响）：
  *    K1（PA0）：按一下，蜂鸣器循环播放 SOS 报警声；再按一下，停止。
  *    K2（PC13）：按一下，七彩灯循环渐变；再按一下，熄灭。
  *
  *  硬件连接（依据《野火_指南者原理图_2020-05-06》）：
  *    蜂鸣器 BEEP -> PA8，高电平使 Q1(8050) 导通，蜂鸣器响
  *    RGB 灯 R -> PB5（TIM3_CH2）
  *    RGB 灯 G -> PB0（TIM3_CH3）
  *    RGB 灯 B -> PB1（TIM3_CH4）
  *           三路阳极经限流电阻接 3V3，引脚低电平时点亮，PWM 需要反相
  *    K1 -> PA0，K2 -> PC13，按键一端经 1K 接 3V3，另一端 4.7K 下拉
  *
  *  【按键判定：双边沿 + 读电平，自动适应极性】
  *    程序不去猜“按下到底是高还是低”，而是上电时把引脚当前电平记成“释放电平”，
  *    之后中断里只要读到的电平“不等于释放电平”，就说明按键被按下。
  *    EXTI 同时打开上升沿和下降沿，所以：
  *      按下（电平翻转）   -> 读到非释放电平 -> 认为按下，置事件
  *      松开（电平再翻转） -> 读到释放电平   -> 忽略
  *    这样换板子、改上拉/下拉都不必改代码。
  *
  *  【全部由中断驱动，主循环空转】
  *    1) EXTI 按键中断（抢占优先级 0，最高）：
  *       按键按下的瞬间，直接在中断里翻转开关、启动或停止 SOS / 七彩灯
  *    2) SysTick 中断（优先级 15，最低，1ms 一次）：
  *       累加时基，并在这里推进 SOS 的节拍和七彩灯的渐变
  *    3) main 的 while(1) 是空的，所有工作都在中断里完成
  *
  *  PWM：TIM3 部分重映射；72MHz/72 = 1MHz，ARR=255，PWM 约 3.9kHz
  ******************************************************************************
  */

#include "stm32f10x.h"

/* ============================== 引脚定义 ============================== */
#define BEEP_PORT       GPIOA
#define BEEP_PIN        GPIO_Pin_8
#define BEEP_ON()       GPIO_SetBits(BEEP_PORT, BEEP_PIN)      /* 高电平：响 */
#define BEEP_OFF()      GPIO_ResetBits(BEEP_PORT, BEEP_PIN)    /* 低电平：停 */

#define RGB_PORT        GPIOB
#define RGB_R_PIN       GPIO_Pin_5      /* TIM3_CH2 -> R */
#define RGB_G_PIN       GPIO_Pin_0      /* TIM3_CH3 -> G */
#define RGB_B_PIN       GPIO_Pin_1      /* TIM3_CH4 -> B */

#define KEY1_PORT       GPIOA
#define KEY1_PIN        GPIO_Pin_0
#define KEY1_EXTI_LINE  EXTI_Line0

#define KEY2_PORT       GPIOC
#define KEY2_PIN        GPIO_Pin_13
#define KEY2_EXTI_LINE  EXTI_Line13

/* ============================== 参数定义 ============================== */
#define PWM_MAX         256u            /* CCR 范围 0~256，256 表示全灭 */
#define COLOR_STEPS     24u             /* 相邻两种颜色之间的插值步数 */
#define STEP_MS         20u             /* 七彩灯每步时间(ms) */
#define KEY_FILTER_MS   20u             /* 按键去抖时间窗(ms) */
#define SOS_UNIT_MS     150u            /* 摩尔斯码的基本单位(ms)：短音=1，长音=3 */

/* ============================== 全局变量 ============================== */
static volatile uint32_t g_ms = 0u;     /* 系统时基，1ms 加一 */

static volatile uint32_t g_key1_last = 0u;
static volatile uint32_t g_key2_last = 0u;

/* 上电采样得到的“按键松开时的电平”，用于自动识别按下（高有效 / 低有效都适用） */
static volatile uint8_t  g_key1_idle = 0u;
static volatile uint8_t  g_key2_idle = 0u;

static uint8_t g_buzzer_on = 0u;        /* 1 = 正在循环播放 SOS */
static uint8_t g_led_on    = 0u;        /* 1 = 七彩灯正在亮 */

/* 这些函数定义在文件后面，中断里要调用，先声明一下 */
static void sos_restart(uint32_t now);
static void sos_run(uint32_t now);
static void rainbow_restart(uint32_t now);
static void rainbow_run(uint32_t now);
static void set_rgb(uint8_t r, uint8_t g, uint8_t b);

/* --------------------------- 系统时基 --------------------------- */
static void systick_init(void)
{
    SysTick->LOAD = SystemCoreClock / 1000u - 1u;   /* 1ms 一次 */
    SysTick->VAL  = 0u;
    /* SysTick 优先级设成最低（15），保证按键中断随时能打断它 */
    NVIC_SetPriority(SysTick_IRQn, 15);

    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk
                  | SysTick_CTRL_TICKINT_Msk        /* 开中断 */
                  | SysTick_CTRL_ENABLE_Msk;
}

/* SysTick 中断：1ms 一次，累加时基，同时推进 SOS 和七彩灯 */
void SysTick_Handler(void)
{
    uint32_t now;

    g_ms++;
    now = g_ms;

    sos_run(now);           /* 到点就切换 SOS 的“响 / 停” */
    rainbow_run(now);       /* 到点就换一个渐变色 */
}

/* 读系统毫秒数；32 位无符号数在 Cortex-M3 上是单条指令读取，无需关中断 */
static uint32_t millis(void)
{
    return g_ms;
}

/* 读一个按键引脚当前电平：1 = 高，0 = 低 */
static uint8_t key_level(GPIO_TypeDef *port, uint16_t pin)
{
    return (uint8_t)((GPIO_ReadInputDataBit(port, pin) != Bit_RESET) ? 1u : 0u);
}

/* ---------------------- 按键：双边沿 EXTI ---------------------- */
static void key_exti_init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;
    uint32_t t;

    /* 开 GPIOA / GPIOC / AFIO 时钟（外部中断的端口映射在 AFIO 里） */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA
                         | RCC_APB2Periph_GPIOC
                         | RCC_APB2Periph_AFIO, ENABLE);

    /* 外部已有 4.7K 下拉，这里再开内部下拉，抗干扰更稳 */
    GPIO_InitStructure.GPIO_Pin  = KEY1_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPD;
    GPIO_Init(KEY1_PORT, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin  = KEY2_PIN;
    GPIO_Init(KEY2_PORT, &GPIO_InitStructure);

    /* EXTI0 -> PA0，EXTI13 -> PC13
     *
     * 这里不要手算位域，非常容易错：EXTICR[3] 管的是 EXTI12~EXTI15，
     *   bit3:0   = EXTI12      bit7:4   = EXTI13
     *   bit11:8  = EXTI14      bit15:12 = EXTI15
     * 也就是 EXTI13 在 bit7:4；写成 bit15:12 实际映射的是 EXTI15，
     * PC13 的变化永远进不了 EXTI13 中断，按 K2 自然没反应。
     * 直接调库函数，由它按 13>>2=3、13&3=1 去算，最稳。 */
    GPIO_EXTILineConfig(GPIO_PortSourceGPIOA, GPIO_PinSource0);
    GPIO_EXTILineConfig(GPIO_PortSourceGPIOC, GPIO_PinSource13);

    EXTI->IMR  |= KEY1_EXTI_LINE | KEY2_EXTI_LINE;      /* 开中断 */
    EXTI->RTSR |= KEY1_EXTI_LINE | KEY2_EXTI_LINE;      /* 上升沿也触发 */
    EXTI->FTSR |= KEY1_EXTI_LINE | KEY2_EXTI_LINE;      /* 下降沿也触发 */
    EXTI->PR    = KEY1_EXTI_LINE | KEY2_EXTI_LINE;      /* 写 1 清除挂起标志 */

    /* NVIC 使能两条中断线（数值越大优先级越低） */
    NVIC_InitStructure.NVIC_IRQChannel                   = EXTI0_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0;   /* 最高抢占优先级 */
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 0;
    NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    NVIC_InitStructure.NVIC_IRQChannel                   = EXTI15_10_IRQn;
    NVIC_Init(&NVIC_InitStructure);

    /* 等引脚电平稳定（外部 104 电容要充一会儿），再采样“松开电平” */
    for (t = 0u; t < 20000u; t++)
    {
    }

    g_key1_idle = key_level(KEY1_PORT, KEY1_PIN);
    g_key2_idle = key_level(KEY2_PORT, KEY2_PIN);

    /* 上电时把上次按键时间设为“当前值减一个时间窗”，保证第一次按下也能响应 */
    g_key1_last = 0u - KEY_FILTER_MS;
    g_key2_last = 0u - KEY_FILTER_MS;
}

/* KEY1 / PA0 中断服务函数：按下就在中断里开关 SOS */
void EXTI0_IRQHandler(void)
{
    uint8_t lv;

    if ((EXTI->PR & KEY1_EXTI_LINE) != 0u)
    {
        EXTI->PR = KEY1_EXTI_LINE;                  /* 写 1 清除标志 */

        /* 电平已经反过来 = 这一下是“按下”；松手回到释放电平，这里会忽略 */
        lv = key_level(KEY1_PORT, KEY1_PIN);
        if ((lv != g_key1_idle)
            && ((uint32_t)(g_ms - g_key1_last) >= KEY_FILTER_MS))
        {
            g_key1_last = g_ms;

            /* 直接在这里翻转开关，不再转手给主循环 */
            g_buzzer_on = (uint8_t)!g_buzzer_on;
            if (g_buzzer_on)
            {
                sos_restart(g_ms);      /* 立刻响第一个短音 */
            }
            else
            {
                BEEP_OFF();             /* 立刻静音 */
            }
        }
    }
}

/* KEY2 / PC13 中断服务函数（EXTI10~EXTI15 共用一个入口） */
void EXTI15_10_IRQHandler(void)
{
    uint8_t lv;

    if ((EXTI->PR & KEY2_EXTI_LINE) != 0u)
    {
        EXTI->PR = KEY2_EXTI_LINE;

        lv = key_level(KEY2_PORT, KEY2_PIN);
        if ((lv != g_key2_idle)
            && ((uint32_t)(g_ms - g_key2_last) >= KEY_FILTER_MS))
        {
            g_key2_last = g_ms;

            g_led_on = (uint8_t)!g_led_on;
            if (g_led_on)
            {
                rainbow_restart(g_ms);
            }
            else
            {
                set_rgb(0u, 0u, 0u);    /* 立刻全灭 */
            }
        }
    }
}

/* --------------------------- 蜂鸣器 --------------------------- */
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

/* --------------------- SOS 报警声（K1 管） --------------------- */
/*
 * 摩尔斯码 SOS 的结构：S（···）  O（———）  S（···）
 *   点(短音) = 1 个单位，划(长音) = 3 个单位
 *   同一字母内两个音之间停顿 1 个单位
 *   字母与字母之间停顿 3 个单位
 *   一组 SOS 打完，停顿 7 个单位再从头开始
 *
 * 用两个数组把“响多久”和“停多久”写死，状态机照着跑就行，
 * 全程靠 g_ms 判断时间，不占用 CPU、也不会卡住七彩灯。
 */
static const uint8_t SOS_ON[9]  = {1u, 1u, 1u,   3u, 3u, 3u,   1u, 1u, 1u};
static const uint8_t SOS_OFF[9] = {1u, 1u, 3u,   1u, 1u, 3u,   1u, 1u, 7u};

static uint8_t  g_sos_idx;      /* 当前是第几个音（0~8） */
static uint8_t  g_sos_phase;    /* 1 = 正在响，0 = 正在停 */
static uint32_t g_sos_next;     /* 下一次切换的时刻 */

/* 启动 SOS：立刻拉响第一个短音，让人按下去马上有反应 */
static void sos_restart(uint32_t now)
{
    g_sos_idx   = 0u;
    g_sos_phase = 1u;
    g_sos_next  = now + (uint32_t)SOS_ON[0] * SOS_UNIT_MS;
    BEEP_ON();
}

/* 每 1ms 被主循环调用一次，到点了就切换“响 / 停” */
static void sos_run(uint32_t now)
{
    if (!g_buzzer_on)               /* 已经被关掉了，直接退出，避免“关了又响” */
    {
        return;
    }

    if ((int32_t)(now - g_sos_next) < 0)
    {
        return;
    }

    if (g_sos_phase)
    {
        /* 这一声“响”结束 -> 转入停顿 */
        BEEP_OFF();
        g_sos_next += (uint32_t)SOS_OFF[g_sos_idx] * SOS_UNIT_MS;
        g_sos_phase = 0u;
    }
    else
    {
        /* 停顿结束 -> 换下一个音，发出下一声“响” */
        if (++g_sos_idx >= 9u)
        {
            g_sos_idx = 0u;         /* 一组打完，从头再来 */
        }
        g_sos_next += (uint32_t)SOS_ON[g_sos_idx] * SOS_UNIT_MS;
        g_sos_phase = 1u;
        if (g_buzzer_on)
        {
            BEEP_ON();
        }
    }
}

/* ----------------------- 七彩灯 RGB PWM ----------------------- */
static void led_pwm_init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);

    /* 先把三个引脚当普通推挽输出拉高（灯灭），避免初始化瞬间闪一下 */
    GPIO_InitStructure.GPIO_Pin   = RGB_R_PIN | RGB_G_PIN | RGB_B_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(RGB_PORT, &GPIO_InitStructure);
    GPIO_SetBits(RGB_PORT, RGB_R_PIN | RGB_G_PIN | RGB_B_PIN);

    /* TIM3_CH2 默认在 PA7，重映射到 PB5；CH3/CH4 在 PB0/PB1 */
    GPIO_PinRemapConfig(GPIO_PartialRemap_TIM3, ENABLE);

    TIM3->PSC = 72 - 1;                     /* 72MHz/72 = 1MHz */
    TIM3->ARR = 255;                        /* 256 级，PWM 约 3.9kHz */

    TIM3->CCMR1 = (6u << 12) | (1u << 11);              /* CH2 PWM1 + 预装载 */
    TIM3->CCMR2 = (6u << 4)  | (1u << 3)                /* CH3 PWM1 + 预装载 */
                | (6u << 12) | (1u << 11);              /* CH4 PWM1 + 预装载 */

    /* CCR 先写 256（全灭），再由更新事件装入影子寄存器 */
    TIM3->CCR2 = PWM_MAX;
    TIM3->CCR3 = PWM_MAX;
    TIM3->CCR4 = PWM_MAX;

    TIM3->CCER = TIM_CCER_CC2E | TIM_CCER_CC3E | TIM_CCER_CC4E;
    TIM3->CR1  = TIM_CR1_ARPE;
    TIM3->EGR  = TIM_EGR_UG;
    TIM3->CR1 |= TIM_CR1_CEN;

    /* 定时器已按“灭”输出，再把引脚切到复用推挽，避免亮一下 */
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(RGB_PORT, &GPIO_InitStructure);
}

/* r/g/b 取 0~255（0 灭，255 最亮）；硬件低电平点亮，所以要取反 */
static void set_rgb(uint8_t r, uint8_t g, uint8_t b)
{
    TIM3->CCR2 = (uint16_t)(PWM_MAX - r);
    TIM3->CCR3 = (uint16_t)(PWM_MAX - g);
    TIM3->CCR4 = (uint16_t)(PWM_MAX - b);
}

/* 上电自检：红 -> 绿 -> 蓝 各亮一下，用来判断“灯和 PWM 通路”是否正常 */
static void led_selftest(void)
{
    uint32_t t;

    t = millis();
    set_rgb(150u, 0u, 0u);
    while ((uint32_t)(millis() - t) < 200u) { }

    t = millis();
    set_rgb(0u, 150u, 0u);
    while ((uint32_t)(millis() - t) < 200u) { }

    t = millis();
    set_rgb(0u, 0u, 150u);
    while ((uint32_t)(millis() - t) < 200u) { }

    set_rgb(0u, 0u, 0u);
}

/* ------------------------- 七彩渐变（K2 管） ------------------------- */
/* 红 -> 橙 -> 黄 -> 绿 -> 青 -> 蓝 -> 紫，最后回到红，首尾相接 */
static const uint8_t KeyColor[8][3] =
{
    {255u,   0u,   0u},     /* 红 */
    {255u, 128u,   0u},     /* 橙 */
    {255u, 255u,   0u},     /* 黄 */
    {  0u, 255u,   0u},     /* 绿 */
    {  0u, 255u, 255u},     /* 青 */
    {  0u,   0u, 255u},     /* 蓝 */
    {160u,   0u, 255u},     /* 紫 */
    {255u,   0u,   0u}      /* 回到红 */
};

static uint8_t  g_seg;
static uint8_t  g_step;
static uint32_t g_rainbow_next;

static void rainbow_restart(uint32_t now)
{
    g_seg          = 0u;
    g_step         = 0u;
    g_rainbow_next = now;
    set_rgb(255u, 0u, 0u);      /* 一亮就是红色，按下去立刻有反应 */
}

static void rainbow_run(uint32_t now)
{
    uint16_t k1, k2;
    uint8_t  r, g, b;

    if (!g_led_on)                  /* 已经关灯了，不必再算颜色 */
    {
        return;
    }

    if ((int32_t)(now - g_rainbow_next) < 0)
    {
        return;
    }
    g_rainbow_next += STEP_MS;

    /* 在两种颜色之间做线性插值，得到 24 个过渡色 */
    k1 = (uint16_t)(COLOR_STEPS - 1u - g_step);
    k2 = (uint16_t)g_step;

    r = (uint8_t)((KeyColor[g_seg][0] * k1 + KeyColor[g_seg + 1][0] * k2) / (COLOR_STEPS - 1u));
    g = (uint8_t)((KeyColor[g_seg][1] * k1 + KeyColor[g_seg + 1][1] * k2) / (COLOR_STEPS - 1u));
    b = (uint8_t)((KeyColor[g_seg][2] * k1 + KeyColor[g_seg + 1][2] * k2) / (COLOR_STEPS - 1u));

    if (g_led_on)
    {
        set_rgb(r, g, b);
    }

    if (++g_step >= COLOR_STEPS)
    {
        g_step = 0u;
        if (++g_seg >= 7u)
        {
            g_seg = 0u;
        }
    }
}

int main(void)
{
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);

    beep_init();
    led_pwm_init();
    key_exti_init();        /* 先配置按键中断，再开 SysTick 时基 */
    systick_init();

    BEEP_OFF();             /* 上电：蜂鸣器不响 */
    set_rgb(0u, 0u, 0u);    /* 上电：七彩灯不亮 */

    led_selftest();         /* 上电自检：红绿蓝各闪一下 */

    /* 到这里所有工作都已经交给中断：
     *   K1/K2 按下 -> EXTI 中断   -> 开关 SOS、开关七彩灯
     *   每 1ms     -> SysTick 中断 -> 推进 SOS 节拍、推进渐变
     * 主循环保持空转，不参与任何控制。 */
    while (1)
    {
    }
}
