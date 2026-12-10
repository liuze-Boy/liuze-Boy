/**
  ******************************************************************************
  * @file    main.c
  * @brief   野火 F103 指南者：按键控制七彩灯与 SOS 报警
  *
  *  功能：
  *    K1（PA0） ：按一下开始“七色渐变闪烁”，再按一下停止
  *    K2（PC13）：按一下开始“SOS 报警”（蜂鸣器响 + 红灯同步闪），再按一下停止
  *    两种效果互斥：启动一个会自动停掉另一个；都停止时灯全灭、蜂鸣器静音。
  *
  *  硬件连接（野火指南者 STM32F103VET6，依据原理图 2020-05-06）：
  *    蜂鸣器 BEEP -> PA8    高电平鸣叫（三极管驱动，有源蜂鸣器）
  *    RGB  R      -> PB5    TIM3_CH2（需 TIM3 部分重映射）
  *    RGB  G      -> PB0    TIM3_CH3
  *    RGB  B      -> PB1    TIM3_CH4
  *    三个 LED 阳极经限流电阻接 3V3，属“低电平点亮”，占空比要取反。
  *    KEY1        -> PA0    外部 4.7K 上拉，按下为低电平
  *    KEY2        -> PC13   外部 4.7K 上拉，按下为低电平
  *
  *  实现思路：全程不用 delay 死等，用 millis() 时间戳做非阻塞状态机，
  *            这样按键随时都能响应。
  ******************************************************************************
  */

#include "stm32f10x.h"

/* ============================== 引脚定义 ============================== */
#define BEEP_PORT       GPIOA
#define BEEP_PIN        GPIO_Pin_8
#define BEEP_ON()       GPIO_SetBits(BEEP_PORT, BEEP_PIN)      /* 高电平：响 */
#define BEEP_OFF()      GPIO_ResetBits(BEEP_PORT, BEEP_PIN)    /* 低电平：停 */

#define RGB_PORT        GPIOB
#define RGB_R_PIN       GPIO_Pin_5      /* TIM3_CH2 */
#define RGB_G_PIN       GPIO_Pin_0      /* TIM3_CH3 */
#define RGB_B_PIN       GPIO_Pin_1      /* TIM3_CH4 */

#define KEY1_PORT       GPIOA
#define KEY1_PIN        GPIO_Pin_0
#define KEY2_PORT       GPIOC
#define KEY2_PIN        GPIO_Pin_13

/* ============================== 参数定义 ============================== */
#define PWM_MAX         255u            /* 8 位 PWM，占空比 0~255 */
#define COLOR_STEPS     24u             /* 两种颜色之间的过渡步数 */
#define STEP_MS         20u             /* 七彩渐变每一步时长(ms) */
#define BEEP_MS         40u             /* 换色提示音时长(ms) */
#define KEY_FILTER_MS   20u             /* 按键消抖时间(ms) */
#define SOS_UNIT_MS     150u            /* 摩尔斯电码基本单位(ms) */

/* 运行状态 */
#define MODE_IDLE       0u              /* 全灭静音 */
#define MODE_RAINBOW    1u              /* 七色渐变 */
#define MODE_SOS        2u              /* SOS 报警 */

/* ============================== 全局变量 ============================== */
static uint8_t g_mode = MODE_IDLE;

/* --------------------------- 毫秒计时 --------------------------- */
static uint32_t g_sys_ms;               /* 上电以来的毫秒数 */
static uint32_t g_last_tick;            /* 上次读取的 SysTick 计数值 */
static uint32_t g_tick_rem;             /* 不足 1ms 的余数，防止累积误差 */

static void time_init(void)
{
    SysTick->LOAD = 0x00FFFFFFu;
    SysTick->VAL  = 0u;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;
    g_last_tick = SysTick->VAL;
}

/* 返回上电以来的毫秒数（SysTick 递减计数，自由运行） */
static uint32_t millis(void)
{
    uint32_t now   = SysTick->VAL;
    uint32_t delta;
    uint32_t ticks_per_ms = SystemCoreClock / 1000u;

    if (now <= g_last_tick)
    {
        delta = g_last_tick - now;
    }
    else
    {
        delta = g_last_tick + (SysTick->LOAD + 1u) - now;
    }
    g_last_tick = now;

    g_tick_rem += delta;
    g_sys_ms   += g_tick_rem / ticks_per_ms;
    g_tick_rem %= ticks_per_ms;

    return g_sys_ms;
}

/* --------------------------- 蜂鸣器 --------------------------- */
static uint32_t g_beep_off_ms;          /* 蜂鸣器该停的时刻，0 表示当前不响 */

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

/* 从 now 时刻开始响 ms 毫秒（不阻塞） */
static void beep_start(uint32_t now, uint16_t ms)
{
    BEEP_ON();
    g_beep_off_ms = now + ms;
}

static void beep_stop(void)
{
    BEEP_OFF();
    g_beep_off_ms = 0u;
}

/* 到点自动关掉蜂鸣器 */
static void beep_task(uint32_t now)
{
    if ((g_beep_off_ms != 0u) && ((int32_t)(now - g_beep_off_ms) >= 0))
    {
        beep_stop();
    }
}

/* --------------------------- RGB 灯 PWM --------------------------- */
static void led_pwm_init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    /* 时钟：GPIOB、AFIO（重映射要用）、TIM3 */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);

    /* PB5 / PB0 / PB1 复用推挽 */
    GPIO_InitStructure.GPIO_Pin   = RGB_R_PIN | RGB_G_PIN | RGB_B_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(RGB_PORT, &GPIO_InitStructure);

    /* TIM3_CH2 默认在 PA7，板子接 PB5，开部分重映射 */
    GPIO_PinRemapConfig(GPIO_PartialRemap_TIM3, ENABLE);

    /* 时基：72MHz/72 = 1MHz 计数，1MHz/256 ≈ 3.9kHz */
    TIM3->PSC = 72 - 1;
    TIM3->ARR = PWM_MAX;

    /* CH2/CH3/CH4 设为 PWM 模式 1 + 预装载 */
    TIM3->CCMR1 = (6u << 12) | (1u << 11);              /* OC2M=110, OC2PE=1 */
    TIM3->CCMR2 = (6u << 4)  | (1u << 3)                /* OC3M=110, OC3PE=1 */
                | (6u << 12) | (1u << 11);              /* OC4M=110, OC4PE=1 */

    TIM3->CCER  = TIM_CCER_CC2E | TIM_CCER_CC3E | TIM_CCER_CC4E;
    TIM3->CR1   = TIM_CR1_ARPE;
    TIM3->EGR   = TIM_EGR_UG;
    TIM3->CR1  |= TIM_CR1_CEN;

    /* 全灭（共阳低电平点亮，CCR 给满才是灭） */
    TIM3->CCR2 = PWM_MAX;
    TIM3->CCR3 = PWM_MAX;
    TIM3->CCR4 = PWM_MAX;
}

/* r/g/b 取 0~255，表示三路亮度 */
static void set_rgb(uint8_t r, uint8_t g, uint8_t b)
{
    TIM3->CCR2 = (uint16_t)(PWM_MAX - r);
    TIM3->CCR3 = (uint16_t)(PWM_MAX - g);
    TIM3->CCR4 = (uint16_t)(PWM_MAX - b);
}

/* ---------------------------- 按键 ---------------------------- */
typedef struct
{
    GPIO_TypeDef *port;
    uint16_t      pin;
    uint8_t       level;        /* 已确认的稳定电平：1 松开，0 按下 */
    uint8_t       sampling;     /* 1 = 正在观察电平变化 */
    uint32_t      change_ms;    /* 电平开始变化的时刻 */
} key_t;

static key_t g_key1 = { KEY1_PORT, KEY1_PIN, 1u, 0u, 0u };
static key_t g_key2 = { KEY2_PORT, KEY2_PIN, 1u, 0u, 0u };

static void key_init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOC, ENABLE);

    /* 板上已有 4.7K 上拉，这里再开内部上拉更稳 */
    GPIO_InitStructure.GPIO_Pin  = KEY1_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(KEY1_PORT, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin  = KEY2_PIN;
    GPIO_Init(KEY2_PORT, &GPIO_InitStructure);
}

/* 每 20ms 稳定一次电平，只在“按下”那一刻返回 1（消抖 + 单次触发） */
static uint8_t key_event(key_t *key, uint32_t now)
{
    uint8_t raw = GPIO_ReadInputDataBit(key->port, key->pin);

    if (raw == key->level)                  /* 和稳定电平一致，没变化 */
    {
        key->sampling = 0u;
        return 0u;
    }

    if (!key->sampling)                     /* 刚开始变化，记下时刻 */
    {
        key->sampling  = 1u;
        key->change_ms = now;
        return 0u;
    }

    if ((uint32_t)(now - key->change_ms) >= KEY_FILTER_MS)   /* 稳定 20ms 了 */
    {
        key->level    = raw;
        key->sampling = 0u;
        return (raw == 0u) ? 1u : 0u;       /* 只把“按下”当事件 */
    }

    return 0u;
}

/* ------------------------- 七色渐变效果 ------------------------- */
/* 红 黄 绿 青 蓝 紫 白 红（最后一个是回到起点，用于首尾相接） */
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

static uint8_t  g_seg;          /* 当前第几段颜色 0~6 */
static uint8_t  g_step;         /* 段内第几步 0~COLOR_STEPS-1 */
static uint32_t g_rainbow_next; /* 下一次刷新的时刻 */

static void rainbow_restart(uint32_t now)
{
    g_seg          = 0u;
    g_step         = 0u;
    g_rainbow_next = now;
    beep_start(now, 60u);       /* 启动时先“滴”一声 */
}

static void rainbow_run(uint32_t now)
{
    uint16_t k1, k2;
    uint8_t  r, g, b;

    if ((int32_t)(now - g_rainbow_next) < 0)
    {
        return;                 /* 还没到下一步 */
    }
    g_rainbow_next += STEP_MS;

    /* 在 KeyColor[g_seg] 和 KeyColor[g_seg+1] 之间线性插值 */
    k1 = (uint16_t)(COLOR_STEPS - 1u - g_step);
    k2 = (uint16_t)g_step;

    r = (uint8_t)((KeyColor[g_seg][0] * k1 + KeyColor[g_seg + 1][0] * k2) / (COLOR_STEPS - 1u));
    g = (uint8_t)((KeyColor[g_seg][1] * k1 + KeyColor[g_seg + 1][1] * k2) / (COLOR_STEPS - 1u));
    b = (uint8_t)((KeyColor[g_seg][2] * k1 + KeyColor[g_seg + 1][2] * k2) / (COLOR_STEPS - 1u));

    set_rgb(r, g, b);

    if (++g_step >= COLOR_STEPS)    /* 一段走完，换下一种颜色 */
    {
        g_step = 0u;
        if (++g_seg >= 7u)
        {
            g_seg = 0u;
        }
        beep_start(now, BEEP_MS);
    }
}

/* --------------------------- SOS 报警 --------------------------- */
/* 9 声的时长（单位：SOS_UNIT_MS），分成“响”和“停”两组：
 * S: 滴 停 滴 停 滴 停(3)
 * O: 嗒 停 嗒 停 嗒 停(3)
 * S: 滴 停 滴 停 滴 停(7)
 */
static const uint8_t SOS_ON[9]  = {1u, 1u, 1u, 3u, 3u, 3u, 1u, 1u, 1u};
static const uint8_t SOS_OFF[9] = {1u, 1u, 3u, 1u, 1u, 3u, 1u, 1u, 7u};

static uint8_t  g_sos_idx;      /* 当前第几声 0~8 */
static uint8_t  g_sos_on;       /* 1 = 正在响，0 = 间隔中 */
static uint32_t g_sos_next;     /* 下一次切换的时刻 */

static void sos_restart(uint32_t now)
{
    g_sos_idx  = 0u;
    g_sos_on   = 1u;
    g_sos_next = now + (uint32_t)SOS_ON[0] * SOS_UNIT_MS;

    beep_start(now, (uint16_t)(SOS_ON[0] * SOS_UNIT_MS));
    set_rgb(255u, 0u, 0u);      /* 红灯跟着一起闪 */
}

static void sos_run(uint32_t now)
{
    if ((int32_t)(now - g_sos_next) < 0)
    {
        return;
    }

    if (g_sos_on)
    {
        /* 由“响”切到“停” */
        beep_stop();
        set_rgb(0u, 0u, 0u);
        g_sos_next += (uint32_t)SOS_OFF[g_sos_idx] * SOS_UNIT_MS;
        g_sos_on    = 0u;
    }
    else
    {
        /* 由“停”切到下一声“响” */
        if (++g_sos_idx >= 9u)
        {
            g_sos_idx = 0u;
        }
        beep_start(now, (uint16_t)(SOS_ON[g_sos_idx] * SOS_UNIT_MS));
        set_rgb(255u, 0u, 0u);
        g_sos_next += (uint32_t)SOS_ON[g_sos_idx] * SOS_UNIT_MS;
        g_sos_on    = 1u;
    }
}

/* --------------------------- 全部停止 --------------------------- */
static void stop_all(void)
{
    g_mode = MODE_IDLE;
    beep_stop();
    set_rgb(0u, 0u, 0u);
}

int main(void)
{
    uint32_t now;

    beep_init();
    led_pwm_init();
    key_init();
    time_init();

    stop_all();                 /* 上电：灯灭、静音 */

    while (1)
    {
        now = millis();

        /* K1：开始 / 停止 七色渐变 */
        if (key_event(&g_key1, now))
        {
            if (g_mode == MODE_RAINBOW)
            {
                stop_all();
            }
            else
            {
                stop_all();
                g_mode = MODE_RAINBOW;
                rainbow_restart(now);
            }
        }

        /* K2：开始 / 停止 SOS 报警 */
        if (key_event(&g_key2, now))
        {
            if (g_mode == MODE_SOS)
            {
                stop_all();
            }
            else
            {
                stop_all();
                g_mode = MODE_SOS;
                sos_restart(now);
            }
        }

        if (g_mode == MODE_RAINBOW)
        {
            rainbow_run(now);
        }
        else if (g_mode == MODE_SOS)
        {
            sos_run(now);
        }

        beep_task(now);
    }
}
