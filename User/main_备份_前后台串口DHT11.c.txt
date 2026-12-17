/**
  ******************************************************************************
  * @file    main.c
  * @brief   野火 F103 指南者（STM32F103VET6）
  *          串口上位机控制 + SysTick 精准系统时钟
  ******************************************************************************
  *
  * 一、功能（上位机经 USART1 发送单字符命令，115200-8-N-1）
  *     '1'  七色灯亮  —— RGB 七色平滑渐变循环
  *     '2'  七色灯灭  —— 三路 PWM 全部关闭
  *     '3'  蜂鸣器响应 —— SOS 摩尔斯报警信号循环
  *     '4'  蜂鸣器关   —— 立即停止
  *     '0'  全部关闭  —— 灯灭 + 蜂鸣器停
  *     其它字符回 [ERR] 提示，不会误动作
  *   每条命令执行后回传 [OK] 和 [STATUS]（含 SysTick 计时的运行秒数），
  *   上位机可据此确认下位机确实执行成功。
  *
  * 二、硬件连接（依据《野火_指南者原理图》）
  *     蜂鸣器 BEEP -> PA8，高电平经 Q1(8050) 导通鸣叫
  *     七色灯 R -> PB5（TIM3_CH2）
  *            G -> PB0（TIM3_CH3）
  *            B -> PB1（TIM3_CH4）
  *            三路共阳接 3V3，低电平点亮，所以 PWM 要取反输出
  *     USART1  PA9 = TX，PA10 = RX（板载 CH340 转 USB）
  *
  * 三、SysTick 精准系统时钟（本程序的核心）
  *     1) 时钟源选 HCLK = 72MHz，重装值 = SystemCoreClock/1000 - 1 = 71999，
  *        每个节拍严格 1ms，不靠 for 循环数数、不受编译优化影响；
  *     2) g_ms 就是系统毫秒时钟，所有动作改成"到点比较"来调度：
  *          七色灯 STEP_MS = 20ms 走一步，SOS 每一位 = 150ms，
  *        主循环里没有任何 delay 死等，节拍抖动 < 1 个 1ms 节拍；
  *     3) 到期时刻用 g_xxx_due += 周期 累加，而不是每次 now + 周期，
  *        某一次处理晚了也不会把误差累积下去，长时间运行不漂移；
  *     4) SysTick 只做 g_ms++（中断里代码最短），业务调度全部放主循环，
  *        既保证时基精度，又不会阻塞串口收发。
  ******************************************************************************
  */

#include "stm32f10x.h"
#include "dht11.h"

/* ============================== 参数配置 ============================== */
#define USART_BAUD        115200u       /* 串口波特率 */

#define PWM_MAX           256u          /* CCR 满量程：256 表示常亮（>ARR） */
#define COLOR_STEPS       24u           /* 相邻两个颜色之间的插值步数 */
#define STEP_MS           20u           /* 七色灯每一步的时间(ms) */

#define SOS_UNIT_MS       150u          /* 摩尔斯基本单位(ms)：点=1，划=3 */

#define RX_BUF_SIZE       64u           /* 接收环形缓冲区大小 */

#define DHT11_PERIOD_MS   2000u         /* DHT11 auto read period (ms), datasheet needs >=1s */
#define ALIVE_PERIOD_MS   1000u         /* heartbeat period, proves the MCU is running */

/* ============================== 引脚定义 ============================== */
#define BEEP_PORT       GPIOA
#define BEEP_PIN        GPIO_Pin_8
#define BEEP_ON()       GPIO_SetBits(BEEP_PORT, BEEP_PIN)       /* 高电平鸣叫 */
#define BEEP_OFF()      GPIO_ResetBits(BEEP_PORT, BEEP_PIN)     /* 低电平停止 */

#define RGB_PORT        GPIOB
#define RGB_R_PIN       GPIO_Pin_5      /* TIM3_CH2 -> R */
#define RGB_G_PIN       GPIO_Pin_0      /* TIM3_CH3 -> G */
#define RGB_B_PIN       GPIO_Pin_1      /* TIM3_CH4 -> B */

/* ============================== 全局变量 ============================== */
static volatile uint32_t g_ms = 0u;                     /* 系统毫秒时钟，SysTick 累加 */

static volatile uint8_t  g_rx_buf[RX_BUF_SIZE];         /* 串口接收环形缓冲 */
static volatile uint8_t  g_rx_head = 0u;                /* 中断写指针 */
static volatile uint8_t  g_rx_tail = 0u;                /* 主循环读指针 */

static uint8_t  g_led_on  = 0u;                         /* 1 = 七色灯正在渐变 */
static uint8_t  g_beep_on = 0u;                         /* 1 = 蜂鸣器正在发 SOS */

static uint8_t  g_seg  = 0u;                            /* 当前渐变的颜色段 0~6 */
static uint8_t  g_step = 0u;                            /* 段内第几步 0~23 */
static uint32_t g_led_due  = 0u;                        /* 下一次换色时刻 */

static uint32_t g_alive_due = 0u;                       /* heartbeat time */
static uint32_t g_dht_due  = 0u;                        /* next auto-read time of DHT11 */

static uint8_t  g_sos_idx   = 0u;                       /* 第几位 0~8 */
static uint8_t  g_sos_phase = 0u;                       /* 1 = 响，0 = 停 */
static uint32_t g_sos_due   = 0u;                       /* 下一次翻转时刻 */

/* 函数声明（供中断中调用，必须提前声明） */
static void usart1_send_char(char c);
static void usart1_send_string(const char *str);
static void usart1_send_u32(uint32_t v);

/* LED and SOS tasks are driven from SysTick so a blocking DHT11 read keeps them running */
static void led_task(uint32_t now);
static void beep_task(uint32_t now);

/* ======================= 一、SysTick 精准时基 ======================= */
static void systick_init(void)
{
    /* SysTick 抢占优先级放到最低(15)，保证串口中断能及时响应 */
    NVIC_SetPriority(SysTick_IRQn, 15);

    SysTick->LOAD = (uint32_t)(SystemCoreClock / 1000u) - 1u;   /* 1ms 重装值 */
    SysTick->VAL  = 0u;                                         /* 清计数器 */
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk                  /* 时钟源 = HCLK */
                  | SysTick_CTRL_TICKINT_Msk                    /* 开节拍中断 */
                  | SysTick_CTRL_ENABLE_Msk;                    /* 启动计数 */
}

/* SysTick 中断：只累加系统时钟，保证节拍最短、最稳 */
void SysTick_Handler(void)
{
    g_ms++;

    /* LED rainbow and SOS beat are driven by the same 1ms time base,
     * so they keep working even while the main loop is blocked in DHT11_Read() */
    led_task(g_ms);
    beep_task(g_ms);
}

/* 读系统毫秒时钟（32 位无符号，约 49.7 天回绕，比较时用差值即可） */
static uint32_t millis(void)
{
    return g_ms;
}

/* 基于 SysTick 的阻塞延时，只在初始化自检阶段使用 */
static void delay_ms(uint32_t ms)
{
    uint32_t start = g_ms;

    while ((uint32_t)(g_ms - start) < ms)
    {
    }
}

/* ======================= 二、USART1 收发（PA9/PA10） ======================= */
static void usart1_init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_USART1, ENABLE);

    /* PA9 = USART1_TX，复用推挽输出 */
    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_9;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* PA10 = USART1_RX，浮空输入 */
    GPIO_InitStructure.GPIO_Pin  = GPIO_Pin_10;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* 波特率：72 000 000 / 115 200 = 625，直接写 BRR，小数部分为 0 */
    USART1->BRR = (uint16_t)((SystemCoreClock + USART_BAUD / 2u) / USART_BAUD);

    USART1->CR1 = USART_CR1_UE          /* 使能串口 */
                | USART_CR1_TE          /* 发送使能 */
                | USART_CR1_RE          /* 接收使能 */
                | USART_CR1_RXNEIE;     /* 接收非空中断 */
    USART1->CR2 = 0x0000u;              /* 1 位停止位 */
    USART1->CR3 = 0x0000u;              /* 无硬件流控 */

    NVIC_InitStructure.NVIC_IRQChannel                   = USART1_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 0;
    NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&NVIC_InitStructure);
}

/* 发送一个字符（等待发送寄存器空） */
static void usart1_send_char(char c)
{
    while ((USART1->SR & USART_SR_TXE) == 0u)
    {
    }
    USART1->DR = (uint16_t)((uint8_t)c);
}

static void usart1_send_string(const char *str)
{
    while (*str != '\0')
    {
        usart1_send_char(*str);
        str++;
    }
}

/* 发送无符号十进制数，用于回传运行时间 */
static void usart1_send_u32(uint32_t v)
{
    char   buf[10];
    uint8_t i = 0u;

    if (v == 0u)
    {
        usart1_send_char('0');
        return;
    }
    while ((v > 0u) && (i < 10u))
    {
        buf[i] = (char)('0' + (v % 10u));
        v /= 10u;
        i++;
    }
    while (i > 0u)
    {
        i--;
        usart1_send_char(buf[i]);
    }
}

/* 收到一个字节：只压进缓冲，不在这里做任何耗时动作 */
void USART1_IRQHandler(void)
{
    uint8_t ch;
    uint8_t next;

    if ((USART1->SR & USART_SR_RXNE) != 0u)
    {
        ch = (uint8_t)(USART1->DR & 0xFFu);     /* 读 DR 同时清 RXNE / ORE */

        next = (uint8_t)((g_rx_head + 1u) % RX_BUF_SIZE);
        if (next != g_rx_tail)                  /* 缓冲没满才存，满了丢弃新数据 */
        {
            g_rx_buf[g_rx_head] = ch;
            g_rx_head = next;
        }
    }
}

/* 从环形缓冲取一个字节，返回 1 表示取到 */
static uint8_t rx_pop(uint8_t *c)
{
    if (g_rx_tail == g_rx_head)
    {
        return 0u;
    }
    *c = g_rx_buf[g_rx_tail];
    g_rx_tail = (uint8_t)((g_rx_tail + 1u) % RX_BUF_SIZE);
    return 1u;
}

/* ======================= 三、蜂鸣器（PA8） ======================= */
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

/* SOS 摩尔斯节奏：S(...) O(---) S(...)
 * 点 = 1 个单位，划 = 3 个单位，同字母间隔 1，字母间隔 3，一轮结束间隔 7 */
static const uint8_t SOS_ON[9]  = {1u, 1u, 1u,   3u, 3u, 3u,   1u, 1u, 1u};
static const uint8_t SOS_OFF[9] = {1u, 1u, 3u,   1u, 1u, 3u,   1u, 1u, 7u};

/* 启动蜂鸣器报警：从第一个"点"开始，立刻响 */
static void beep_start(uint32_t now)
{
    g_beep_on    = 1u;
    g_sos_idx    = 0u;
    g_sos_phase  = 1u;
    g_sos_due    = now + (uint32_t)SOS_ON[0] * SOS_UNIT_MS;
    BEEP_ON();
}

/* 关闭蜂鸣器：立即停，不留尾音 */
static void beep_stop(void)
{
    g_beep_on   = 0u;
    g_sos_phase = 0u;
    BEEP_OFF();
}

/* 蜂鸣器节拍任务：主循环里反复调用，到点才翻转电平 */
static void beep_task(uint32_t now)
{
    if (g_beep_on == 0u)
    {
        return;
    }
    if ((int32_t)(now - g_sos_due) < 0)         /* 还没到时间 */
    {
        return;
    }

    if (g_sos_phase != 0u)
    {
        /* 响的时段结束 -> 进入停 */
        BEEP_OFF();
        g_sos_due  += (uint32_t)SOS_OFF[g_sos_idx] * SOS_UNIT_MS;
        g_sos_phase = 0u;
    }
    else
    {
        /* 停的时段结束 -> 进入下一个响的时段 */
        g_sos_idx++;
        if (g_sos_idx >= 9u)
        {
            g_sos_idx = 0u;                     /* 一轮结束，从头再来 */
        }
        g_sos_due  += (uint32_t)SOS_ON[g_sos_idx] * SOS_UNIT_MS;
        g_sos_phase = 1u;
        if (g_beep_on != 0u)
        {
            BEEP_ON();
        }
    }
}

/* ======================= 四、七色灯（TIM3 PWM） ======================= */
static void led_pwm_init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);

    /* 先把三个引脚当普通输出并拉高（共阳=灭），避免初始化瞬间闪一下 */
    GPIO_InitStructure.GPIO_Pin   = RGB_R_PIN | RGB_G_PIN | RGB_B_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(RGB_PORT, &GPIO_InitStructure);
    GPIO_SetBits(RGB_PORT, RGB_R_PIN | RGB_G_PIN | RGB_B_PIN);

    /* TIM3_CH2 默认在 PA7，这里重映射到 PB5；CH3/CH4 默认就在 PB0/PB1 */
    GPIO_PinRemapConfig(GPIO_PartialRemap_TIM3, ENABLE);

    TIM3->PSC = 72 - 1;                                 /* 72MHz/72 = 1MHz */
    TIM3->ARR = 255;                                    /* 256 级，PWM 约 3.9kHz */

    TIM3->CCMR1 = (6u << 12) | (1u << 11);              /* CH2：PWM1 + 预装载 */
    TIM3->CCMR2 = (6u << 4)  | (1u << 3)                /* CH3：PWM1 + 预装载 */
                | (6u << 12) | (1u << 11);              /* CH4：PWM1 + 预装载 */

    /* CCR 写满量程 = 全灭 */
    TIM3->CCR2 = PWM_MAX;
    TIM3->CCR3 = PWM_MAX;
    TIM3->CCR4 = PWM_MAX;

    TIM3->CCER = TIM_CCER_CC2E | TIM_CCER_CC3E | TIM_CCER_CC4E;
    TIM3->CR1  = TIM_CR1_ARPE;
    TIM3->EGR  = TIM_EGR_UG;
    TIM3->CR1 |= TIM_CR1_CEN;

    /* 最后才切成复用推挽，防止上电瞬间乱闪 */
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(RGB_PORT, &GPIO_InitStructure);
}

/* r/g/b 取 0~255，硬件共阳所以要取反：CCR = 256 - 亮度 */
static void set_rgb(uint8_t r, uint8_t g, uint8_t b)
{
    TIM3->CCR2 = (uint16_t)(PWM_MAX - r);
    TIM3->CCR3 = (uint16_t)(PWM_MAX - g);
    TIM3->CCR4 = (uint16_t)(PWM_MAX - b);
}

/* 七色：红 橙 黄 绿 青 蓝 紫，最后回到红实现无缝循环 */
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

/* 开灯：立刻变红给出反馈，之后每 20ms 走一步 */
static void led_start(uint32_t now)
{
    g_led_on  = 1u;
    g_seg     = 0u;
    g_step    = 0u;
    g_led_due = now + STEP_MS;
    set_rgb(255u, 0u, 0u);
}

/* 关灯：三路全灭 */
static void led_stop(void)
{
    g_led_on = 0u;
    set_rgb(0u, 0u, 0u);
}

/* 七色灯节拍任务：每 STEP_MS 插值出一个新颜色 */
static void led_task(uint32_t now)
{
    uint16_t k1, k2;
    uint8_t  r, g, b;

    if (g_led_on == 0u)
    {
        return;
    }
    if ((int32_t)(now - g_led_due) < 0)
    {
        return;
    }

    /* 若被别的任务拖晚了超过 2 步，直接对齐到现在，避免一次性猛追 */
    if ((uint32_t)(now - g_led_due) > (STEP_MS * 2u))
    {
        g_led_due = now + STEP_MS;
    }
    else
    {
        g_led_due += STEP_MS;                   /* 累加周期，长期不漂移 */
    }

    k1 = (uint16_t)(COLOR_STEPS - 1u - g_step);
    k2 = (uint16_t)g_step;

    r = (uint8_t)((KeyColor[g_seg][0] * k1 + KeyColor[g_seg + 1][0] * k2) / (COLOR_STEPS - 1u));
    g = (uint8_t)((KeyColor[g_seg][1] * k1 + KeyColor[g_seg + 1][1] * k2) / (COLOR_STEPS - 1u));
    b = (uint8_t)((KeyColor[g_seg][2] * k1 + KeyColor[g_seg + 1][2] * k2) / (COLOR_STEPS - 1u));

    if (g_led_on != 0u)
    {
        set_rgb(r, g, b);
    }

    g_step++;
    if (g_step >= COLOR_STEPS)
    {
        g_step = 0u;
        g_seg++;
        if (g_seg >= 7u)
        {
            g_seg = 0u;
        }
    }
}

/* 上电自检：红-绿-蓝各亮 120ms，确认七色灯通路正常 */
static void led_selftest(void)
{
    set_rgb(120u, 0u, 0u);
    delay_ms(120u);
    set_rgb(0u, 120u, 0u);
    delay_ms(120u);
    set_rgb(0u, 0u, 120u);
    delay_ms(120u);
    set_rgb(0u, 0u, 0u);
}

/* ======================= 5. DHT11 report ======================= */
/* Read DHT11 once and print the result on USART1; return 1 on success */
static uint8_t dht11_report(void)
{
    DHT11_Data d;
    uint8_t    rc = DHT11_ERR_NO_RESP;
    uint8_t    try_n;

    /* DHT11 is slow and touchy: try up to 3 times before reporting a failure */
    for (try_n = 0u; try_n < 3u; try_n++)
    {
        rc = DHT11_Read(&d);
        if (rc == DHT11_OK)
        {
            break;
        }
        delay_ms(130u);     /* datasheet: >=100ms between two reads */
    }

    if (rc == DHT11_OK)
    {
        usart1_send_string("[DHT11] T = ");
        usart1_send_u32(d.temp_int);
        usart1_send_string(" C    H = ");
        usart1_send_u32(d.humi_int);
        usart1_send_string(" %RH\r\n");
        return 1u;
    }

    usart1_send_string("[DHT11] read failed, code=");
    usart1_send_u32(rc);
    usart1_send_string("  (1=no resp, 2=timeout, 3=checksum)\r\n");
    return 0u;
}

/* ======================= 6. Bus trace (diagnostic) ======================= */
/* Print every edge width on PE6. Use command 7 when DHT11 keeps failing:
 *   pulses=0            -> nothing answered, check power / ground / pin
 *   pulses=3 then 2     -> answered but frame broken (timing / wiring)
 *   pulses=83           -> full frame, look at the decoded bytes          */
static void trace_dump(void)
{
    static uint16_t pw[96];
    uint16_t    n  = 0u;
    uint16_t    i;
    uint8_t     rc;
    DHT11_Data  d;

    rc = DHT11_ReadTrace(&d, pw, 96u, &n);

    usart1_send_string("[TRACE] pulses(us)=");
    usart1_send_u32(n);
    usart1_send_string("\r\n");

    for (i = 0u; i < n; i++)
    {
        usart1_send_u32(pw[i]);
        usart1_send_string(((i % 12u) == 11u) ? "\r\n" : " ");
    }
    if (n > 0u)
    {
        usart1_send_string("\r\n");
    }

    usart1_send_string("[TRACE] result=");
    usart1_send_u32(rc);
    if (rc == DHT11_OK)
    {
        usart1_send_string("  T=");
        usart1_send_u32(d.temp_int);
        usart1_send_string("C H=");
        usart1_send_u32(d.humi_int);
        usart1_send_string("%RH");
    }
    else if (n == 0u)
    {
        usart1_send_string("  -> line stayed HIGH, sensor gave no response");
    }
    usart1_send_string("\r\n");
}

/* ======================= 五、上位机命令解析 ======================= */
static void report_status(void)
{
    usart1_send_string("[STATUS] LED=");
    usart1_send_string((g_led_on != 0u) ? "ON(rainbow)" : "OFF");
    usart1_send_string("  BEEP=");
    usart1_send_string((g_beep_on != 0u) ? "ON(SOS)" : "OFF");
    usart1_send_string("  T=");
    usart1_send_u32(millis() / 1000u);
    usart1_send_string("s\r\n");
}

/* 执行一条命令，并立刻回传执行结果 */
static void app_cmd(uint8_t c)
{
    uint32_t now = millis();

    if (c == '1')
    {
        led_start(now);
        usart1_send_string("[OK] 1 -> RGB LED ON (rainbow)\r\n");
    }
    else if (c == '2')
    {
        led_stop();
        usart1_send_string("[OK] 2 -> RGB LED OFF\r\n");
    }
    else if (c == '3')
    {
        beep_start(now);
        usart1_send_string("[OK] 3 -> BEEP ON (SOS signal)\r\n");
    }
    else if (c == '4')
    {
        beep_stop();
        usart1_send_string("[OK] 4 -> BEEP OFF\r\n");
    }
    else if (c == '5')
    {
        dht11_report();             /* manual read and print now */
        return;
    }

    else if (c == '7')
    {
        trace_dump();               /* dump the bus, for debugging */
        return;
    }
    else if (c == '0')
    {
        led_stop();
        beep_stop();
        usart1_send_string("[OK] 0 -> ALL OFF\r\n");
    }
    else
    {
        usart1_send_string("[ERR] unknown cmd, valid: 0 1 2 3 4 5\r\n");
        return;
    }

    report_status();
}

/* 取空接收缓冲：回车、换行、空格都忽略，一条命令一个字符 */
static void app_poll(void)
{
    uint8_t c;

    while (rx_pop(&c))
    {
        if ((c == '\r') || (c == '\n') || (c == ' ') || (c == '\t'))
        {
            continue;
        }
        app_cmd(c);
    }
}

/* ============================== 主函数 ============================== */
int main(void)
{
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);

    DHT11_Init();           /* PE6 输入 + DWT 微秒延时 */
    beep_init();            /* 蜂鸣器 IO，先置为不响 */
    led_pwm_init();         /* 七色灯 PWM，先置为全灭 */
    systick_init();         /* 1ms 精准时基：之后的延时、节拍都靠它 */
    usart1_init();          /* 串口接收中断，优先级 1 */

    BEEP_OFF();
    set_rgb(0u, 0u, 0u);

    led_selftest();         /* 上电自检：红-绿-蓝 */

    delay_ms(20u);          /* 等 USB 转串口稳定，避免首帧丢失 */

    usart1_send_string("\r\n=== STM32F103 | BUILD 1216-1205 heartbeat ===\r\n");
    usart1_send_string("1:LED ON  2:LED OFF  3:BEEP ON  4:BEEP OFF  0:ALL OFF  5:DHT11 now  7:bus trace\r\n");
    usart1_send_string("DHT11 auto report every 2s.\r\n");
    report_status();

    /* 主循环只做三件事：收命令、走灯、走蜂鸣器节奏
     * 所有定时都由 SysTick 的 g_ms 决定，没有一处 delay 死等 */
    g_alive_due = millis() + ALIVE_PERIOD_MS;

    g_dht_due = millis() + 300u;    /* first report 0.3s after boot */

    while (1)
    {
        uint32_t now = millis();

        app_poll();                 /* handle host commands */

        /* Heartbeat: proves the MCU is alive even when DHT11 is dead or PE6 floats */
        if ((int32_t)(now - g_alive_due) >= 0)
        {
            g_alive_due = now + ALIVE_PERIOD_MS;
            usart1_send_string("[ALIVE] t=");
            usart1_send_u32(now);
            usart1_send_string("ms\r\n");
        }

        /* Auto read DHT11 every 2s and show T/H on the serial port.
         * LED and buzzer run from SysTick, so the few ms spent here is harmless. */
        if ((int32_t)(now - g_dht_due) >= 0)
        {
            g_dht_due = now + DHT11_PERIOD_MS;
            dht11_report();
        }
    }
}
