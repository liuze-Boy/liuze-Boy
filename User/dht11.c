/**
  ******************************************************************************
  * @file    dht11.c
  * @brief   DHT11 单总线驱动实现（STM32F103 标准库）
  *
  *  单总线时序要点：
  *    主机起始信号：拉低 >= 18ms，再拉高 20~40us，然后释放总线（切输入）
  *    DHT11 应答：拉低约 80us，再拉高约 80us
  *    40 位数据：每位都是「50us 低电平」开头，
  *               之后高电平 26~28us 表示 0，约 70us 表示 1
  *    数据格式：湿度整数、湿度小数、温度整数、温度小数、校验和
  *    校验：前 4 字节相加取低 8 位 == 第 5 字节
  *
  *  GPIO 动态切换：
  *    发起始信号时 -> 推挽输出（主机驱动总线）
  *    等应答/读数据时 -> 上拉输入（总线交给 DHT11 驱动，外部 4.7K 上拉兜底）
  *
  *  微秒延时用 DWT 周期计数器（Cortex-M3 内核自带），
  *  不占用任何定时器，也不受 SysTick 1ms 时基影响。
  ******************************************************************************
  */

#include "dht11.h"

/* 本工程的 core_cm3.h 是 CMSIS 3.x，没有定义 DWT 寄存器块，
 * 这里按 Cortex-M3 内核的固定地址手动声明（ARM 官方文档值） */
#define DWT_CTRL_REG        (*(volatile uint32_t *)0xE0001000u)   /* DWT 控制寄存器 */
#define DWT_CYCCNT_REG      (*(volatile uint32_t *)0xE0001004u)   /* 周期计数器 */
#define DWT_CYCCNTENA_BIT   (1u << 0)                             /* CYCCNT 使能位 */

/* 时序参数（us），按 DHT11 数据手册取值并留有余量 */
#define DHT11_START_LOW_MS      20u     /* 起始信号低电平 >= 18ms */
#define DHT11_START_HIGH_US     30u     /* 起始信号拉高 20~40us */
#define DHT11_WAIT_TIMEOUT_US   200u    /* 等某一个电平的最长时间 */

/* ===================== 微秒延时（DWT 周期计数器） ===================== */
static uint32_t g_us_ticks;             /* 1us 对应的 CPU 周期数 */

static void dht11_dwt_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;   /* 使能 DWT */
    DWT_CYCCNT_REG      = 0u;
    DWT_CTRL_REG       |= DWT_CYCCNTENA_BIT;        /* 开周期计数器 */
    g_us_ticks = SystemCoreClock / 1000000u;          /* 72MHz -> 72 */
}

static void dht11_delay_us(uint32_t us)
{
    uint32_t start = DWT_CYCCNT_REG;
    uint32_t ticks = us * g_us_ticks;

    while ((uint32_t)(DWT_CYCCNT_REG - start) < ticks)
    {
    }
}

/* ===================== GPIO 动态输入 / 输出切换 ===================== */
/* 主机要驱动总线（发起始信号）时，切成推挽输出 */
static void dht11_io_out(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    GPIO_InitStructure.GPIO_Pin   = DHT11_GPIO_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(DHT11_GPIO_PORT, &GPIO_InitStructure);
}

/* 主机读数据时，切成上拉输入，总线交给 DHT11 */
static void dht11_io_in(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    GPIO_InitStructure.GPIO_Pin  = DHT11_GPIO_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(DHT11_GPIO_PORT, &GPIO_InitStructure);
}

static void dht11_write(uint8_t level)
{
    if (level != 0u)
    {
        GPIO_SetBits(DHT11_GPIO_PORT, DHT11_GPIO_PIN);
    }
    else
    {
        GPIO_ResetBits(DHT11_GPIO_PORT, DHT11_GPIO_PIN);
    }
}

static uint8_t dht11_read_pin(void)
{
    return (uint8_t)((GPIO_ReadInputDataBit(DHT11_GPIO_PORT, DHT11_GPIO_PIN)
                      != Bit_RESET) ? 1u : 0u);
}

/* ===================== 初始化 ===================== */
void DHT11_Init(void)
{
    RCC_APB2PeriphClockCmd(DHT11_GPIO_CLK, ENABLE);
    dht11_dwt_init();

    /* 默认释放总线：上拉输入 + 外部上拉电阻，空闲时为高电平 */
    dht11_io_in();
}

/* ===================== 内部工具 ===================== */
/* 等待引脚变成指定电平；超时返回 1，按时等到返回 0 */
static uint8_t dht11_wait_level(uint8_t level, uint16_t timeout_us)
{
    uint32_t start = DWT_CYCCNT_REG;
    uint32_t limit = (uint32_t)timeout_us * g_us_ticks;

    while (dht11_read_pin() != level)
    {
        if ((uint32_t)(DWT_CYCCNT_REG - start) >= limit)
        {
            return 1u;      /* 超时 */
        }
    }
    return 0u;
}

/* 读一个位：先等 50us 低电平结束，再延时 40us 采样
 *   40us 时：若还是高 -> 这一位是 1；若已经变低 -> 这一位是 0 */
static uint8_t dht11_read_bit(uint8_t *bit)
{
    if (dht11_wait_level(1u, DHT11_WAIT_TIMEOUT_US) != 0u)  /* 等低电平结束 */
    {
        return 1u;
    }
    dht11_delay_us(40u);
    *bit = dht11_read_pin();

    if (*bit != 0u)
    {
        /* 是 1，等高电平也结束，为下一位做准备 */
        if (dht11_wait_level(0u, DHT11_WAIT_TIMEOUT_US) != 0u)
        {
            return 1u;
        }
    }
    return 0u;
}

/* 读一个字节（8 位，高位在前） */
static uint8_t dht11_read_byte(uint8_t *byte)
{
    uint8_t i;
    uint8_t bit;
    uint8_t value = 0u;

    for (i = 0u; i < 8u; i++)
    {
        if (dht11_read_bit(&bit) != 0u)
        {
            return 1u;
        }
        value = (uint8_t)((value << 1) | bit);
    }
    *byte = value;
    return 0u;
}

/* ===================== 读取一次温湿度 ===================== */
uint8_t DHT11_Read(DHT11_Data *out)
{
    uint8_t buf[5];
    uint8_t i;

    if (out == 0)
    {
        return DHT11_ERR_TIMEOUT;
    }
    if (g_us_ticks == 0u)
    {
        return DHT11_ERR_TIMEOUT;       /* DWT not running: never spin forever */
    }

    /* ---------- 1. 主机发起始信号（输出模式驱动总线） ---------- */
    dht11_io_out();
    dht11_write(0u);                        /* 拉低 >= 18ms */
    {
        uint16_t k;
        for (k = 0u; k < DHT11_START_LOW_MS; k++)   /* 1ms = 1000us，分次延时 */
        {
            dht11_delay_us(1000u);
        }
    }
    dht11_write(1u);                        /* 拉高 20~40us */
    dht11_delay_us(DHT11_START_HIGH_US);

    /* ---------- 2. 切输入，等 DHT11 应答 ---------- */
    dht11_io_in();
    dht11_delay_us(10u);

    /* 读应答和数据阶段对时序敏感（几十 us 级），短暂关中断避免被 SysTick/串口打断 */
    __disable_irq();

    /* DHT11 应答：先拉低约 80us，再拉高约 80us */
    if (dht11_wait_level(0u, DHT11_WAIT_TIMEOUT_US) != 0u)
    {
        __enable_irq();
        return DHT11_ERR_NO_RESP;
    }
    if (dht11_wait_level(1u, DHT11_WAIT_TIMEOUT_US) != 0u)
    {
        __enable_irq();
        return DHT11_ERR_NO_RESP;
    }
    if (dht11_wait_level(0u, DHT11_WAIT_TIMEOUT_US) != 0u)  /* 等应答高电平结束 */
    {
        __enable_irq();
        return DHT11_ERR_NO_RESP;
    }

    /* ---------- 3. 逐位读取 5 字节（40 位） ---------- */
    for (i = 0u; i < 5u; i++)
    {
        if (dht11_read_byte(&buf[i]) != 0u)
        {
            __enable_irq();
            return DHT11_ERR_TIMEOUT;
        }
    }

    __enable_irq();

    /* ---------- 4. 校验：前 4 字节之和的低 8 位 == 第 5 字节 ---------- */
    if ((uint8_t)(buf[0] + buf[1] + buf[2] + buf[3]) != buf[4])
    {
        return DHT11_ERR_CHECKSUM;
    }

    out->humi_int = buf[0];
    out->humi_dec = buf[1];
    out->temp_int = buf[2];
    out->temp_dec = buf[3];

    return DHT11_OK;
}

/* ===================== Trace capture (diagnostic) ===================== */
/* Same start signal, but the whole frame is captured as pulse widths (us) so the
 * caller can see what the bus actually did:
 *   n_pulse == 0        -> the line stayed high: sensor is not answering at all
 *   pulse[0]            -> idle high time before the sensor pulls low
 *   pulse[1], pulse[2]  -> response low (~80us) and response high (~80us)
 *   pulse[3+]           -> for bit i: low(50us) at 3+2i, high at 4+2i
 *                         high ~26-28us => bit 0, high ~70us => bit 1        */
uint8_t DHT11_ReadTrace(DHT11_Data *out, uint16_t *pulse_us, uint16_t max_pulse, uint16_t *n_pulse)
{
    uint16_t n = 0u;
    uint16_t i;
    uint16_t k;
    uint8_t  state = 1u;
    uint8_t  b;
    uint8_t  buf[5];
    uint32_t t_prev;
    uint32_t t_now;
    uint32_t limit;

    if (n_pulse != 0)
    {
        *n_pulse = 0u;
    }
    if ((out == 0) || (pulse_us == 0) || (n_pulse == 0) || (max_pulse < 8u))
    {
        return DHT11_ERR_TIMEOUT;
    }
    if (g_us_ticks == 0u)
    {
        return DHT11_ERR_TIMEOUT;
    }

    /* start signal, identical to DHT11_Read() */
    dht11_io_out();
    dht11_write(0u);
    for (k = 0u; k < DHT11_START_LOW_MS; k++)
    {
        dht11_delay_us(1000u);
    }
    dht11_write(1u);
    dht11_delay_us(DHT11_START_HIGH_US);
    dht11_io_in();
    dht11_delay_us(5u);

    __disable_irq();

    t_prev = DWT_CYCCNT_REG;
    limit  = (uint32_t)6000u * g_us_ticks;      /* no edge for 6ms -> give up */

    while (n < max_pulse)
    {
        while (dht11_read_pin() == state)
        {
            if ((uint32_t)(DWT_CYCCNT_REG - t_prev) > limit)
            {
                break;                          /* held this level too long */
            }
        }
        if (dht11_read_pin() == state)
        {
            break;                              /* timeout, not a real edge */
        }

        t_now       = DWT_CYCCNT_REG;
        pulse_us[n] = (uint16_t)((t_now - t_prev) / g_us_ticks);
        if (pulse_us[n] == 0u)
        {
            pulse_us[n] = 1u;
        }
        n++;
        t_prev = t_now;
        state ^= 1u;
    }

    __enable_irq();

    *n_pulse = n;

    if (n < 3u)
    {
        return DHT11_ERR_NO_RESP;               /* nothing came back */
    }
    if (n < 83u)
    {
        return DHT11_ERR_TIMEOUT;               /* frame cut short */
    }

    buf[0] = 0u;
    buf[1] = 0u;
    buf[2] = 0u;
    buf[3] = 0u;
    buf[4] = 0u;

    for (i = 0u; i < 40u; i++)
    {
        b = (pulse_us[4u + 2u * i] > 55u) ? 1u : 0u;   /* 27us=0, 70us=1 */
        buf[i / 8u] = (uint8_t)((buf[i / 8u] << 1) | b);
    }

    if ((uint8_t)(buf[0] + buf[1] + buf[2] + buf[3]) != buf[4])
    {
        return DHT11_ERR_CHECKSUM;
    }

    out->humi_int = buf[0];
    out->humi_dec = buf[1];
    out->temp_int = buf[2];
    out->temp_dec = buf[3];

    return DHT11_OK;
}
