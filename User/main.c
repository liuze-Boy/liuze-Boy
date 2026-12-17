/**
  ******************************************************************************
  * @file    main.c
  * @brief   野火指南者（STM32F103VET6）FreeRTOS 五任务版本
  ******************************************************************************
  *
  *  一、五个任务（全部由 FreeRTOS 调度，抢占式，SysTick 1ms 节拍）
  *    vTaskKey   (prio 3) K1 -> 蜂鸣器 SOS 开/关；K2 -> 七彩灯开/关
  *                       EXTI0 / EXTI13 中断只做 xTaskNotifyFromISR，逻辑在任务里
  *    vTaskLed   (prio 2) 七彩灯：每 20ms 做一次颜色插值，TIM3 三路 PWM
  *    vTaskBeep  (prio 2) 蜂鸣器：SOS 摩尔斯节奏，用 vTaskDelay 做精确节拍
  *    vTaskUart  (prio 3) 串口：队列收字节，解析上位机命令并回状态
  *    vTaskDht   (prio 1) 温湿度：2s 周期读 DHT11 并打印，命令 5 可立即读
  *
  *  二、时间基准
  *    全部来自 FreeRTOS 的 SysTick，vTaskDelay / xTaskNotifyWait 的超时，
  *    程序里没有任何 for 空转延时（只有上电自检那一小段在调度器启动前用忙等）。
  *
  *  三、硬件连接（依据《野火_指南者原理图》）
  *    蜂鸣器 BEEP  -> PA8，高电平经 Q1(8050) 导通发声
  *    七彩灯 R -> PB5(TIM3_CH2)、G -> PB0(TIM3_CH3)、B -> PB1(TIM3_CH4)
  *          共阳接 3V3，低电平点亮，所以 CCR = 256 - 亮度
  *    按键 K1 -> PA0(EXTI0)、K2 -> PC13(EXTI13)，按下为高电平 → 上升沿
  *    串口 USART1  PA9 = TX、PA10 = RX，115200-8-N-1
  *    DHT11 DATA   -> PE6（板上 R32 4.7K 上拉），裸 4 脚传感器可直插 U16
  *
  *  四、上位机命令（串口发单字符）
  *    '1' 彩灯开   '2' 彩灯关   '3' 蜂鸣器响(SOS)   '4' 蜂鸣器停
  *    '0' 全部关闭 '5' 立即读一次 DHT11            '7' 打印 PE6 总线波形
  ******************************************************************************
  */

#include "stm32f10x.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"
#include "dht11.h"

/* ============================== 参数 ============================== */
#define USART_BAUD        115200u

#define PWM_MAX           256u
#define COLOR_STEPS       24u
#define STEP_MS           20u

#define SOS_UNIT_MS       150u
#define SOS_STEPS         9u

#define DHT11_PERIOD_MS   2000u
#define ALIVE_PERIOD_MS   1000u

#define KEY_LOCKOUT_MS    200u      /* 两次按键之间的最小间隔，用于去抖 */

/* ============================== 引脚 ============================== */
#define BEEP_PORT       GPIOA
#define BEEP_PIN        GPIO_Pin_8
#define BEEP_ON()       GPIO_SetBits(BEEP_PORT, BEEP_PIN)
#define BEEP_OFF()      GPIO_ResetBits(BEEP_PORT, BEEP_PIN)

#define RGB_PORT        GPIOB
#define RGB_R_PIN       GPIO_Pin_5
#define RGB_G_PIN       GPIO_Pin_0
#define RGB_B_PIN       GPIO_Pin_1

#define KEY1_PORT       GPIOA
#define KEY1_PIN        GPIO_Pin_0
#define KEY2_PORT       GPIOC
#define KEY2_PIN        GPIO_Pin_13

/* ============================== 全局 ============================== */
static TaskHandle_t  xKeyTask    = NULL;
static TaskHandle_t  xLedTask    = NULL;
static TaskHandle_t  xBeepTask   = NULL;
static TaskHandle_t  xUartTask   = NULL;
static TaskHandle_t  xDhtTask    = NULL;

static QueueHandle_t xUartQueue  = NULL;    /* 中断 -> 串口任务，单字节 */
static SemaphoreHandle_t xUartMutex = NULL; /* 串口打印互斥，避免多任务交叉输出 */

static volatile uint8_t g_led_on  = 0u;
static volatile uint8_t g_beep_on = 0u;

static uint8_t g_seg  = 0u;
static uint8_t g_step = 0u;
static uint8_t g_sos_idx = 0u;

/* ============================== 串口 ============================== */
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

static void usart1_send_u32(uint32_t v)
{
    char    buf[10];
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

static void uart_lock(void)
{
    if (xUartMutex != NULL)
    {
        (void)xSemaphoreTake(xUartMutex, portMAX_DELAY);
    }
}

static void uart_unlock(void)
{
    if (xUartMutex != NULL)
    {
        (void)xSemaphoreGive(xUartMutex);
    }
}

static void usart1_init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_USART1, ENABLE);

    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_9;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin  = GPIO_Pin_10;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    USART1->BRR = (uint16_t)((SystemCoreClock + USART_BAUD / 2u) / USART_BAUD);

    USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;
    USART1->CR2 = 0x0000u;
    USART1->CR3 = 0x0000u;

    /* 抢占优先级 5：等于 configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY，
     * 允许在中断里调用 xQueueSendFromISR */
    NVIC_InitStructure.NVIC_IRQChannel                   = USART1_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 5;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 0;
    NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&NVIC_InitStructure);
}

void USART1_IRQHandler(void)
{
    uint8_t     ch;
    BaseType_t  woken = pdFALSE;

    if ((USART1->SR & USART_SR_RXNE) != 0u)
    {
        ch = (uint8_t)(USART1->DR & 0xFFu);     /* 读 DR 同时清 RXNE / ORE */

        if (xUartQueue != NULL)
        {
            (void)xQueueSendFromISR(xUartQueue, &ch, &woken);
        }
        portYIELD_FROM_ISR(woken);
    }
}

/* ============================== 按键 ============================== */
static void key_init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    EXTI_InitTypeDef EXTI_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOC |
                           RCC_APB2Periph_AFIO, ENABLE);

    /* K1 = PA0：板上下拉 4.7K，按下为高 */
    GPIO_InitStructure.GPIO_Pin   = KEY1_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_IPD;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(KEY1_PORT, &GPIO_InitStructure);

    /* K2 = PC13：同样按下为高 */
    GPIO_InitStructure.GPIO_Pin  = KEY2_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPD;
    GPIO_Init(KEY2_PORT, &GPIO_InitStructure);

    /* 用库函数做 EXTI 端口映射，避免手写 AFIO->EXTICR 位域出错 */
    GPIO_EXTILineConfig(GPIO_PortSourceGPIOA, GPIO_PinSource0);
    GPIO_EXTILineConfig(GPIO_PortSourceGPIOC, GPIO_PinSource13);

    EXTI_InitStructure.EXTI_Line    = EXTI_Line0 | EXTI_Line13;
    EXTI_InitStructure.EXTI_Mode    = EXTI_Mode_Interrupt;
    EXTI_InitStructure.EXTI_Trigger = EXTI_Trigger_Rising;   /* 按下 = 上升沿 */
    EXTI_InitStructure.EXTI_LineCmd = ENABLE;
    EXTI_Init(&EXTI_InitStructure);

    NVIC_InitStructure.NVIC_IRQChannel                   = EXTI0_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 6;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 0;
    NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    NVIC_InitStructure.NVIC_IRQChannel                   = EXTI15_10_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 6;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 0;
    NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&NVIC_InitStructure);
}

static TickType_t s_key0_last = 0;
static TickType_t s_key13_last = 0;

void EXTI0_IRQHandler(void)
{
    BaseType_t  woken = pdFALSE;
    TickType_t  now;

    if (EXTI_GetITStatus(EXTI_Line0) != RESET)
    {
        EXTI_ClearITPendingBit(EXTI_Line0);

        now = xTaskGetTickCountFromISR();
        if ((TickType_t)(now - s_key0_last) >= pdMS_TO_TICKS(KEY_LOCKOUT_MS))
        {
            s_key0_last = now;
            if (xKeyTask != NULL)
            {
                xTaskNotifyFromISR(xKeyTask, 1u, eSetValueWithOverwrite, &woken);
            }
        }
        portYIELD_FROM_ISR(woken);
    }
}

void EXTI15_10_IRQHandler(void)
{
    BaseType_t  woken = pdFALSE;
    TickType_t  now;

    if (EXTI_GetITStatus(EXTI_Line13) != RESET)
    {
        EXTI_ClearITPendingBit(EXTI_Line13);

        now = xTaskGetTickCountFromISR();
        if ((TickType_t)(now - s_key13_last) >= pdMS_TO_TICKS(KEY_LOCKOUT_MS))
        {
            s_key13_last = now;
            if (xKeyTask != NULL)
            {
                xTaskNotifyFromISR(xKeyTask, 2u, eSetValueWithOverwrite, &woken);
            }
        }
        portYIELD_FROM_ISR(woken);
    }
}

/* ============================== 蜂鸣器 ============================== */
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

/* SOS：小心 = 1 单位，线 = 3 单位，字母间 1 单位，词间 7 单位 */
static const uint8_t SOS_ON[SOS_STEPS]  = {1u, 1u, 1u, 3u, 3u, 3u, 1u, 1u, 1u};
static const uint8_t SOS_OFF[SOS_STEPS] = {1u, 1u, 3u, 1u, 1u, 3u, 1u, 1u, 7u};

/* ============================== 七彩灯 ============================== */
static void led_pwm_init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);

    GPIO_InitStructure.GPIO_Pin   = RGB_R_PIN | RGB_G_PIN | RGB_B_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(RGB_PORT, &GPIO_InitStructure);
    GPIO_SetBits(RGB_PORT, RGB_R_PIN | RGB_G_PIN | RGB_B_PIN);

    GPIO_PinRemapConfig(GPIO_PartialRemap_TIM3, ENABLE);   /* CH2 从 PA7 挪到 PB5 */

    TIM3->PSC  = 72 - 1;
    TIM3->ARR  = 255;

    TIM3->CCMR1 = (6u << 12) | (1u << 11);
    TIM3->CCMR2 = (6u << 4)  | (1u << 3) | (6u << 12) | (1u << 11);

    TIM3->CCR2 = PWM_MAX;
    TIM3->CCR3 = PWM_MAX;
    TIM3->CCR4 = PWM_MAX;

    TIM3->CCER = TIM_CCER_CC2E | TIM_CCER_CC3E | TIM_CCER_CC4E;
    TIM3->CR1  = TIM_CR1_ARPE;
    TIM3->EGR  = TIM_EGR_UG;
    TIM3->CR1 |= TIM_CR1_CEN;

    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(RGB_PORT, &GPIO_InitStructure);
}

/* 共阳，低电平点亮，所以写反相值 */
static void set_rgb(uint8_t r, uint8_t g, uint8_t b)
{
    TIM3->CCR2 = (uint16_t)(PWM_MAX - r);
    TIM3->CCR3 = (uint16_t)(PWM_MAX - g);
    TIM3->CCR4 = (uint16_t)(PWM_MAX - b);
}

static const uint8_t KeyColor[8][3] =
{
    {255u,   0u,   0u},     /* 红 */
    {255u, 128u,   0u},     /* 橙 */
    {255u, 255u,   0u},     /* 黄 */
    {  0u, 255u,   0u},     /* 绿 */
    {  0u, 255u, 255u},     /* 青 */
    {  0u,   0u, 255u},     /* 蓝 */
    {160u,   0u, 255u},     /* 紫 */
    {255u,   0u,   0u}
};

/* ============================== DHT11 上报 ============================== */
static uint8_t dht11_report(void)
{
    DHT11_Data d;
    uint8_t    rc = DHT11_ERR_NO_RESP;
    uint8_t    try_n;

    for (try_n = 0u; try_n < 3u; try_n++)
    {
        rc = DHT11_Read(&d);
        if (rc == DHT11_OK)
        {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(130u));    /* 手册要求两次读取间隔 >= 100ms */
    }

    uart_lock();
    if (rc == DHT11_OK)
    {
        usart1_send_string("[DHT11] T = ");
        usart1_send_u32(d.temp_int);
        usart1_send_string(" C    H = ");
        usart1_send_u32(d.humi_int);
        usart1_send_string(" %RH\r\n");
    }
    else
    {
        usart1_send_string("[DHT11] read failed, code=");
        usart1_send_u32(rc);
        usart1_send_string("  (1=no resp, 2=timeout, 3=checksum)\r\n");
    }
    uart_unlock();

    return (rc == DHT11_OK) ? 1u : 0u;
}

/* 把 PE6 上每一次电平跳变的宽度打印出来，用于判断"完全没应答"还是"数据乱" */
static void trace_dump(void)
{
    static uint16_t pw[96];
    uint16_t   n = 0u;
    uint16_t   i;
    uint8_t    rc;
    DHT11_Data d;

    rc = DHT11_ReadTrace(&d, pw, 96u, &n);

    uart_lock();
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
    uart_unlock();
}

/* ============================== 状态回显 ============================== */
static void report_status(void)
{
    uart_lock();
    usart1_send_string("[STATUS] LED=");
    usart1_send_string((g_led_on != 0u) ? "ON(rainbow)" : "OFF");
    usart1_send_string("  BEEP=");
    usart1_send_string((g_beep_on != 0u) ? "ON(SOS)" : "OFF");
    usart1_send_string("  tick=");
    usart1_send_u32((uint32_t)xTaskGetTickCount());
    usart1_send_string("ms\r\n");
    uart_unlock();
}

/* ============================== 任务 1：按键 ============================== */
static void vTaskKey(void *pvParameters)
{
    uint32_t val;

    (void)pvParameters;

    for (;;)
    {
        /* 阻塞等中断通知：1 = K1，2 = K2 */
        if (xTaskNotifyWait(0u, 0xFFFFFFFFu, &val, portMAX_DELAY) == pdTRUE)
        {
            vTaskDelay(pdMS_TO_TICKS(20u));     /* 等抖动过去 */

            if (val == 1u)
            {
                g_beep_on = (g_beep_on != 0u) ? 0u : 1u;
                if (g_beep_on != 0u)
                {
                    g_sos_idx = 0u;
                }
                (void)xTaskNotifyGive(xBeepTask);   /* 叫醒蜂鸣器任务 */
            }
            else
            {
                g_led_on = (g_led_on != 0u) ? 0u : 1u;
                if (g_led_on != 0u)
                {
                    g_seg  = 0u;
                    g_step = 0u;
                }
                else
                {
                    set_rgb(0u, 0u, 0u);
                }
            }

            uart_lock();
            usart1_send_string((val == 1u) ? "[KEY] K1 -> " : "[KEY] K2 -> ");
            usart1_send_string((val == 1u) ? ((g_beep_on != 0u) ? "BEEP ON (SOS)\r\n" : "BEEP OFF\r\n")
                                           : ((g_led_on  != 0u) ? "LED ON (rainbow)\r\n" : "LED OFF\r\n"));
            uart_unlock();
        }
    }
}

/* ============================== 任务 2：七彩灯 ============================== */
static void vTaskLed(void *pvParameters)
{
    uint16_t k1;
    uint16_t k2;
    uint8_t  r;
    uint8_t  g;
    uint8_t  b;

    (void)pvParameters;

    for (;;)
    {
        if (g_led_on == 0u)
        {
            vTaskDelay(pdMS_TO_TICKS(100u));    /* 关灯时不占 CPU */
            continue;
        }

        k1 = (uint16_t)(COLOR_STEPS - 1u - g_step);
        k2 = (uint16_t)g_step;

        r = (uint8_t)((KeyColor[g_seg][0] * k1 + KeyColor[g_seg + 1u][0] * k2) / (COLOR_STEPS - 1u));
        g = (uint8_t)((KeyColor[g_seg][1] * k1 + KeyColor[g_seg + 1u][1] * k2) / (COLOR_STEPS - 1u));
        b = (uint8_t)((KeyColor[g_seg][2] * k1 + KeyColor[g_seg + 1u][2] * k2) / (COLOR_STEPS - 1u));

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

        vTaskDelay(pdMS_TO_TICKS(STEP_MS));
    }
}

/* ============================== 任务 3：蜂鸣器 ============================== */
static void vTaskBeep(void *pvParameters)
{
    (void)pvParameters;

    for (;;)
    {
        /* 先把残留的通知清干净：否则连按两次会让 SOS 少走/多走一步 */
        while (ulTaskNotifyTake(pdTRUE, 0u) != 0u)
        {
        }

        if (g_beep_on == 0u)
        {
            BEEP_OFF();
            (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);   /* 等"开"的通知 */
            continue;
        }

        BEEP_ON();
        /* 用"带超时的通知等待"代替纯延时：这样命令 4 能立刻停，不用等这一段走完 */
        if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS((uint32_t)SOS_ON[g_sos_idx] * SOS_UNIT_MS)) != 0u)
        {
            if (g_beep_on == 0u)
            {
                BEEP_OFF();
                continue;
            }
        }

        BEEP_OFF();
        if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS((uint32_t)SOS_OFF[g_sos_idx] * SOS_UNIT_MS)) != 0u)
        {
            if (g_beep_on == 0u)
            {
                continue;
            }
        }

        g_sos_idx++;
        if (g_sos_idx >= SOS_STEPS)
        {
            g_sos_idx = 0u;         /* 一轮结束，从头再来 */
        }
    }
}

/* ============================== 任务 4：串口 ============================== */
static void app_cmd(uint8_t c)
{
    if (c == '1')
    {
        g_led_on = 1u;
        g_seg    = 0u;
        g_step   = 0u;
        uart_lock();
        usart1_send_string("[OK] 1 -> RGB LED ON (rainbow)\r\n");
        uart_unlock();
    }
    else if (c == '2')
    {
        g_led_on = 0u;
        set_rgb(0u, 0u, 0u);
        uart_lock();
        usart1_send_string("[OK] 2 -> RGB LED OFF\r\n");
        uart_unlock();
    }
    else if (c == '3')
    {
        g_beep_on = 1u;
        g_sos_idx = 0u;
        (void)xTaskNotifyGive(xBeepTask);
        uart_lock();
        usart1_send_string("[OK] 3 -> BEEP ON (SOS signal)\r\n");
        uart_unlock();
    }
    else if (c == '4')
    {
        g_beep_on = 0u;
        (void)xTaskNotifyGive(xBeepTask);
        uart_lock();
        usart1_send_string("[OK] 4 -> BEEP OFF\r\n");
        uart_unlock();
    }
    else if (c == '0')
    {
        g_led_on  = 0u;
        g_beep_on = 0u;
        set_rgb(0u, 0u, 0u);
        (void)xTaskNotifyGive(xBeepTask);
        uart_lock();
        usart1_send_string("[OK] 0 -> ALL OFF\r\n");
        uart_unlock();
    }
    else if (c == '5')
    {
        (void)xTaskNotify(xDhtTask, 1u, eSetValueWithOverwrite);
        uart_lock();
        usart1_send_string("[OK] 5 -> read DHT11 now\r\n");
        uart_unlock();
    }
    else if (c == '7')
    {
        (void)xTaskNotify(xDhtTask, 2u, eSetValueWithOverwrite);
        uart_lock();
        usart1_send_string("[OK] 7 -> dump PE6 bus\r\n");
        uart_unlock();
    }
    else
    {
        uart_lock();
        usart1_send_string("[ERR] unknown cmd, valid: 0 1 2 3 4 5 7\r\n");
        uart_unlock();
        return;
    }

    report_status();
}

static void vTaskUart(void *pvParameters)
{
    uint8_t c;

    (void)pvParameters;

    uart_lock();
    usart1_send_string("\r\n=== STM32F103 FreeRTOS | 5 tasks | V10.4.3 ===\r\n");
    usart1_send_string("1:LED ON  2:LED OFF  3:BEEP ON  4:BEEP OFF  0:ALL OFF  5:DHT11  7:trace\r\n");
    usart1_send_string("K1 -> BEEP (SOS)   K2 -> RGB LED\r\n");
    uart_unlock();

    for (;;)
    {
        if (xQueueReceive(xUartQueue, &c, portMAX_DELAY) == pdPASS)
        {
            if ((c == '\r') || (c == '\n') || (c == ' ') || (c == '\t'))
            {
                continue;
            }
            app_cmd(c);
        }
    }
}

/* ============================== 任务 5：温湿度 ============================== */
static void vTaskDht(void *pvParameters)
{
    uint32_t val;

    (void)pvParameters;

    for (;;)
    {
        val = 0u;
        /* 等 2s 超时后自动读；收到通知就立刻处理（1 = 读，2 = 抓波形） */
        if (xTaskNotifyWait(0u, 0xFFFFFFFFu, &val, pdMS_TO_TICKS(DHT11_PERIOD_MS)) == pdTRUE)
        {
            if (val == 2u)
            {
                trace_dump();
                continue;
            }
        }
        (void)dht11_report();
    }
}

/* ============================== 钩子 ============================== */
void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
    (void)xTask;
    taskDISABLE_INTERRUPTS();
    for (;;)
    {
        (void)pcTaskName;       /* 调试时在这里下断点，看是哪个任务爆栈 */
    }
}

void vApplicationMallocFailedHook(void)
{
    taskDISABLE_INTERRUPTS();
    for (;;)
    {
    }
}

/* ============================== 工具 ============================== */
/* 调度器启动前的忙等，只用于上电自检；启动后一律用 vTaskDelay */
static void boot_delay_ms(uint32_t ms)
{
    volatile uint32_t i;

    while (ms > 0u)
    {
        for (i = 0u; i < 7200u; i++)
        {
        }
        ms--;
    }
}

static void led_selftest(void)
{
    set_rgb(120u, 0u, 0u);
    boot_delay_ms(150u);
    set_rgb(0u, 120u, 0u);
    boot_delay_ms(150u);
    set_rgb(0u, 0u, 120u);
    boot_delay_ms(150u);
    set_rgb(0u, 0u, 0u);
}

/* ============================== 主函数 ============================== */
int main(void)
{
    /* FreeRTOS 用 4 位优先级，必须是 Group_4 */
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_4);

    DHT11_Init();
    beep_init();
    led_pwm_init();
    usart1_init();
    key_init();

    BEEP_OFF();
    set_rgb(0u, 0u, 0u);
    led_selftest();

    xUartQueue = xQueueCreate(64u, sizeof(uint8_t));
    xUartMutex = xSemaphoreCreateMutex();

    if ((xUartQueue == NULL) || (xUartMutex == NULL))
    {
        for (;;)
        {
        }
    }

    xTaskCreate(vTaskKey,  "KEY",  160u, NULL, 3u, &xKeyTask);
    xTaskCreate(vTaskUart, "UART", 256u, NULL, 3u, &xUartTask);
    xTaskCreate(vTaskLed,  "LED",  160u, NULL, 2u, &xLedTask);
    xTaskCreate(vTaskBeep, "BEEP", 160u, NULL, 2u, &xBeepTask);
    xTaskCreate(vTaskDht,  "DHT",  256u, NULL, 1u, &xDhtTask);

    if ((xKeyTask == NULL) || (xUartTask == NULL) || (xLedTask == NULL) ||
        (xBeepTask == NULL) || (xDhtTask == NULL))
    {
        for (;;)        /* 任务没建起来，通常是堆不够 */
        {
        }
    }

    vTaskStartScheduler();

    for (;;)            /* 正常不会到这里：堆不足时调度器起不来 */
    {
    }
}
