/**
  ******************************************************************************
  * @file    main.c
  * @brief   野火 F103 指南者（STM32F103VET6）：串口 1「每帧只回响一个字符」
  *
  *  功能：
  *    串口助手发一整串数据（比如 123），单片机只回响这一帧里的 1 个字符，
  *    不再把整串原样吐回去。
  *
  *    默认 ECHO_POS_LAST：只回响每帧的【最后】1 个字符
  *        发 123  -> 收到 3
  *        发 234  -> 收到 4
  *    把下面的 ECHO_POS 改成 ECHO_POS_FIRST：只回响每帧的【第 1】个字符
  *        发 123  -> 收到 1
  *        发 234  -> 收到 2
  *
  *  「一帧」怎么判定：
  *    串口本身没有帧的概念，这里用空闲间隔来切帧——超过 FRAME_GAP_MS（10ms）
  *    没有新字节，就认为上一帧结束。串口助手一次发出的 123 三个字节之间只隔
  *    零点几毫秒，会被当成同一帧。
  *
  *  硬件：PA9 = USART1_TX，PA10 = USART1_RX（板载 CH340G 转 USB）
  *  参数：115200，8 位数据，无校验，1 位停止位（8N1）
  ******************************************************************************
  */

#include "stm32f10x.h"

#define USART_BAUD      115200u         /* 波特率 */
#define FRAME_GAP_MS    10u             /* 超过 10ms 没新字节，就认为这一帧收完了 */

/* 两种回响位置，用宏切换，只改这一行 */
#define ECHO_POS_LAST   0
#define ECHO_POS_FIRST  1
#define ECHO_POS        ECHO_POS_LAST   /* <= 想改成只回第一个字符就写 ECHO_POS_FIRST */

/* ============================== 全局变量 ============================== */
static volatile uint32_t g_ms = 0u;             /* 1ms 时基 */
static volatile uint32_t g_last_rx_ms = 0u;     /* 上一次收到字节的时刻 */

#if (ECHO_POS == ECHO_POS_LAST)
static volatile char     g_frame_ch = 0;        /* 这一帧最后一个字符 */
static volatile uint8_t  g_frame_ready = 0u;    /* 1 = 有字符等着回响 */
#endif

/* 函数定义在后面，中断里要用，先声明 */
static void usart1_send_char(char c);

/* --------------------------- 1ms 时基 --------------------------- */
static void systick_init(void)
{
    /* SysTick 优先级最低，别挡住串口接收中断 */
    NVIC_SetPriority(SysTick_IRQn, 15);

    SysTick->LOAD = SystemCoreClock / 1000u - 1u;
    SysTick->VAL  = 0u;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk
                  | SysTick_CTRL_TICKINT_Msk
                  | SysTick_CTRL_ENABLE_Msk;
}

/* SysTick 中断：累加时基；帧尾模式下顺便判断“这一帧收完了没有” */
void SysTick_Handler(void)
{
    g_ms++;

#if (ECHO_POS == ECHO_POS_LAST)
    if ((g_frame_ready != 0u)
        && ((uint32_t)(g_ms - g_last_rx_ms) >= FRAME_GAP_MS))
    {
        g_frame_ready = 0u;                     /* 先清标志，避免重复发 */
        usart1_send_char(g_frame_ch);           /* 帧结束了，把最后一个字符发回去 */
    }
#endif
}

/* --------------------------- 串口 1 初始化 --------------------------- */
static void usart1_init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_USART1, ENABLE);

    /* PA9 = USART1_TX：复用推挽输出 */
    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_9;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* PA10 = USART1_RX：浮空输入 */
    GPIO_InitStructure.GPIO_Pin  = GPIO_Pin_10;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* 波特率：72 000 000 / 115 200 = 625，直接写 BRR，误差 0 */
    USART1->BRR = (uint16_t)((SystemCoreClock + USART_BAUD / 2u) / USART_BAUD);

    /* 使能 USART + 发送 + 接收 + 接收非空中断 */
    USART1->CR1 = USART_CR1_UE
                | USART_CR1_TE
                | USART_CR1_RE
                | USART_CR1_RXNEIE;
    USART1->CR2 = 0x0000u;
    USART1->CR3 = 0x0000u;

    NVIC_InitStructure.NVIC_IRQChannel                   = USART1_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 0;
    NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    /* 让上电后收到的第一个字节也算“新的一帧” */
    g_last_rx_ms = 0u - FRAME_GAP_MS;
}

/* ------------------------- 发送一个字符 ------------------------- */
static void usart1_send_char(char c)
{
    while ((USART1->SR & USART_SR_TXE) == 0u)
    {
        /* 等发送数据寄存器空 */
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

/* --------------------- 串口 1 中断：按帧取字符 --------------------- */
void USART1_IRQHandler(void)
{
    char ch;

    if ((USART1->SR & USART_SR_RXNE) != 0u)
    {
        ch = (char)(USART1->DR & 0xFFu);        /* 读 DR，同时清 RXNE */

#if (ECHO_POS == ECHO_POS_FIRST)
        /* 帧首模式：距上一帧超过 10ms 才算是新的一帧，回响它的第一个字符 */
        if ((uint32_t)(g_ms - g_last_rx_ms) >= FRAME_GAP_MS)
        {
            usart1_send_char(ch);
        }
#else
        /* 帧尾模式：每来一个字节都记下来，覆盖旧的，最后留下的是帧尾字符 */
        g_frame_ch    = ch;
        g_frame_ready = 1u;
#endif

        g_last_rx_ms = g_ms;
    }
}

int main(void)
{
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);

    usart1_init();
    systick_init();

    /* 上电提示，确认串口通了；不需要可以删掉这一行 */
    usart1_send_string("Echo ready: 1 char per frame, 115200 8N1\r\n");

    /* 收发在中断里完成，主循环空转 */
    while (1)
    {
    }
}