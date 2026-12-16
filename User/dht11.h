/**
  ******************************************************************************
  * @file    dht11.h
  * @brief   DHT11 温湿度传感器单总线驱动（STM32F103 标准库）
  *
  *  硬件连接（依据《野火_指南者原理图》「DHT11/DS18B20 接口」）：
  *    DATA -> PE6，外部已有 4.7K 上拉到 3V3（R32）
  *
  *  使用流程：
  *    1) DHT11_Init();              // 初始化引脚 + 微秒延时（DWT）
  *    2) DHT11_Read(&d);            // 读取一次，返回 DHT11_OK 表示成功
  *
  *  注意：DHT11 两次采样间隔至少 1~2 秒，读太快会返回失败
  ******************************************************************************
  */

#ifndef __DHT11_H
#define __DHT11_H

#include "stm32f10x.h"

/* --------------------- 引脚配置（换引脚只改这里） --------------------- */
#define DHT11_GPIO_PORT     GPIOE
#define DHT11_GPIO_PIN      GPIO_Pin_6
#define DHT11_GPIO_CLK      RCC_APB2Periph_GPIOE

/* --------------------- 返回值 --------------------- */
#define DHT11_OK            0u      /* 读取成功，校验通过 */
#define DHT11_ERR_NO_RESP   1u      /* 无应答：传感器不在 / 接线问题 */
#define DHT11_ERR_TIMEOUT   2u      /* 数据传输中途超时 */
#define DHT11_ERR_CHECKSUM  3u      /* 校验和不对，数据不可信 */

/* --------------------- 数据结构 --------------------- */
typedef struct
{
    uint8_t humi_int;       /* 湿度整数部分（%RH） */
    uint8_t humi_dec;       /* 湿度小数部分（DHT11 固定为 0） */
    uint8_t temp_int;       /* 温度整数部分（℃） */
    uint8_t temp_dec;       /* 温度小数部分（DHT11 固定为 0） */
} DHT11_Data;

/* --------------------- 对外接口 --------------------- */
void    DHT11_Init(void);
uint8_t DHT11_Read(DHT11_Data *out);

/* Trace version: also fills the measured pulse widths (us) so a
 * failing read can be diagnosed: 0 pulses = no electrical response. */
uint8_t DHT11_ReadTrace(DHT11_Data *out, uint16_t *pulse_us, uint16_t max_pulse, uint16_t *n_pulse);

#endif /* __DHT11_H */
