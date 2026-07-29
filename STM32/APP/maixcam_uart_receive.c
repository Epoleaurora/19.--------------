/**
 * MaixCam 串口接收 & P{xxx}V{xxx}C{x} 格式解析
 *
 * USART3 (PB10 TX, PB11 RX), 115200-8N1
 * 接收: P{xxx}V{xxx}C{x}\n
 *   P: 位置, 0.1mm (如 123 = 12.3mm)
 *   V: 速度, 0.1mm/s
 *   C: 置信度 0~9
 *   丢失: P---V---C0\n
 *
 * USART3_IRQHandler 在 main.c 实现, 本模块提供缓冲区 + 解析函数
 */

#include "stm32f10x.h"
#include <stdint.h>
#include <string.h>
#include <stdlib.h>

#define RX_BUF_SIZE  32

volatile uint8_t  rx_complete_flag = 0;
volatile char     rx_parsed_buffer[RX_BUF_SIZE];

/* 解析结果 */
volatile int16_t  ball_pos    = 0;    /* 0.1mm */
volatile int16_t  ball_vel    = 0;    /* 0.1mm/s */
volatile uint8_t  ball_conf   = 0;    /* 0~9 */

void maixcam_uart_init(uint32_t baud)
{
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    GPIO_InitTypeDef gpio;
    gpio.GPIO_Pin   = GPIO_Pin_10;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOB, &gpio);

    gpio.GPIO_Pin   = GPIO_Pin_11;
    gpio.GPIO_Mode  = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOB, &gpio);

    USART_InitTypeDef usart;
    usart.USART_BaudRate            = baud;
    usart.USART_WordLength          = USART_WordLength_8b;
    usart.USART_StopBits            = USART_StopBits_1;
    usart.USART_Parity              = USART_Parity_No;
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart.USART_Mode                = USART_Mode_Tx | USART_Mode_Rx;
    USART_Init(USART3, &usart);

    USART_ITConfig(USART3, USART_IT_RXNE, ENABLE);

    NVIC_InitTypeDef nvic;
    nvic.NVIC_IRQChannel                   = USART3_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 1;
    nvic.NVIC_IRQChannelSubPriority        = 0;
    nvic.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&nvic);

    USART_Cmd(USART3, ENABLE);
}

int parse_pvc(const char *buf, int16_t *pos, int16_t *vel, uint8_t *conf)
{
    /*
     * 解析 P{xxx}V{xxx}C{x}
     * 返回: 1=成功, 0=丢失/无效
     */
    const char *pp = strstr(buf, "P");
    const char *vp = strstr(buf, "V");
    const char *cp = strstr(buf, "C");
    if (!pp || !vp || !cp) return 0;

    /* P---V---C0 = 丢失信号 */
    if (pp[1] == '-') return 0;

    *pos  = (int16_t)atoi(pp + 1);
    *vel  = (int16_t)atoi(vp + 1);
    *conf = (uint8_t)atoi(cp + 1);
    return 1;
}
