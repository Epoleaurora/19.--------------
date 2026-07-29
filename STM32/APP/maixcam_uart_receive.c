/**
 * MaixCam 串口接收 & 坐标解析
 *
 * USART3 (PB10 TX, PB11 RX), 115200-8N1
 * 接收: X{xxx}Y{xxx}\n
 *
 * 注意: USART3_IRQHandler 在 main.c 实现, 本模块只提供
 *       缓冲区定义和解析函数。
 */

#include "stm32f10x.h"
#include <stdint.h>
#include <string.h>
#include <stdlib.h>

#define RX_BUF_SIZE  32

volatile uint8_t  rx_complete_flag = 0;
volatile char     rx_parsed_buffer[RX_BUF_SIZE];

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

int parse_coord(const char *buf, uint16_t *x, uint16_t *y)
{
    const char *xp = strstr(buf, "X");
    const char *yp = strstr(buf, "Y");
    if (!xp || !yp) return 0;
    if (xp[1] == '-') return 0;          /* X---Y--- */
    *x = (uint16_t)atoi(xp + 1);
    *y = (uint16_t)atoi(yp + 1);
    return 1;
}
