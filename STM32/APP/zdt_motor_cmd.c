/**
 * ZDT_MCE 步进电机驱动器 — 指令发送
 *
 * USART1 (PA9 TX, PA10 RX) @ 115200
 * 帧尾固定 0x6B
 * 电机地址: 0x01 (单轴水管控制)
 */

#include "stm32f10x.h"
#include <stdint.h>

void motor_uart_init(uint32_t baud)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1 | RCC_APB2Periph_GPIOA, ENABLE);

    GPIO_InitTypeDef gpio;
    gpio.GPIO_Pin   = GPIO_Pin_9;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOA, &gpio);

    gpio.GPIO_Pin   = GPIO_Pin_10;
    gpio.GPIO_Mode  = GPIO_Mode_IPU;
    GPIO_Init(GPIOA, &gpio);

    USART_InitTypeDef usart;
    usart.USART_BaudRate            = baud;
    usart.USART_WordLength          = USART_WordLength_8b;
    usart.USART_StopBits            = USART_StopBits_1;
    usart.USART_Parity              = USART_Parity_No;
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart.USART_Mode                = USART_Mode_Tx | USART_Mode_Rx;
    USART_Init(USART1, &usart);
    USART_Cmd(USART1, ENABLE);
}

static void send_byte(uint8_t data)
{
    USART1->DR = data;
    while (!(USART1->SR & USART_FLAG_TXE));
}

static void send_cmd(uint8_t *cmd, uint8_t len)
{
    for (uint8_t i = 0; i < len; i++) {
        send_byte(cmd[i]);
    }
}

void motor_enable(uint8_t addr)
{
    uint8_t cmd[6] = { addr, 0xF3, 0xAB, 0x01, 0x00, 0x6B };
    send_cmd(cmd, 6);
}

void motor_disable(uint8_t addr)
{
    uint8_t cmd[6] = { addr, 0xF3, 0xAB, 0x00, 0x00, 0x6B };
    send_cmd(cmd, 6);
}

void motor_speed(uint8_t addr, uint8_t dir, uint16_t rpm, uint8_t acc)
{
    uint8_t cmd[8] = { addr, 0xF6, dir,
                       (uint8_t)(rpm >> 8), (uint8_t)(rpm),
                       acc, 0x00, 0x6B };
    send_cmd(cmd, 8);
}

void motor_stop(uint8_t addr)
{
    uint8_t cmd[5] = { addr, 0xFE, 0x98, 0x00, 0x6B };
    send_cmd(cmd, 5);
}
