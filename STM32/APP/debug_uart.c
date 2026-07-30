/**
 * USART2 runtime tuning port.
 *
 * PA2 TX -> USB-TTL RX
 * PA3 RX <- USB-TTL TX
 * 115200-8N1, 3.3 V TTL, common ground.
 *
 * RX and TX are interrupt driven so telemetry never blocks the 20 ms loop.
 */

#include "stm32f10x.h"
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "balance_control.h"
#include "debug_uart.h"

extern void motor_force_target_pulse(int32_t target_pulse);
extern void motor_set_zero_here(void);
extern int motor_read_pos(int32_t *pos_pulse);
extern void motor_set_speed_accel(uint16_t rpm, uint8_t acc);
extern void motor_get_speed_accel(uint16_t *rpm, uint8_t *acc);
extern void motor_enable(void);
extern void motor_disable(void);
extern int motor_set_command_hold_ms(uint32_t hold_ms);
extern int motor_set_command_hysteresis(uint32_t pulse);
extern void motor_get_command_state(int32_t *requested, int32_t *sent,
                                    uint32_t *age_ms, uint32_t *count,
                                    uint16_t *hold_ms, uint16_t *hysteresis,
                                    uint8_t *enabled);
extern volatile uint8_t ball_conf;
extern volatile uint32_t vision_reject_count;

#define DEBUG_LINE_SIZE       64
#define DEBUG_TX_SIZE        512
#define TELEMETRY_PERIOD_MS  100

static volatile char rx_work[DEBUG_LINE_SIZE];
static volatile char rx_line[DEBUG_LINE_SIZE];
static volatile uint8_t rx_work_index = 0;
static volatile uint8_t rx_line_ready = 0;

static volatile uint8_t tx_buffer[DEBUG_TX_SIZE];
static volatile uint16_t tx_head = 0;
static volatile uint16_t tx_tail = 0;
static volatile uint16_t tx_dropped = 0;

static uint8_t stream_enabled = 1;
static uint32_t last_telemetry_ms = 0;

static void tx_write_byte(uint8_t value)
{
    uint16_t next = (uint16_t)((tx_head + 1U) % DEBUG_TX_SIZE);
    if (next == tx_tail) {
        tx_dropped++;
        return;
    }

    tx_buffer[tx_head] = value;
    tx_head = next;
    USART_ITConfig(USART2, USART_IT_TXE, ENABLE);
}

static void tx_write(const char *text)
{
    while (*text != '\0') {
        tx_write_byte((uint8_t)*text++);
    }
}

static void send_ok(const char *name, int32_t milli)
{
    char buffer[48];
    long whole;
    long fraction;
    char sign = '+';

    if (milli < 0) {
        sign = '-';
        milli = -milli;
    }
    whole = (long)(milli / 1000);
    fraction = (long)(milli % 1000);
    snprintf(buffer, sizeof(buffer), "OK %s=%c%ld.%03ld\r\n",
             name, sign, whole, fraction);
    tx_write(buffer);
}

static void send_error(const char *reason)
{
    tx_write("ERR ");
    tx_write(reason);
    tx_write("\r\n");
}

static void send_config(void)
{
    BalanceSnapshot s;
    uint16_t motor_rpm;
    uint8_t motor_acc;
    int32_t motor_requested;
    int32_t motor_sent;
    uint32_t motor_age;
    uint32_t motor_count;
    uint16_t motor_hold;
    uint16_t motor_hysteresis;
    uint8_t motor_enabled;
    char buffer[320];

    balance_get_snapshot(&s);
    motor_get_speed_accel(&motor_rpm, &motor_acc);
    motor_get_command_state(&motor_requested, &motor_sent, &motor_age,
                            &motor_count, &motor_hold, &motor_hysteresis,
                            &motor_enabled);
    snprintf(buffer, sizeof(buffer),
             "CFG center=%d dead_m=%ld kp_m=%ld kd_m=%ld ki_m=%ld "
             "trim_m=%ld minpos_m=%ld minneg_m=%ld "
             "limitpos_m=%ld limitneg_m=%ld mvel=%u macc=%u "
             "mhold=%u mhyst=%u men=%u stream=%u run=%u\r\n",
             (int)s.center_px,
             (long)s.deadzone_milli,
             (long)s.kp_milli,
             (long)s.kd_milli,
             (long)s.ki_milli,
             (long)s.trim_milli,
             (long)s.min_pos_milli,
             (long)s.min_neg_milli,
             (long)s.limit_pos_milli,
             (long)s.limit_neg_milli,
             (unsigned int)motor_rpm,
             (unsigned int)motor_acc,
             (unsigned int)motor_hold,
             (unsigned int)motor_hysteresis,
             (unsigned int)motor_enabled,
             (unsigned int)stream_enabled,
             (unsigned int)s.enabled);
    tx_write(buffer);
}

static void send_telemetry(uint32_t now)
{
    BalanceSnapshot s;
    int32_t motor_requested;
    int32_t motor_sent;
    uint32_t motor_age;
    uint32_t motor_count;
    uint16_t motor_hold;
    uint16_t motor_hysteresis;
    uint8_t motor_enabled;
    char buffer[256];
    uint32_t rx_age;

    balance_get_snapshot(&s);
    motor_get_command_state(&motor_requested, &motor_sent, &motor_age,
                            &motor_count, &motor_hold, &motor_hysteresis,
                            &motor_enabled);
    rx_age = now - s.last_rx_ms;
    snprintf(buffer, sizeof(buffer),
             "T ms=%lu run=%u valid=%u x=%d v=%d conf=%u raw=%d e=%d "
             "out_m=%ld req=%ld sent=%ld mage=%lu mcnt=%lu dt=%u "
             "age=%lu rej=%lu drop=%u\r\n",
             (unsigned long)now,
             (unsigned int)s.enabled,
             (unsigned int)s.target_valid,
             (int)s.ball_pos,
             (int)s.ball_vel,
             (unsigned int)ball_conf,
             (int)s.raw_error_px,
             (int)s.error_px,
             (long)s.output_milli,
             (long)motor_requested,
             (long)motor_sent,
             (unsigned long)motor_age,
             (unsigned long)motor_count,
             (unsigned int)s.sample_period_ms,
             (unsigned long)rx_age,
             (unsigned long)vision_reject_count,
             (unsigned int)tx_dropped);
    tx_write(buffer);
}

static char ascii_upper(char c)
{
    if (c >= 'a' && c <= 'z') return (char)(c - 'a' + 'A');
    return c;
}

static char *skip_space(char *text)
{
    while (*text == ' ' || *text == '\t') text++;
    return text;
}

/* Parse a signed decimal into thousandths, e.g. "-0.125" -> -125. */
static int parse_milli(const char *text, int32_t *result)
{
    int32_t whole = 0;
    int32_t fraction = 0;
    int32_t scale = 100;
    int32_t sign = 1;
    uint8_t have_digit = 0;

    while (*text == ' ' || *text == '\t') text++;
    if (*text == '-') {
        sign = -1;
        text++;
    } else if (*text == '+') {
        text++;
    }

    while (*text >= '0' && *text <= '9') {
        have_digit = 1;
        if (whole > 1000000L) return 0;
        whole = whole * 10 + (*text - '0');
        text++;
    }

    if (*text == '.') {
        text++;
        while (*text >= '0' && *text <= '9') {
            have_digit = 1;
            if (scale > 0) {
                fraction += (*text - '0') * scale;
                scale /= 10;
            }
            text++;
        }
    }

    while (*text == ' ' || *text == '\t') text++;
    if (!have_digit || *text != '\0') return 0;

    *result = sign * (whole * 1000L + fraction);
    return 1;
}

static void process_command(char *line)
{
    char *name;
    char *value;
    int32_t milli;
    int accepted = 0;

    name = skip_space(line);
    value = name;
    while (*value != '\0' && *value != ' ' &&
           *value != '\t' && *value != '=') {
        *value = ascii_upper(*value);
        value++;
    }

    if (*value != '\0') {
        *value++ = '\0';
        value = skip_space(value);
        if (*value == '=') value = skip_space(value + 1);
    }

    if (strcmp(name, "GET") == 0) {
        send_config();
        return;
    }
    if (strcmp(name, "HELP") == 0) {
        tx_write("CMD GET HELP KP KD KI CENTER SETX DEAD TRIM LIMIT LIMITPOS "
                 "LIMITNEG MINP MINPOS MINNEG MVEL MACC STREAM RUN STOP "
                 "RESETI MOVE MPOS MZERO MHOLD MHYST MEN\r\n");
        return;
    }
    if (strcmp(name, "RESETI") == 0) {
        balance_reset_integral();
        tx_write("OK RESETI\r\n");
        return;
    }
    if (strcmp(name, "STOP") == 0) {
        balance_set_enabled(0);
        tx_write("OK RUN=0\r\n");
        return;
    }
    if (strcmp(name, "MZERO") == 0) {
        BalanceSnapshot snapshot;

        balance_get_snapshot(&snapshot);
        if (snapshot.enabled) {
            send_error("STOP_FIRST");
            return;
        }
        motor_set_zero_here();
        tx_write("OK MZERO\r\n");
        return;
    }
    if (strcmp(name, "MPOS") == 0) {
        BalanceSnapshot snapshot;
        int32_t position;
        char buffer[48];

        balance_get_snapshot(&snapshot);
        if (snapshot.enabled) {
            send_error("STOP_FIRST");
            return;
        }
        if (!motor_read_pos(&position)) {
            send_error("MPOS_TIMEOUT");
            return;
        }
        snprintf(buffer, sizeof(buffer), "MPOS raw=%ld\r\n", (long)position);
        tx_write(buffer);
        return;
    }

    if (!parse_milli(value, &milli)) {
        send_error("VALUE");
        return;
    }

    if (strcmp(name, "KP") == 0) {
        accepted = balance_set_kp_milli(milli);
    } else if (strcmp(name, "KD") == 0) {
        accepted = balance_set_kd_milli(milli);
    } else if (strcmp(name, "KI") == 0) {
        accepted = balance_set_ki_milli(milli);
    } else if (strcmp(name, "DEAD") == 0) {
        accepted = balance_set_deadzone_milli(milli);
    } else if (strcmp(name, "TRIM") == 0) {
        accepted = balance_set_trim_milli(milli);
    } else if (strcmp(name, "MINP") == 0) {
        accepted = balance_set_min_drive_milli(milli);
    } else if (strcmp(name, "MINPOS") == 0) {
        accepted = balance_set_min_pos_milli(milli);
    } else if (strcmp(name, "MINNEG") == 0) {
        accepted = balance_set_min_neg_milli(milli);
    } else if (strcmp(name, "LIMIT") == 0) {
        accepted = balance_set_limit_milli(milli);
    } else if (strcmp(name, "LIMITPOS") == 0) {
        accepted = balance_set_limit_pos_milli(milli);
    } else if (strcmp(name, "LIMITNEG") == 0) {
        accepted = balance_set_limit_neg_milli(milli);
    } else if (strcmp(name, "CENTER") == 0 ||
               strcmp(name, "SETX") == 0) {
        if ((milli % 1000L) == 0) {
            accepted = balance_set_center(milli / 1000L);
        }
    } else if (strcmp(name, "STREAM") == 0) {
        if (milli == 0 || milli == 1000) {
            stream_enabled = (milli == 1000) ? 1 : 0;
            accepted = 1;
        }
    } else if (strcmp(name, "RUN") == 0) {
        if (milli == 0 || milli == 1000) {
            balance_set_enabled((milli == 1000) ? 1 : 0);
            accepted = 1;
        }
    } else if (strcmp(name, "MVEL") == 0 ||
               strcmp(name, "MACC") == 0 ||
               strcmp(name, "MHOLD") == 0 ||
               strcmp(name, "MHYST") == 0 ||
               strcmp(name, "MEN") == 0) {
        BalanceSnapshot snapshot;
        uint16_t rpm;
        uint8_t acc;
        int32_t integer_value;

        balance_get_snapshot(&snapshot);
        if (snapshot.enabled) {
            send_error("STOP_FIRST");
            return;
        }
        if ((milli % 1000L) != 0) {
            send_error("INTEGER");
            return;
        }
        integer_value = milli / 1000L;
        motor_get_speed_accel(&rpm, &acc);
        if (strcmp(name, "MVEL") == 0) {
            if (integer_value < 1 || integer_value > 3000) {
                send_error("RANGE");
                return;
            }
            rpm = (uint16_t)integer_value;
        } else if (strcmp(name, "MACC") == 0) {
            if (integer_value < 0 || integer_value > 255) {
                send_error("RANGE");
                return;
            }
            acc = (uint8_t)integer_value;
        } else if (strcmp(name, "MHOLD") == 0) {
            if (integer_value < 0 ||
                !motor_set_command_hold_ms((uint32_t)integer_value)) {
                send_error("RANGE");
                return;
            }
            accepted = 1;
        } else if (strcmp(name, "MHYST") == 0) {
            if (integer_value < 0 ||
                !motor_set_command_hysteresis((uint32_t)integer_value)) {
                send_error("RANGE");
                return;
            }
            accepted = 1;
        } else {
            if (integer_value == 0) {
                motor_disable();
            } else if (integer_value == 1) {
                motor_enable();
            } else {
                send_error("RANGE");
                return;
            }
            accepted = 1;
        }
        if (strcmp(name, "MVEL") == 0 ||
            strcmp(name, "MACC") == 0) {
            motor_set_speed_accel(rpm, acc);
            accepted = 1;
        }
    } else if (strcmp(name, "MOVE") == 0) {
        BalanceSnapshot snapshot;
        int32_t pulse;

        balance_get_snapshot(&snapshot);
        if (snapshot.enabled) {
            send_error("STOP_FIRST");
            return;
        }
        if ((milli % 1000L) != 0) {
            send_error("INTEGER");
            return;
        }
        pulse = milli / 1000L;
        if (pulse < -400 || pulse > 400) {
            send_error("RANGE");
            return;
        }
        motor_force_target_pulse(pulse);
        accepted = 1;
    } else {
        send_error("COMMAND");
        return;
    }

    if (!accepted) {
        send_error("RANGE");
        return;
    }

    if (strcmp(name, "CENTER") == 0 ||
        strcmp(name, "SETX") == 0 ||
        strcmp(name, "STREAM") == 0 ||
        strcmp(name, "RUN") == 0 ||
        strcmp(name, "MVEL") == 0 ||
        strcmp(name, "MACC") == 0 ||
        strcmp(name, "MHOLD") == 0 ||
        strcmp(name, "MHYST") == 0 ||
        strcmp(name, "MEN") == 0 ||
        strcmp(name, "MOVE") == 0) {
        char buffer[40];
        snprintf(buffer, sizeof(buffer), "OK %s=%ld\r\n",
                 name, (long)(milli / 1000L));
        tx_write(buffer);
    } else {
        send_ok(name, milli);
    }

}

void debug_uart_init(uint32_t baud)
{
    GPIO_InitTypeDef gpio;
    USART_InitTypeDef usart;
    NVIC_InitTypeDef nvic;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);

    gpio.GPIO_Pin = GPIO_Pin_2;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOA, &gpio);

    gpio.GPIO_Pin = GPIO_Pin_3;
    gpio.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &gpio);

    usart.USART_BaudRate = baud;
    usart.USART_WordLength = USART_WordLength_8b;
    usart.USART_StopBits = USART_StopBits_1;
    usart.USART_Parity = USART_Parity_No;
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;
    USART_Init(USART2, &usart);

    USART2->SR;
    USART2->DR;
    USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);

    nvic.NVIC_IRQChannel = USART2_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 2;
    nvic.NVIC_IRQChannelSubPriority = 0;
    nvic.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&nvic);

    USART_Cmd(USART2, ENABLE);
    tx_write("READY BALANCE_TUNER V1\r\n");
    send_config();
}

void debug_uart_task(uint32_t now)
{
    char line[DEBUG_LINE_SIZE];
    uint8_t i;

    if (rx_line_ready) {
        USART_ITConfig(USART2, USART_IT_RXNE, DISABLE);
        for (i = 0; i < DEBUG_LINE_SIZE; i++) {
            line[i] = rx_line[i];
            if (line[i] == '\0') break;
        }
        line[DEBUG_LINE_SIZE - 1] = '\0';
        rx_line_ready = 0;
        USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);
        process_command(line);
    }

    if (stream_enabled &&
        (uint32_t)(now - last_telemetry_ms) >= TELEMETRY_PERIOD_MS) {
        last_telemetry_ms = now;
        send_telemetry(now);
    }
}

void USART2_IRQHandler(void)
{
    if (USART_GetITStatus(USART2, USART_IT_RXNE) != RESET) {
        uint8_t c = (uint8_t)(USART2->DR & 0xFF);

        if (c == '\n' || c == '\r') {
            if (rx_work_index > 0 && !rx_line_ready) {
                uint8_t i;
                rx_work[rx_work_index] = '\0';
                for (i = 0; i <= rx_work_index; i++) {
                    rx_line[i] = rx_work[i];
                }
                rx_line_ready = 1;
            }
            rx_work_index = 0;
        } else if (rx_work_index < (DEBUG_LINE_SIZE - 1)) {
            rx_work[rx_work_index++] = (char)c;
        } else {
            rx_work_index = 0;
        }
    }

    if (USART_GetITStatus(USART2, USART_IT_TXE) != RESET) {
        if (tx_tail != tx_head) {
            USART2->DR = tx_buffer[tx_tail];
            tx_tail = (uint16_t)((tx_tail + 1U) % DEBUG_TX_SIZE);
        } else {
            USART_ITConfig(USART2, USART_IT_TXE, DISABLE);
        }
    }
}
