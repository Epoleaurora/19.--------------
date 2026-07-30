#ifndef BALANCE_CONTROL_H
#define BALANCE_CONTROL_H

#include <stdint.h>

typedef struct {
    int16_t center_px;
    int32_t deadzone_milli;
    int32_t kp_milli;
    int32_t kd_milli;
    int32_t ki_milli;
    int32_t trim_milli;
    int32_t min_pos_milli;
    int32_t min_neg_milli;
    int32_t limit_pos_milli;
    int32_t limit_neg_milli;
    int16_t ball_pos;
    int16_t ball_vel;
    int16_t raw_error_px;
    int16_t error_px;
    int32_t integral_milli;
    int32_t output_milli;
    int32_t target_pulse;
    uint32_t last_rx_ms;
    uint16_t sample_period_ms;
    uint8_t target_valid;
    uint8_t enabled;
} BalanceSnapshot;

void update_target(int16_t pos_px, int16_t vel_px, uint32_t now);
void clear_target(void);
void balance_tick(uint32_t now);
void check_rx_timeout(uint32_t now);

void balance_get_snapshot(BalanceSnapshot *snapshot);
int balance_set_center(int32_t center_px);
int balance_set_deadzone_milli(int32_t value);
int balance_set_kp_milli(int32_t value);
int balance_set_kd_milli(int32_t value);
int balance_set_ki_milli(int32_t value);
int balance_set_trim_milli(int32_t value);
int balance_set_min_drive_milli(int32_t value);
int balance_set_min_pos_milli(int32_t value);
int balance_set_min_neg_milli(int32_t value);
int balance_set_limit_milli(int32_t value);
int balance_set_limit_pos_milli(int32_t value);
int balance_set_limit_neg_milli(int32_t value);
void balance_reset_integral(void);
void balance_set_enabled(uint8_t enabled);

#endif
