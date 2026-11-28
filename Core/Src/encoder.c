/**
  ******************************************************************************
  * @file           : encoder.c
  * @brief          : Production quadrature encoder tracking and odometry for GA12-N20
  ******************************************************************************
  */

#include "encoder.h"
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

static TIM_HandleTypeDef *s_htim_enc_l = NULL;
static TIM_HandleTypeDef *s_htim_enc_r = NULL;

static uint16_t s_last_cnt_l = 0;
static uint16_t s_last_cnt_r = 0;

static encoder_data_t s_enc_data = {0};

void encoder_init(TIM_HandleTypeDef *htim_left, TIM_HandleTypeDef *htim_right)
{
    s_htim_enc_l = htim_left;
    s_htim_enc_r = htim_right;

    if (s_htim_enc_l != NULL) {
        __HAL_TIM_SET_COUNTER(s_htim_enc_l, 0);
        HAL_TIM_Encoder_Start(s_htim_enc_l, TIM_CHANNEL_ALL);
        s_last_cnt_l = 0;
    }

    if (s_htim_enc_r != NULL) {
        __HAL_TIM_SET_COUNTER(s_htim_enc_r, 0);
        HAL_TIM_Encoder_Start(s_htim_enc_r, TIM_CHANNEL_ALL);
        s_last_cnt_r = 0;
    }

    encoder_reset();
}

void encoder_update(uint32_t delta_time_ms)
{
    if (delta_time_ms == 0) {
        return;
    }

    /* 1. Fetch current 16-bit hardware counter values */
    uint16_t current_cnt_l = 0;
    uint16_t current_cnt_r = 0;

    if (s_htim_enc_l != NULL) {
        current_cnt_l = (uint16_t)__HAL_TIM_GET_COUNTER(s_htim_enc_l);
    }
    if (s_htim_enc_r != NULL) {
        current_cnt_r = (uint16_t)__HAL_TIM_GET_COUNTER(s_htim_enc_r);
    }

    /* 2. Calculate signed 16-bit tick deltas (automatically handles 0-65535 rollover) */
    int16_t delta_l = (int16_t)(current_cnt_l - s_last_cnt_l);
    int16_t delta_r = (int16_t)(current_cnt_r - s_last_cnt_r);

    s_last_cnt_l = current_cnt_l;
    s_last_cnt_r = current_cnt_r;

    s_enc_data.delta_ticks_l = delta_l;
    s_enc_data.delta_ticks_r = delta_r;

    /* 3. Accumulate total ticks */
    s_enc_data.total_ticks_l += (int32_t)delta_l;
    s_enc_data.total_ticks_r += (int32_t)delta_r;

    /* 4. Convert ticks to wheel RPM */
    float dt_sec = (float)delta_time_ms / 1000.0f;
    s_enc_data.rpm_l = ((float)delta_l / ENCODER_TICKS_PER_REV) * (60.0f / dt_sec);
    s_enc_data.rpm_r = ((float)delta_r / ENCODER_TICKS_PER_REV) * (60.0f / dt_sec);

    /* 5. Calculate physical displacement */
    float mm_per_tick = (M_PI * ROBOT_WHEEL_DIAMETER_MM) / ENCODER_TICKS_PER_REV;
    float dist_l_mm = (float)delta_l * mm_per_tick;
    float dist_r_mm = (float)delta_r * mm_per_tick;

    /* Differential drive kinematics */
    float delta_center_mm = (dist_l_mm + dist_r_mm) / 2.0f;
    float delta_theta = (dist_r_mm - dist_l_mm) / ROBOT_WHEEL_BASE_MM;

    s_enc_data.delta_distance_mm = delta_center_mm;
    s_enc_data.delta_theta_rad = delta_theta;

    s_enc_data.total_distance_mm += delta_center_mm;
    s_enc_data.total_heading_rad += delta_theta;

    s_enc_data.linear_speed_mm_s = delta_center_mm / dt_sec;
}

void encoder_reset(void)
{
    if (s_htim_enc_l != NULL) {
        __HAL_TIM_SET_COUNTER(s_htim_enc_l, 0);
        s_last_cnt_l = 0;
    }
    if (s_htim_enc_r != NULL) {
        __HAL_TIM_SET_COUNTER(s_htim_enc_r, 0);
        s_last_cnt_r = 0;
    }

    s_enc_data.total_ticks_l = 0;
    s_enc_data.total_ticks_r = 0;
    s_enc_data.delta_ticks_l = 0;
    s_enc_data.delta_ticks_r = 0;
    s_enc_data.rpm_l = 0.0f;
    s_enc_data.rpm_r = 0.0f;
    s_enc_data.linear_speed_mm_s = 0.0f;
    s_enc_data.delta_distance_mm = 0.0f;
    s_enc_data.delta_theta_rad = 0.0f;
    s_enc_data.total_distance_mm = 0.0f;
    s_enc_data.total_heading_rad = 0.0f;
}

const encoder_data_t* encoder_get_data(void)
{
    return &s_enc_data;
}
