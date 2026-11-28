/**
  ******************************************************************************
  * @file           : encoder.h
  * @brief          : Header for GA12-N20 quadrature encoder odometry tracking
  ******************************************************************************
  */

#ifndef __ENCODER_H
#define __ENCODER_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>

/* Physical kinematic robot parameters */
#define ENCODER_TICKS_PER_REV     840.0f  /* 7 PPR * 4 (quadrature) * 30:1 gear ratio = 840 ticks/rev */
#define ROBOT_WHEEL_DIAMETER_MM    43.0f  /* Standard GA12-N20 rubber wheel diameter (mm) */
#define ROBOT_WHEEL_BASE_MM        95.0f  /* Track width between left and right wheels (mm) */

typedef struct {
    int32_t total_ticks_l;
    int32_t total_ticks_r;
    int16_t delta_ticks_l;
    int16_t delta_ticks_r;
    float rpm_l;
    float rpm_r;
    float linear_speed_mm_s;
    float delta_distance_mm;
    float delta_theta_rad;
    float total_distance_mm;
    float total_heading_rad;
} encoder_data_t;

void encoder_init(TIM_HandleTypeDef *htim_left, TIM_HandleTypeDef *htim_right);
void encoder_update(uint32_t delta_time_ms);
void encoder_reset(void);
const encoder_data_t* encoder_get_data(void);

#ifdef __cplusplus
}
#endif

#endif /* __ENCODER_H */
