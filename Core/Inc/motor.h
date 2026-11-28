/**
  ******************************************************************************
  * @file           : motor.h
  * @brief          : Header for TB6612FNG dual DC motor driver on STM32F401RE
  ******************************************************************************
  */

#ifndef __MOTOR_H
#define __MOTOR_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdbool.h>

#define MOTOR_PWM_MAX          1000
#define MOTOR_PWM_MIN         -1000
#define MOTOR_PWM_DEADBAND       30
#define MOTOR_SLEW_STEP_DEFAULT  50  /* Maximum PWM step change per 10ms control cycle */

typedef enum {
    MOTOR_DIR_COAST = 0,
    MOTOR_DIR_FORWARD,
    MOTOR_DIR_REVERSE,
    MOTOR_DIR_BRAKE
} motor_direction_t;

typedef struct {
    int16_t current_left_pwm;
    int16_t current_right_pwm;
    int16_t target_left_pwm;
    int16_t target_right_pwm;
    uint16_t slew_step;
    bool is_standby;
} motor_controller_t;

void motor_init(TIM_HandleTypeDef *htim);
void motor_set_speeds(int16_t left_pwm, int16_t right_pwm);
void motor_update_slew(int16_t target_left, int16_t target_right);
void motor_brake(void);
void motor_coast(void);
void motor_set_standby(bool standby_active);
void motor_emergency_stop(void);
void motor_get_speeds(int16_t *current_left, int16_t *current_right);

#ifdef __cplusplus
}
#endif

#endif /* __MOTOR_H */
