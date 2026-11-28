/**
  ******************************************************************************
  * @file           : motor.c
  * @brief          : Production driver for TB6612FNG differential drive on STM32F401RE
  ******************************************************************************
  */

#include "motor.h"
#include <stdlib.h>

static TIM_HandleTypeDef *s_htim_motor = NULL;
static motor_controller_t s_motor_ctrl = {
    .current_left_pwm = 0,
    .current_right_pwm = 0,
    .target_left_pwm = 0,
    .target_right_pwm = 0,
    .slew_step = MOTOR_SLEW_STEP_DEFAULT,
    .is_standby = false
};

static void motor_set_hardware_left(int16_t pwm)
{
    if (s_htim_motor == NULL) {
        return;
    }

    /* Left Motor is wired to TB6612 Channel A (AO1 / AO2) */
    /* Inverted polarity to match opposite chassis motor mounting: AIN1=RESET, AIN2=SET for Forward */
    if (pwm > 0) {
        /* Forward */
        HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, GPIO_PIN_RESET);      /* A0 (PA0) */
        HAL_GPIO_WritePin(AIN1_ALT_GPIO_Port, AIN1_ALT_Pin, GPIO_PIN_RESET); /* Morpho (PB12) */
        HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, GPIO_PIN_SET);        /* A1 (PA1) */
        HAL_GPIO_WritePin(AIN2_ALT_GPIO_Port, AIN2_ALT_Pin, GPIO_PIN_SET);   /* Morpho (PB13) */
        __HAL_TIM_SET_COMPARE(s_htim_motor, TIM_CHANNEL_1, (uint32_t)pwm);
    } else if (pwm < 0) {
        /* Reverse */
        HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, GPIO_PIN_SET);        /* A0 (PA0) */
        HAL_GPIO_WritePin(AIN1_ALT_GPIO_Port, AIN1_ALT_Pin, GPIO_PIN_SET);   /* Morpho (PB12) */
        HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, GPIO_PIN_RESET);      /* A1 (PA1) */
        HAL_GPIO_WritePin(AIN2_ALT_GPIO_Port, AIN2_ALT_Pin, GPIO_PIN_RESET); /* Morpho (PB13) */
        __HAL_TIM_SET_COMPARE(s_htim_motor, TIM_CHANNEL_1, (uint32_t)(-pwm));
    } else {
        /* Coast / Stop */
        HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(AIN1_ALT_GPIO_Port, AIN1_ALT_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(AIN2_ALT_GPIO_Port, AIN2_ALT_Pin, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(s_htim_motor, TIM_CHANNEL_1, 0);
    }
}

static void motor_set_hardware_right(int16_t pwm)
{
    if (s_htim_motor == NULL) {
        return;
    }

    /* Right Motor is wired to TB6612 Channel B (BO1 / BO2) */
    /* Simultaneously outputs to Arduino Headers (A2/A3) AND Morpho Headers (PB14/PB15) */
    if (pwm > 0) {
        /* Forward */
        HAL_GPIO_WritePin(BIN1_GPIO_Port, BIN1_Pin, GPIO_PIN_SET);        /* A2 (PA4) */
        HAL_GPIO_WritePin(BIN1_ALT_GPIO_Port, BIN1_ALT_Pin, GPIO_PIN_SET);   /* Morpho (PB14) */
        HAL_GPIO_WritePin(BIN2_GPIO_Port, BIN2_Pin, GPIO_PIN_RESET);      /* A3 (PB0) */
        HAL_GPIO_WritePin(BIN2_ALT_GPIO_Port, BIN2_ALT_Pin, GPIO_PIN_RESET); /* Morpho (PB15) */
        __HAL_TIM_SET_COMPARE(s_htim_motor, TIM_CHANNEL_2, (uint32_t)pwm);
    } else if (pwm < 0) {
        /* Reverse */
        HAL_GPIO_WritePin(BIN1_GPIO_Port, BIN1_Pin, GPIO_PIN_RESET);      /* A2 (PA4) */
        HAL_GPIO_WritePin(BIN1_ALT_GPIO_Port, BIN1_ALT_Pin, GPIO_PIN_RESET); /* Morpho (PB14) */
        HAL_GPIO_WritePin(BIN2_GPIO_Port, BIN2_Pin, GPIO_PIN_SET);        /* A3 (PB0) */
        HAL_GPIO_WritePin(BIN2_ALT_GPIO_Port, BIN2_ALT_Pin, GPIO_PIN_SET);   /* Morpho (PB15) */
        __HAL_TIM_SET_COMPARE(s_htim_motor, TIM_CHANNEL_2, (uint32_t)(-pwm));
    } else {
        /* Coast / Stop */
        HAL_GPIO_WritePin(BIN1_GPIO_Port, BIN1_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(BIN1_ALT_GPIO_Port, BIN1_ALT_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(BIN2_GPIO_Port, BIN2_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(BIN2_ALT_GPIO_Port, BIN2_ALT_Pin, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(s_htim_motor, TIM_CHANNEL_2, 0);
    }
}

void motor_init(TIM_HandleTypeDef *htim)
{
    s_htim_motor = htim;

    /* 1. Drive STBY (PA10 / D2) HIGH to take TB6612FNG out of shutdown/standby mode */
    HAL_GPIO_WritePin(STBY_GPIO_Port, STBY_Pin, GPIO_PIN_SET);
    s_motor_ctrl.is_standby = false;

    /* 2. Configure direction pins to safe idle state (LOW) */
    HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin | AIN2_Pin | BIN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(BIN2_GPIO_Port, BIN2_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(AIN1_ALT_GPIO_Port, AIN1_ALT_Pin | AIN2_ALT_Pin | BIN1_ALT_Pin | BIN2_ALT_Pin, GPIO_PIN_RESET);

    /* 3. Start TIM1 PWM Generation on Channel 1 (PA8 / D7) and Channel 2 (PA9 / D8) */
    HAL_TIM_PWM_Start(s_htim_motor, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(s_htim_motor, TIM_CHANNEL_2);

    /* 
     * 4. CRITICAL FOR STM32 ADVANCED TIMERS (TIM1 / TIM8):
     * The Main Output Enable (MOE) bit in the BDTR register must be explicitly enabled!
     * Without setting MOE, the timer output stage remains disabled, and no PWM pulses
     * will ever appear on PA8 and PA9 pins even if the timer counter is running.
     */
    __HAL_TIM_MOE_ENABLE(s_htim_motor);

    /* 5. Initialize compare registers to 0 */
    __HAL_TIM_SET_COMPARE(s_htim_motor, TIM_CHANNEL_1, 0);
    __HAL_TIM_SET_COMPARE(s_htim_motor, TIM_CHANNEL_2, 0);

    s_motor_ctrl.current_left_pwm = 0;
    s_motor_ctrl.current_right_pwm = 0;
    s_motor_ctrl.target_left_pwm = 0;
    s_motor_ctrl.target_right_pwm = 0;
}

void motor_set_speeds(int16_t left_pwm, int16_t right_pwm)
{
    /* Clamp Left */
    if (left_pwm > MOTOR_PWM_MAX) {
        left_pwm = MOTOR_PWM_MAX;
    } else if (left_pwm < MOTOR_PWM_MIN) {
        left_pwm = MOTOR_PWM_MIN;
    } else if (abs(left_pwm) < MOTOR_PWM_DEADBAND) {
        left_pwm = 0;
    }

    /* Clamp Right */
    if (right_pwm > MOTOR_PWM_MAX) {
        right_pwm = MOTOR_PWM_MAX;
    } else if (right_pwm < MOTOR_PWM_MIN) {
        right_pwm = MOTOR_PWM_MIN;
    } else if (abs(right_pwm) < MOTOR_PWM_DEADBAND) {
        right_pwm = 0;
    }

    s_motor_ctrl.current_left_pwm = left_pwm;
    s_motor_ctrl.current_right_pwm = right_pwm;

    motor_set_hardware_left(left_pwm);
    motor_set_hardware_right(right_pwm);
}

void motor_update_slew(int16_t target_left, int16_t target_right)
{
    /* Clamp targets */
    if (target_left > MOTOR_PWM_MAX) target_left = MOTOR_PWM_MAX;
    if (target_left < MOTOR_PWM_MIN) target_left = MOTOR_PWM_MIN;
    if (target_right > MOTOR_PWM_MAX) target_right = MOTOR_PWM_MAX;
    if (target_right < MOTOR_PWM_MIN) target_right = MOTOR_PWM_MIN;

    s_motor_ctrl.target_left_pwm = target_left;
    s_motor_ctrl.target_right_pwm = target_right;

    int16_t step = (int16_t)s_motor_ctrl.slew_step;

    /* Ramp Left */
    int16_t diff_left = target_left - s_motor_ctrl.current_left_pwm;
    if (diff_left > step) {
        s_motor_ctrl.current_left_pwm += step;
    } else if (diff_left < -step) {
        s_motor_ctrl.current_left_pwm -= step;
    } else {
        s_motor_ctrl.current_left_pwm = target_left;
    }

    /* Ramp Right */
    int16_t diff_right = target_right - s_motor_ctrl.current_right_pwm;
    if (diff_right > step) {
        s_motor_ctrl.current_right_pwm += step;
    } else if (diff_right < -step) {
        s_motor_ctrl.current_right_pwm -= step;
    } else {
        s_motor_ctrl.current_right_pwm = target_right;
    }

    /* Apply deadband */
    int16_t apply_left = s_motor_ctrl.current_left_pwm;
    int16_t apply_right = s_motor_ctrl.current_right_pwm;
    if (abs(apply_left) < MOTOR_PWM_DEADBAND && target_left == 0) apply_left = 0;
    if (abs(apply_right) < MOTOR_PWM_DEADBAND && target_right == 0) apply_right = 0;

    motor_set_hardware_left(apply_left);
    motor_set_hardware_right(apply_right);
}

void motor_brake(void)
{
    if (s_htim_motor == NULL) {
        return;
    }

    /* TB6612 Short Brake Mode: IN1 = HIGH, IN2 = HIGH */
    HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin | AIN2_Pin | BIN1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(BIN2_GPIO_Port, BIN2_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(AIN1_ALT_GPIO_Port, AIN1_ALT_Pin | AIN2_ALT_Pin | BIN1_ALT_Pin | BIN2_ALT_Pin, GPIO_PIN_SET);

    __HAL_TIM_SET_COMPARE(s_htim_motor, TIM_CHANNEL_1, 0);
    __HAL_TIM_SET_COMPARE(s_htim_motor, TIM_CHANNEL_2, 0);

    s_motor_ctrl.current_left_pwm = 0;
    s_motor_ctrl.current_right_pwm = 0;
    s_motor_ctrl.target_left_pwm = 0;
    s_motor_ctrl.target_right_pwm = 0;
}

void motor_coast(void)
{
    if (s_htim_motor == NULL) {
        return;
    }

    /* TB6612 Stop/Coast Mode: IN1 = LOW, IN2 = LOW */
    HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin | AIN2_Pin | BIN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(BIN2_GPIO_Port, BIN2_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(AIN1_ALT_GPIO_Port, AIN1_ALT_Pin | AIN2_ALT_Pin | BIN1_ALT_Pin | BIN2_ALT_Pin, GPIO_PIN_RESET);

    __HAL_TIM_SET_COMPARE(s_htim_motor, TIM_CHANNEL_1, 0);
    __HAL_TIM_SET_COMPARE(s_htim_motor, TIM_CHANNEL_2, 0);

    s_motor_ctrl.current_left_pwm = 0;
    s_motor_ctrl.current_right_pwm = 0;
    s_motor_ctrl.target_left_pwm = 0;
    s_motor_ctrl.target_right_pwm = 0;
}

void motor_set_standby(bool standby_active)
{
    s_motor_ctrl.is_standby = standby_active;
    if (standby_active) {
        /* STBY = LOW puts TB6612 in low-power standby mode */
        HAL_GPIO_WritePin(STBY_GPIO_Port, STBY_Pin, GPIO_PIN_RESET);
    } else {
        /* STBY = HIGH brings TB6612 out of standby */
        HAL_GPIO_WritePin(STBY_GPIO_Port, STBY_Pin, GPIO_PIN_SET);
    }
}

void motor_emergency_stop(void)
{
    motor_brake();
}

void motor_get_speeds(int16_t *current_left, int16_t *current_right)
{
    if (current_left != NULL) {
        *current_left = s_motor_ctrl.current_left_pwm;
    }
    if (current_right != NULL) {
        *current_right = s_motor_ctrl.current_right_pwm;
    }
}
