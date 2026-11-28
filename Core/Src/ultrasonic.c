/**
  ******************************************************************************
  * @file           : ultrasonic.c
  * @brief          : Production driver for HC-SR04 ultrasonic range sensor
  ******************************************************************************
  */

#include "ultrasonic.h"

static float s_filtered_distance_cm = 100.0f;
static bool s_obstacle_flag = false;

static void delay_us(uint32_t us)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t ticks = us * (SystemCoreClock / 1000000U);
    while ((DWT->CYCCNT - start) < ticks) {
        /* Busy wait with DWT cycle counter */
    }
}

void ultrasonic_init(void)
{
    /* Enable DWT Cycle Counter on Cortex-M4 for microsecond timing */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    /* Ensure Trigger pin PB8 is LOW */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_RESET);
    delay_us(50);
}

float ultrasonic_read_distance_cm(void)
{
    uint32_t ticks_per_us = (SystemCoreClock / 1000000U);

    /* 1. Generate 10 microsecond Trigger pulse on PB8 */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_RESET);
    delay_us(2);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);
    delay_us(10);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_RESET);

    /* 2. Wait for Echo pin PB9 to transition to HIGH (with bounded 500us timeout) */
    uint32_t wait_start = DWT->CYCCNT;
    uint32_t wait_timeout_ticks = 500U * ticks_per_us; /* 500 us max wait to never block UART */
    while (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_9) == GPIO_PIN_RESET) {
        if ((DWT->CYCCNT - wait_start) >= wait_timeout_ticks) {
            s_obstacle_flag = false; /* Sensor disconnected or no echo: Safe */
            return -1.0f;
        }
    }

    /* 3. Measure duration that Echo pin PB9 remains HIGH */
    uint32_t echo_start = DWT->CYCCNT;
    uint32_t echo_timeout_ticks = ULTRASONIC_TIMEOUT_US * ticks_per_us; /* ~30ms */
    while (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_9) == GPIO_PIN_SET) {
        if ((DWT->CYCCNT - echo_start) >= echo_timeout_ticks) {
            s_obstacle_flag = false;
            return -1.0f;
        }
    }
    uint32_t echo_end = DWT->CYCCNT;

    /* 4. Convert measured cycle count to microseconds */
    uint32_t echo_duration_us = (echo_end - echo_start) / ticks_per_us;

    /* 5. Calculate physical distance in cm: Distance = (Time * Speed of Sound) / 2 */
    float distance_cm = (float)echo_duration_us / 58.0f;

    if (distance_cm < ULTRASONIC_MIN_DISTANCE_CM || distance_cm > ULTRASONIC_MAX_DISTANCE_CM) {
        s_obstacle_flag = false;
        return -1.0f; /* Out of valid physical range */
    }

    /* 6. Update exponential moving average filter */
    s_filtered_distance_cm = (0.75f * s_filtered_distance_cm) + (0.25f * distance_cm);

    /* 7. Update safety obstacle detection flag */
    if (s_filtered_distance_cm <= ULTRASONIC_OBSTACLE_THRESHOLD_CM) {
        s_obstacle_flag = true;
    } else {
        s_obstacle_flag = false;
    }

    return distance_cm;
}

float ultrasonic_get_filtered_distance_cm(void)
{
    return s_filtered_distance_cm;
}

bool ultrasonic_is_obstacle_detected(void)
{
    return s_obstacle_flag;
}
