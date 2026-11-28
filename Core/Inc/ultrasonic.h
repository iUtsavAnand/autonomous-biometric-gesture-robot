/**
  ******************************************************************************
  * @file           : ultrasonic.h
  * @brief          : Header for HC-SR04 ultrasonic range sensor on STM32F401RE
  ******************************************************************************
  */

#ifndef __ULTRASONIC_H
#define __ULTRASONIC_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdbool.h>

#define ULTRASONIC_MIN_DISTANCE_CM         1.0f
#define ULTRASONIC_MAX_DISTANCE_CM       400.0f
#define ULTRASONIC_OBSTACLE_THRESHOLD_CM   2.5f
#define ULTRASONIC_TIMEOUT_US            30000U /* ~5 meters roundtrip timeout */

void ultrasonic_init(void);
float ultrasonic_read_distance_cm(void);
float ultrasonic_get_filtered_distance_cm(void);
bool ultrasonic_is_obstacle_detected(void);

#ifdef __cplusplus
}
#endif

#endif /* __ULTRASONIC_H */
