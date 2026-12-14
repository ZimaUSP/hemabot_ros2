/*
Autor  : Alicia Mei
Data    :   19/03/2025
Descrição: Código simples para teste de funcionamento do Driver TCRT500
*/

#ifndef __MOTOR_ENCODER_H__
#define __MOTOR_ENCODER_H__

#ifdef __cplusplus
extern "C"{
#endif

#include <stdio.h>
#include <stdlib.h>
#include <signal.h>
#include <wiringPi.h>

#include "KeyesDriver.h"
#include "firmware_minihema/PinPlannerRasp.h"

#define LEFT_WHL_ENC_D0   PIN_LEFT_WHL_ENC_D0
#define RIGHT_WHL_ENC_D0  PIN_RIGHT_WHL_ENC_D0

#define LEFT_WHL_ENC_DIR  PIN_LEFT_WHL_ENC_DIR
#define RIGHT_WHL_ENC_DIR PIN_RIGHT_WHL_ENC_DIR

#define LEFT_WHL_ENC_A0   PIN_LEFT_WHL_ENC_A0
#define RIGHT_WHL_ENC_A0  PIN_RIGHT_WHL_ENC_A0

void handler(int signo);
void add_left_wheel();
void add_right_wheel();
typedef struct {
  int left;
  int right;
} MotorPwmCounts;

// Applies signed duty cycles in [-1, 1] and returns the signed PWM counts sent to the drivers.
MotorPwmCounts set_motor_duties(double left_duty, double right_duty);
void read_encoder_values(int *left_encoder_value, int *right_encoder_value);
void read_encoder_snapshot(int *left_ticks, unsigned int *left_pulse_us,
                           int *right_ticks, unsigned int *right_pulse_us);

extern volatile int left_wheel_pulse_count;
extern volatile int right_wheel_pulse_count;
extern volatile int left_wheel_direction;
extern volatile int right_wheel_direction;
extern volatile unsigned int left_wheel_pulse_us;
extern volatile unsigned int right_wheel_pulse_us;

#ifdef __cplusplus
}
#endif

#endif
