#pragma once
#ifndef MOTOR_H
#define MOTOR_H

#include <Arduino.h>
#include <math.h>

#define WHEEL_RADIUS_M 0.02f  // metres
#define WHEEL_BASE_M 0.135f	  // metres (centre-to-centre, matches actual bot)
#define ENCODER_CPR 358		  // ppr × gear_ratio × quadrature
							  // e.g.= 7 PPR × 4 × 30
#define MAX_WHEEL_RAD_S 10.0f // rad/s — tune to your motor

// ─────────────────────────────────────────────
//  MOTOR DRIVER PINS  (TB6612FNG)
// ─────────────────────────────────────────────
#define PWMA 4
#define AIN1 14
#define AIN2 18
#define PWMB 19
#define BIN1 16
#define BIN2 17
#define STBY 13

// ─────────────────────────────────────────────
//  USER BUTTON PIN
// ─────────────────────────────────────────────
#define BUTTON 32

// ─────────────────────────────────────────────
//  ENCODER PINS (GPI 34, 35, 36, 39 are input-only)
// ─────────────────────────────────────────────
#define ENC_MOTOR1_C1 34 // Needs external pull-up
#define ENC_MOTOR1_C2 35 // Needs external pull-up
#define ENC_MOTOR2_C1 36 // Needs external pull-up
#define ENC_MOTOR2_C2 39 // Needs external pull-up

// Mapping Motor 1 / Motor 2 to Left / Right (Adjust aliases if swapped)
#define ENC_LEFT_C1 ENC_MOTOR1_C1
#define ENC_LEFT_C2 ENC_MOTOR1_C2
#define ENC_RIGHT_C1 ENC_MOTOR2_C1
#define ENC_RIGHT_C2 ENC_MOTOR2_C2

// ─────────────────────────────────────────────
//  PWM / TIMING LIMITS
// ─────────────────────────────────────────────
#define MAX_MOTOR_PWM 200
#define MIN_MOTOR_PWM 60
#define CMD_TIMEOUT_MS 500 // watchdog after first cmd_vel

// ─────────────────────────────────────────────
//  EXTERN STATE — defined in motor.cpp
// ─────────────────────────────────────────────
extern volatile long enc_right;
extern volatile long enc_left;

extern float odom_x;
extern float odom_y;
extern float odom_theta;
extern float odom_vx;
extern float odom_vtheta;

extern float cmd_linear_x;
extern float cmd_angular_z;
extern unsigned long last_cmd_ms; // ULONG_MAX = "no cmd yet"

extern bool motor_enabled;

// ─────────────────────────────────────────────
//  FUNCTION PROTOTYPES
// ─────────────────────────────────────────────
void IRAM_ATTR isr_right_encoder();
void IRAM_ATTR isr_left_encoder();

void motor_setup();
void motor_stop_all();
void motor_apply_twist(float linear, float angular);

// dt = seconds since last call. Encoder-only dead reckoning.
void motor_update_odometry(float dt);

void motor_poll_button();
void motor_drive_tick();

#endif // MOTOR_H