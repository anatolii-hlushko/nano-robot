#pragma once

// Seeed Studio XIAO ESP32S3 Sense: camera connector (OV2640 / OV3660 / OV5640)
#define CAM_PIN_PWDN -1
#define CAM_PIN_RESET -1
#define CAM_PIN_XCLK 10
#define CAM_PIN_SIOD 40
#define CAM_PIN_SIOC 39
#define CAM_PIN_D7 48
#define CAM_PIN_D6 11
#define CAM_PIN_D5 12
#define CAM_PIN_D4 14
#define CAM_PIN_D3 16
#define CAM_PIN_D2 18
#define CAM_PIN_D1 17
#define CAM_PIN_D0 15
#define CAM_PIN_VSYNC 38
#define CAM_PIN_HREF 47
#define CAM_PIN_PCLK 13

// DRV8833 motor driver
#define MOTOR_EN_PIN 6   // D5 -> EEP/SLEEP (optional; driven HIGH)
#define MOTOR_R_A_PIN 1  // D0 -> IN1  (right motor on OUT1/OUT2)
#define MOTOR_R_B_PIN 2  // D1 -> IN2
#define MOTOR_L_A_PIN 4  // D3 -> IN3  (left motor on OUT3/OUT4)
#define MOTOR_L_B_PIN 5  // D4 -> IN4
