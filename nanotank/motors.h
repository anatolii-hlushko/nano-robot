#pragma once
#include <Arduino.h>
#include "pins.h"

// Motor PWM uses LEDC channels 0-3, which land on timers 0-1.
// The camera clock (XCLK) is moved to channel 7 / timer 3 in camera.h.
// The camera driver configures LEDC behind Arduino's back, so if both used
// the defaults (channel 0 / timer 0), every motor command would rewrite the
// camera clock and freeze the video.
#define MOTOR_PWM_BITS 8
#define MOTOR_PWM_MAX 255

static SemaphoreHandle_t motorLock = nullptr;
static volatile uint32_t lastDriveMs = 0;
static volatile bool motorsRunning = false;

// speed: -255..255. Positive turns the motor the way the original firmware
// called "forward" (current into the B input).
// Slow decay: one input held high, the other PWM'd, so the off-phase brakes
// instead of coasting. Low speeds are much more controllable this way.
static void driveOne(uint8_t pinA, uint8_t pinB, int speed) {
  int mag = abs(speed);
  if (mag < 8) {  // dead zone: coast
    ledcWrite(pinA, 0);
    ledcWrite(pinB, 0);
    return;
  }
  if (mag > MOTOR_PWM_MAX) mag = MOTOR_PWM_MAX;
  // Map 8..255 onto MOTOR_MIN_DUTY..255 so small inputs still overcome friction.
  uint32_t duty = MOTOR_MIN_DUTY + (uint32_t)(MOTOR_PWM_MAX - MOTOR_MIN_DUTY) * (mag - 8) / (MOTOR_PWM_MAX - 8);
  if (speed > 0) {
    ledcWrite(pinB, MOTOR_PWM_MAX);
    ledcWrite(pinA, MOTOR_PWM_MAX - duty);
  } else {
    ledcWrite(pinA, MOTOR_PWM_MAX);
    ledcWrite(pinB, MOTOR_PWM_MAX - duty);
  }
}

static void motorsDrive(int left, int right) {
  if (LEFT_REVERSED) left = -left;
  if (RIGHT_REVERSED) right = -right;
  xSemaphoreTake(motorLock, portMAX_DELAY);
  driveOne(MOTOR_L_A_PIN, MOTOR_L_B_PIN, left);
  driveOne(MOTOR_R_A_PIN, MOTOR_R_B_PIN, right);
  motorsRunning = (left != 0 || right != 0);
  lastDriveMs = millis();
  xSemaphoreGive(motorLock);
}

static void motorsSetup() {
  motorLock = xSemaphoreCreateMutex();
  pinMode(MOTOR_EN_PIN, OUTPUT);
  digitalWrite(MOTOR_EN_PIN, HIGH);
  ledcAttachChannel(MOTOR_L_A_PIN, MOTOR_PWM_FREQ, MOTOR_PWM_BITS, 0);
  ledcAttachChannel(MOTOR_L_B_PIN, MOTOR_PWM_FREQ, MOTOR_PWM_BITS, 1);
  ledcAttachChannel(MOTOR_R_A_PIN, MOTOR_PWM_FREQ, MOTOR_PWM_BITS, 2);
  ledcAttachChannel(MOTOR_R_B_PIN, MOTOR_PWM_FREQ, MOTOR_PWM_BITS, 3);
  motorsDrive(0, 0);
}

// Stops the tank if the browser stops sending (closed tab, lost WiFi).
static void motorsFailsafe() {
  if (motorsRunning && millis() - lastDriveMs > FAILSAFE_MS) motorsDrive(0, 0);
}
