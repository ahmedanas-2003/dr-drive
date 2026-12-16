#pragma once

#include <Arduino.h>
#include <stdint.h>

// =============================================================================
// AMR-LNS ESP32 Firmware Configuration & Pin Map
// Keep pin assignments in sync with hardware/electronics/ schematics and
// link/frame parameters in sync with config/sensor_params.yaml.
// =============================================================================

// --- UART Bridge (must match config/sensor_params.yaml -> sensors.esp32_bridge) ---
#define UART_BAUD_RATE          115200
#define FRAME_FORMAT_ASCII_CSV  0       // 0 = binary (default), 1 = ASCII CSV bench debug
#define TELEMETRY_PERIOD_MS     20      // 50 Hz telemetry loop (dt_ms ~ 20 ms)
#define CMD_TIMEOUT_MS          500     // Safety watchdog: stop motors if no cmd for 500 ms

// --- I2C / MPU6050 IMU ---
#define PIN_I2C_SDA             21
#define PIN_I2C_SCL             22
#define I2C_CLOCK_HZ            400000
#define MPU6050_ADDR            0x68    // 0x68 (AD0=GND) or 0x69 (AD0=VCC)
#define IMU_REINIT_INTERVAL_MS  2000

// --- Ultrasonic Range Sensor (HC-SR04) ---
// NOTE: HC-SR04 ECHO outputs 5V! Use a voltage divider (e.g. 1k / 2k) to 3.3V for ESP32.
#define PIN_US_TRIG             4
#define PIN_US_ECHO             34      // Input-only GPIO (safe with external divider)
#define ULTRASONIC_PERIOD_MS    60      // ~16.7 Hz trigger rate (avoids echo overlap)
#define ULTRASONIC_TIMEOUT_US   25000UL // ~4.29 m max echo wait
#define ULTRASONIC_MIN_RANGE_M  0.02f   // Matches config/sensor_params.yaml
#define ULTRASONIC_MAX_RANGE_M  4.00f   // Matches config/sensor_params.yaml
#define ULTRASONIC_OOR_M        5.00f   // Value > max_range -> ROS2 range_driver maps to +inf

// --- Quadrature Wheel Encoders ---
// Use GPIOs with internal pull-ups (non-strapping pins).
#define PIN_ENC_L_A             18
#define PIN_ENC_L_B             19
#define PIN_ENC_R_A             32
#define PIN_ENC_R_B             23
#define ENC_LEFT_INVERT         0       // Set to 1 if forward rotation decrements ticks
#define ENC_RIGHT_INVERT        0       // Set to 1 if forward rotation decrements ticks

// --- Dual H-Bridge Motor Driver (L298N / TB6612FNG: IN1, IN2, PWM per motor) ---
#define PIN_MOTOR_L_IN1         26
#define PIN_MOTOR_L_IN2         27
#define PIN_MOTOR_L_PWM         25

#define PIN_MOTOR_R_IN1         14
#define PIN_MOTOR_R_IN2         13
#define PIN_MOTOR_R_PWM         33

// Optional standby pin for TB6612FNG (set to -1 if using L298N)
#define PIN_MOTOR_STBY          -1

#define MOTOR_LEFT_INVERT       0       // Set to 1 to reverse left motor direction
#define MOTOR_RIGHT_INVERT      0       // Set to 1 to reverse right motor direction
#define MOTOR_PWM_FREQ_HZ       20000   // 20 kHz (above audible range)
#define MOTOR_PWM_RES_BITS      10      // 10-bit resolution (0..1023)
#define MOTOR_PWM_MAX           ((1 << MOTOR_PWM_RES_BITS) - 1)
#define MOTOR_PWM_CH_LEFT       0       // Used on ESP32 Arduino Core 2.x
#define MOTOR_PWM_CH_RIGHT      1       // Used on ESP32 Arduino Core 2.x
#define MOTOR_DUTY_DEADBAND     0.01f   // Duties with |duty| < deadband -> stop
