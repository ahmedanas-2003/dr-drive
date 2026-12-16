// =============================================================================
// AMR-LNS ESP32 Sensor & Motor Bridge Firmware
//
// Responsibilities:
//   1. Read wheel encoders (quadrature interrupts), MPU6050 IMU (I2C), and
//      HC-SR04 ultrasonic rangefinder (non-blocking echo interrupt).
//   2. Stream telemetry frames to Raspberry Pi 4 over UART matching
//      firmware/protocol/esp32_frame_v1.md and config/sensor_params.yaml.
//   3. Receive motor commands over the same UART bridge and drive dual
//      H-bridge motors (L298N / TB6612FNG) with a safety command watchdog.
// =============================================================================

#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <string.h>

#include "config.h"
#include "protocol.h"

namespace {

// -----------------------------------------------------------------------------
// 1. Quadrature Wheel Encoders (ISR-safe)
// -----------------------------------------------------------------------------
portMUX_TYPE g_enc_mux = portMUX_INITIALIZER_UNLOCKED;
volatile int32_t g_left_ticks = 0;
volatile int32_t g_right_ticks = 0;

void IRAM_ATTR isrLeftEncoderA() {
    const int a = digitalRead(PIN_ENC_L_A);
    const int b = digitalRead(PIN_ENC_L_B);
    int32_t delta = (a == b) ? 1 : -1;
#if ENC_LEFT_INVERT
    delta = -delta;
#endif
    portENTER_CRITICAL_ISR(&g_enc_mux);
    g_left_ticks += delta;
    portEXIT_CRITICAL_ISR(&g_enc_mux);
}

void IRAM_ATTR isrRightEncoderA() {
    const int a = digitalRead(PIN_ENC_R_A);
    const int b = digitalRead(PIN_ENC_R_B);
    int32_t delta = (a == b) ? 1 : -1;
#if ENC_RIGHT_INVERT
    delta = -delta;
#endif
    portENTER_CRITICAL_ISR(&g_enc_mux);
    g_right_ticks += delta;
    portEXIT_CRITICAL_ISR(&g_enc_mux);
}

void encodersInit() {
    pinMode(PIN_ENC_L_A, INPUT_PULLUP);
    pinMode(PIN_ENC_L_B, INPUT_PULLUP);
    pinMode(PIN_ENC_R_A, INPUT_PULLUP);
    pinMode(PIN_ENC_R_B, INPUT_PULLUP);

    attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_A), isrLeftEncoderA, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_A), isrRightEncoderA, CHANGE);
}

void encodersSnapshot(int32_t &left, int32_t &right) {
    portENTER_CRITICAL(&g_enc_mux);
    left = g_left_ticks;
    right = g_right_ticks;
    portEXIT_CRITICAL(&g_enc_mux);
}

// -----------------------------------------------------------------------------
// 2. MPU6050 IMU (Direct I2C register driver — SI units: m/s^2, rad/s)
// -----------------------------------------------------------------------------
constexpr uint8_t MPU_REG_CONFIG = 0x1A;
constexpr uint8_t MPU_REG_GYRO_CONFIG = 0x1B;
constexpr uint8_t MPU_REG_ACCEL_CONFIG = 0x1C;
constexpr uint8_t MPU_REG_ACCEL_XOUT_H = 0x3B;
constexpr uint8_t MPU_REG_PWR_MGMT_1 = 0x6B;
constexpr uint8_t MPU_REG_WHO_AM_I = 0x75;

// +/-4 g -> 8192 LSB/g; +/-500 deg/s -> 65.5 LSB/(deg/s)
constexpr float ACCEL_LSB_TO_MS2 = 9.80665f / 8192.0f;
constexpr float GYRO_LSB_TO_RADS = (static_cast<float>(DEG_TO_RAD)) / 65.5f;

bool g_imu_ok = false;
uint32_t g_last_imu_init_ms = 0;

bool mpuWriteReg(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(reg);
    Wire.write(val);
    return Wire.endTransmission() == 0;
}

bool mpuInit() {
    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(MPU_REG_WHO_AM_I);
    if (Wire.endTransmission(false) != 0) {
        return false;
    }
    if (Wire.requestFrom(static_cast<uint8_t>(MPU6050_ADDR), static_cast<uint8_t>(1)) != 1) {
        return false;
    }
    const uint8_t who = Wire.read();
    if (who == 0x00 || who == 0xFF) {
        return false;
    }

    // Wake up, enable DLPF (~44 Hz), set +/-500 deg/s gyro and +/-4 g accel.
    if (!mpuWriteReg(MPU_REG_PWR_MGMT_1, 0x00)) return false;
    delay(10);
    if (!mpuWriteReg(MPU_REG_CONFIG, 0x03)) return false;
    if (!mpuWriteReg(MPU_REG_GYRO_CONFIG, 0x08)) return false;
    if (!mpuWriteReg(MPU_REG_ACCEL_CONFIG, 0x08)) return false;
    return true;
}

bool mpuRead(float &ax, float &ay, float &az, float &gx, float &gy, float &gz) {
    if (!g_imu_ok) {
        const uint32_t now_ms = millis();
        if (now_ms - g_last_imu_init_ms >= IMU_REINIT_INTERVAL_MS) {
            g_last_imu_init_ms = now_ms;
            g_imu_ok = mpuInit();
        }
        if (!g_imu_ok) {
            ax = ay = az = 0.0f;
            gx = gy = gz = 0.0f;
            return false;
        }
    }

    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(MPU_REG_ACCEL_XOUT_H);
    if (Wire.endTransmission(false) != 0) {
        g_imu_ok = false;
        ax = ay = az = gx = gy = gz = 0.0f;
        return false;
    }

    constexpr uint8_t kBurstLen = 14;
    if (Wire.requestFrom(static_cast<uint8_t>(MPU6050_ADDR), kBurstLen) != kBurstLen) {
        g_imu_ok = false;
        ax = ay = az = gx = gy = gz = 0.0f;
        return false;
    }

    auto readInt16 = []() -> int16_t {
        const uint8_t hi = Wire.read();
        const uint8_t lo = Wire.read();
        return static_cast<int16_t>((hi << 8) | lo);
    };

    const int16_t raw_ax = readInt16();
    const int16_t raw_ay = readInt16();
    const int16_t raw_az = readInt16();
    (void)readInt16(); // temperature (unused)
    const int16_t raw_gx = readInt16();
    const int16_t raw_gy = readInt16();
    const int16_t raw_gz = readInt16();

    ax = static_cast<float>(raw_ax) * ACCEL_LSB_TO_MS2;
    ay = static_cast<float>(raw_ay) * ACCEL_LSB_TO_MS2;
    az = static_cast<float>(raw_az) * ACCEL_LSB_TO_MS2;
    gx = static_cast<float>(raw_gx) * GYRO_LSB_TO_RADS;
    gy = static_cast<float>(raw_gy) * GYRO_LSB_TO_RADS;
    gz = static_cast<float>(raw_gz) * GYRO_LSB_TO_RADS;
    return true;
}

// -----------------------------------------------------------------------------
// 3. HC-SR04 Ultrasonic Rangefinder (Non-blocking ISR measurement)
// -----------------------------------------------------------------------------
portMUX_TYPE g_us_mux = portMUX_INITIALIZER_UNLOCKED;
volatile uint32_t g_us_echo_start_us = 0;
volatile uint32_t g_us_echo_dur_us = 0;
volatile bool g_us_echo_active = false;
volatile bool g_us_echo_ready = false;

uint32_t g_us_last_trig_ms = 0;
uint32_t g_us_trig_time_us = 0;
bool g_us_waiting_echo = false;
float g_last_distance_m = ULTRASONIC_OOR_M;

void IRAM_ATTR isrUltrasonicEcho() {
    const uint32_t now_us = micros();
    if (digitalRead(PIN_US_ECHO) == HIGH) {
        portENTER_CRITICAL_ISR(&g_us_mux);
        g_us_echo_start_us = now_us;
        g_us_echo_active = true;
        portEXIT_CRITICAL_ISR(&g_us_mux);
    } else {
        portENTER_CRITICAL_ISR(&g_us_mux);
        if (g_us_echo_active) {
            g_us_echo_dur_us = now_us - g_us_echo_start_us;
            g_us_echo_active = false;
            g_us_echo_ready = true;
        }
        portEXIT_CRITICAL_ISR(&g_us_mux);
    }
}

void ultrasonicInit() {
    pinMode(PIN_US_TRIG, OUTPUT);
    digitalWrite(PIN_US_TRIG, LOW);
    pinMode(PIN_US_ECHO, INPUT);
    attachInterrupt(digitalPinToInterrupt(PIN_US_ECHO), isrUltrasonicEcho, CHANGE);
}

void ultrasonicUpdate(uint32_t now_ms) {
    bool ready = false;
    uint32_t dur_us = 0;

    portENTER_CRITICAL(&g_us_mux);
    if (g_us_echo_ready) {
        ready = true;
        dur_us = g_us_echo_dur_us;
        g_us_echo_ready = false;
    }
    portEXIT_CRITICAL(&g_us_mux);

    if (ready) {
        g_us_waiting_echo = false;
        if (dur_us == 0 || dur_us > ULTRASONIC_TIMEOUT_US) {
            g_last_distance_m = ULTRASONIC_OOR_M;
        } else {
            // Speed of sound ~343 m/s -> 0.000343 m/us, round-trip / 2
            const float dist_m = static_cast<float>(dur_us) * 0.0001715f;
            if (dist_m > ULTRASONIC_MAX_RANGE_M) {
                g_last_distance_m = ULTRASONIC_OOR_M;
            } else {
                g_last_distance_m = dist_m;
            }
        }
    } else if (g_us_waiting_echo && (micros() - g_us_trig_time_us > ULTRASONIC_TIMEOUT_US)) {
        g_us_waiting_echo = false;
        g_last_distance_m = ULTRASONIC_OOR_M;
    }

    if (now_ms - g_us_last_trig_ms >= ULTRASONIC_PERIOD_MS) {
        g_us_last_trig_ms = now_ms;
        portENTER_CRITICAL(&g_us_mux);
        g_us_echo_active = false;
        g_us_echo_ready = false;
        portEXIT_CRITICAL(&g_us_mux);

        digitalWrite(PIN_US_TRIG, LOW);
        delayMicroseconds(2);
        digitalWrite(PIN_US_TRIG, HIGH);
        delayMicroseconds(10);
        digitalWrite(PIN_US_TRIG, LOW);

        g_us_trig_time_us = micros();
        g_us_waiting_echo = true;
    }
}

// -----------------------------------------------------------------------------
// 4. Dual H-Bridge Motor Driver (L298N / TB6612FNG)
// -----------------------------------------------------------------------------
bool g_motors_active = false;
uint32_t g_last_cmd_ms = 0;

void pwmSetupPin(uint8_t pin, uint8_t channel) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    (void)channel;
    ledcAttach(pin, MOTOR_PWM_FREQ_HZ, MOTOR_PWM_RES_BITS);
#else
    ledcSetup(channel, MOTOR_PWM_FREQ_HZ, MOTOR_PWM_RES_BITS);
    ledcAttachPin(pin, channel);
#endif
}

void pwmWritePin(uint8_t pin, uint8_t channel, uint32_t duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    (void)channel;
    ledcWrite(pin, duty);
#else
    (void)pin;
    ledcWrite(channel, duty);
#endif
}

void setMotorChannel(uint8_t in1, uint8_t in2, uint8_t pwm_pin, uint8_t pwm_ch,
                     float duty, bool invert, bool brake) {
    if (!isfinite(duty)) {
        duty = 0.0f;
    }
    if (duty > 1.0f) duty = 1.0f;
    if (duty < -1.0f) duty = -1.0f;
    if (invert) duty = -duty;

    if (fabsf(duty) < MOTOR_DUTY_DEADBAND) {
        if (brake) {
            digitalWrite(in1, HIGH);
            digitalWrite(in2, HIGH);
            pwmWritePin(pwm_pin, pwm_ch, MOTOR_PWM_MAX);
        } else {
            digitalWrite(in1, LOW);
            digitalWrite(in2, LOW);
            pwmWritePin(pwm_pin, pwm_ch, 0);
        }
        return;
    }

    const uint32_t pwm_val = static_cast<uint32_t>(fabsf(duty) * static_cast<float>(MOTOR_PWM_MAX));
    if (duty > 0.0f) {
        digitalWrite(in1, HIGH);
        digitalWrite(in2, LOW);
    } else {
        digitalWrite(in1, LOW);
        digitalWrite(in2, HIGH);
    }
    pwmWritePin(pwm_pin, pwm_ch, pwm_val);
}

void stopMotors(bool brake) {
    setMotorChannel(PIN_MOTOR_L_IN1, PIN_MOTOR_L_IN2, PIN_MOTOR_L_PWM,
                    MOTOR_PWM_CH_LEFT, 0.0f, MOTOR_LEFT_INVERT != 0, brake);
    setMotorChannel(PIN_MOTOR_R_IN1, PIN_MOTOR_R_IN2, PIN_MOTOR_R_PWM,
                    MOTOR_PWM_CH_RIGHT, 0.0f, MOTOR_RIGHT_INVERT != 0, brake);
    g_motors_active = false;
}

void applyMotorCommand(const amr_proto::MotorCmdPayload &cmd, uint32_t now_ms) {
    const bool estop = (cmd.flags & amr_proto::CMD_FLAG_ESTOP) != 0;
    const bool brake = (cmd.flags & amr_proto::CMD_FLAG_BRAKE) != 0;

    g_last_cmd_ms = now_ms;
    if (estop) {
        stopMotors(true);
        return;
    }

    setMotorChannel(PIN_MOTOR_L_IN1, PIN_MOTOR_L_IN2, PIN_MOTOR_L_PWM,
                    MOTOR_PWM_CH_LEFT, cmd.left_duty, MOTOR_LEFT_INVERT != 0, brake);
    setMotorChannel(PIN_MOTOR_R_IN1, PIN_MOTOR_R_IN2, PIN_MOTOR_R_PWM,
                    MOTOR_PWM_CH_RIGHT, cmd.right_duty, MOTOR_RIGHT_INVERT != 0, brake);
    g_motors_active = (fabsf(cmd.left_duty) >= MOTOR_DUTY_DEADBAND) ||
                      (fabsf(cmd.right_duty) >= MOTOR_DUTY_DEADBAND);
}

void motorsInit() {
    pinMode(PIN_MOTOR_L_IN1, OUTPUT);
    pinMode(PIN_MOTOR_L_IN2, OUTPUT);
    pinMode(PIN_MOTOR_R_IN1, OUTPUT);
    pinMode(PIN_MOTOR_R_IN2, OUTPUT);

#if PIN_MOTOR_STBY >= 0
    pinMode(PIN_MOTOR_STBY, OUTPUT);
    digitalWrite(PIN_MOTOR_STBY, HIGH);
#endif

    pwmSetupPin(PIN_MOTOR_L_PWM, MOTOR_PWM_CH_LEFT);
    pwmSetupPin(PIN_MOTOR_R_PWM, MOTOR_PWM_CH_RIGHT);
    stopMotors(false);
}

// -----------------------------------------------------------------------------
// 5. UART Motor Command Receiver (Pi 4 -> ESP32)
// -----------------------------------------------------------------------------
#if FRAME_FORMAT_ASCII_CSV
char g_rx_line[64];
size_t g_rx_line_len = 0;

void pollMotorCommands(uint32_t now_ms) {
    while (Serial.available() > 0) {
        const char c = static_cast<char>(Serial.read());
        if (c == '\r') {
            continue;
        }
        if (c == '\n') {
            g_rx_line[g_rx_line_len] = '\0';
            if (strncmp(g_rx_line, "CMD,", 4) == 0) {
                float left = 0.0f;
                float right = 0.0f;
                unsigned int flags = 0;
                const int parsed = sscanf(g_rx_line + 4, "%f,%f,%u", &left, &right, &flags);
                if (parsed >= 2) {
                    amr_proto::MotorCmdPayload cmd{};
                    cmd.left_duty = left;
                    cmd.right_duty = right;
                    cmd.flags = static_cast<uint8_t>(flags & 0xFFu);
                    applyMotorCommand(cmd, now_ms);
                }
            }
            g_rx_line_len = 0;
        } else if (g_rx_line_len < sizeof(g_rx_line) - 1) {
            g_rx_line[g_rx_line_len++] = c;
        } else {
            g_rx_line_len = 0; // overflow: drop malformed line
        }
    }
}
#else
enum class RxState : uint8_t {
    WAIT_HDR0,
    WAIT_HDR1,
    WAIT_VERSION,
    WAIT_LENGTH,
    READ_PAYLOAD,
};

RxState g_rx_state = RxState::WAIT_HDR0;
uint8_t g_rx_payload[sizeof(amr_proto::MotorCmdPayload)];
size_t g_rx_idx = 0;

void pollMotorCommands(uint32_t now_ms) {
    while (Serial.available() > 0) {
        const uint8_t b = static_cast<uint8_t>(Serial.read());
        switch (g_rx_state) {
            case RxState::WAIT_HDR0:
                if (b == amr_proto::CMD_HDR_0) {
                    g_rx_state = RxState::WAIT_HDR1;
                }
                break;

            case RxState::WAIT_HDR1:
                if (b == amr_proto::CMD_HDR_1) {
                    g_rx_state = RxState::WAIT_VERSION;
                } else if (b != amr_proto::CMD_HDR_0) {
                    g_rx_state = RxState::WAIT_HDR0;
                }
                break;

            case RxState::WAIT_VERSION:
                if (b == amr_proto::PROTOCOL_VERSION) {
                    g_rx_state = RxState::WAIT_LENGTH;
                } else {
                    g_rx_state = (b == amr_proto::CMD_HDR_0) ? RxState::WAIT_HDR1 : RxState::WAIT_HDR0;
                }
                break;

            case RxState::WAIT_LENGTH:
                if (b == sizeof(amr_proto::MotorCmdPayload)) {
                    g_rx_idx = 0;
                    g_rx_state = RxState::READ_PAYLOAD;
                } else {
                    g_rx_state = (b == amr_proto::CMD_HDR_0) ? RxState::WAIT_HDR1 : RxState::WAIT_HDR0;
                }
                break;

            case RxState::READ_PAYLOAD:
                g_rx_payload[g_rx_idx++] = b;
                if (g_rx_idx >= sizeof(amr_proto::MotorCmdPayload)) {
                    amr_proto::MotorCmdPayload cmd{};
                    memcpy(&cmd, g_rx_payload, sizeof(cmd));
                    applyMotorCommand(cmd, now_ms);
                    g_rx_state = RxState::WAIT_HDR0;
                }
                break;
        }
    }
}
#endif

// -----------------------------------------------------------------------------
// 6. UART Telemetry Transmitter (ESP32 -> Pi 4)
// -----------------------------------------------------------------------------
uint32_t g_last_telem_ms = 0;

void sendTelemetry(uint32_t now_ms) {
    const uint32_t dt_raw = now_ms - g_last_telem_ms;
    g_last_telem_ms = now_ms;

    float ax = 0.0f, ay = 0.0f, az = 0.0f;
    float gx = 0.0f, gy = 0.0f, gz = 0.0f;
    int32_t left_ticks = 0, right_ticks = 0;

    mpuRead(ax, ay, az, gx, gy, gz);
    encodersSnapshot(left_ticks, right_ticks);

    amr_proto::TelemetryPayload p{};
    p.ax = ax;
    p.ay = ay;
    p.az = az;
    p.gx = gx;
    p.gy = gy;
    p.gz = gz;
    p.distance_m = g_last_distance_m;
    p.left_ticks = left_ticks;
    p.right_ticks = right_ticks;
    p.dt_ms = (dt_raw > 65535UL) ? 65535u : static_cast<uint16_t>(dt_raw);

#if FRAME_FORMAT_ASCII_CSV
    Serial.printf("%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.3f,%ld,%ld,%u\n",
                  p.ax, p.ay, p.az, p.gx, p.gy, p.gz, p.distance_m,
                  static_cast<long>(p.left_ticks), static_cast<long>(p.right_ticks),
                  static_cast<unsigned int>(p.dt_ms));
#else
    amr_proto::TelemetryFrame frame{};
    frame.hdr0 = amr_proto::TELEM_HDR_0;
    frame.hdr1 = amr_proto::TELEM_HDR_1;
    frame.version = amr_proto::PROTOCOL_VERSION;
    frame.payload_len = sizeof(amr_proto::TelemetryPayload);
    frame.payload = p;
    Serial.write(reinterpret_cast<const uint8_t *>(&frame), sizeof(frame));
#endif
}

} // namespace

// =============================================================================
// Arduino Entry Points
// =============================================================================
void setup() {
    Serial.begin(UART_BAUD_RATE);
    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, I2C_CLOCK_HZ);

    motorsInit();
    encodersInit();
    ultrasonicInit();

    g_imu_ok = mpuInit();
    g_last_imu_init_ms = millis();
    g_last_telem_ms = millis();
    g_last_cmd_ms = millis();
}

void loop() {
    const uint32_t now_ms = millis();

    // 1. Poll incoming motor commands from Pi 4
    pollMotorCommands(now_ms);

    // 2. Safety watchdog: stop motors if command stream times out
    if (g_motors_active && (now_ms - g_last_cmd_ms > CMD_TIMEOUT_MS)) {
        stopMotors(false);
    }

    // 3. Non-blocking ultrasonic trigger & echo processing
    ultrasonicUpdate(now_ms);

    // 4. Periodic sensor telemetry transmission
    if (now_ms - g_last_telem_ms >= TELEMETRY_PERIOD_MS) {
        sendTelemetry(now_ms);
    }
}
