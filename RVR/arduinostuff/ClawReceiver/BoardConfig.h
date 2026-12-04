#pragma once
#include <stdint.h>

// User identified LoRa32 revision "6.1", interpreted as T3 V1.6.1,
// with 868/915MHz modules. Use matching 915MHz antennas on both boards.
constexpr bool HARDWARE_CONFIRMED = true;
constexpr long LORA_FREQUENCY_HZ = 915000000;
// Classic ESP32 T3 V1.6.1, SX1276 (not T3-S3).
constexpr int RADIO_SCK = 5;
constexpr int RADIO_MISO = 19;
constexpr int RADIO_MOSI = 27;
constexpr int RADIO_CS = 18;
constexpr int RADIO_RESET = 23; // T3 V1.3 uses 14 instead
constexpr int RADIO_DIO0 = 26;
constexpr int SERVO_PIN = 4; // GPIO4, NOT the fourth header position or RX/GPIO3
constexpr uint8_t REST_ANGLE = 0;
constexpr uint8_t FINAL_ANGLE = 70;
constexpr uint32_t SERIAL_BAUD = 115200;
constexpr uint32_t ACK_TIMEOUT_MS = 700;
constexpr uint32_t TX_TIMEOUT_MS = 1500;
constexpr uint8_t MAX_ATTEMPTS = 3;
// Conservative pulse range; calibrate for your particular positional servo.
constexpr uint16_t SERVO_MIN_US = 1000;
constexpr uint16_t SERVO_MAX_US = 2000;
static_assert(REST_ANGLE <= 180 && FINAL_ANGLE <= 180, "Angle must be 0..180");
