#pragma once
#include <Arduino.h>
#include <SPI.h>
#include <LoRa.h>
#include "BoardConfig.h"
#include "ServoProtocol.h"

// Sandeep Mistry "LoRa" library; classic SX1276/78 T3 boards only.
static bool radioReady = false;
static uint32_t lastRadioCheck = 0;

inline bool hardwareConfigured() {
  if (!HARDWARE_CONFIRMED || LORA_FREQUENCY_HZ <= 0) {
    Serial.println("SETUP REQUIRED: confirm board version and frequency in BoardConfig.h.");
    return false;
  }
  return true;
}
inline uint8_t readRadioRegister(uint8_t reg) {
  SPI.beginTransaction(SPISettings(4000000, MSBFIRST, SPI_MODE0));
  digitalWrite(RADIO_CS, LOW);
  SPI.transfer(reg & 0x7f);
  const uint8_t value = SPI.transfer(0);
  digitalWrite(RADIO_CS, HIGH);
  SPI.endTransaction();
  return value;
}
inline void writeRadioRegister(uint8_t reg, uint8_t value) {
  SPI.beginTransaction(SPISettings(4000000, MSBFIRST, SPI_MODE0));
  digitalWrite(RADIO_CS, LOW);
  SPI.transfer(reg | 0x80);
  SPI.transfer(value);
  digitalWrite(RADIO_CS, HIGH);
  SPI.endTransaction();
}
inline bool radioHealthy() {
  // SX127x power-on default is FSK, not LoRa; detect the reset seen previously.
  return radioReady && readRadioRegister(0x42) == 0x12 &&
      (readRadioRegister(0x01) & 0x80) != 0 &&
      readRadioRegister(0x39) == 0x42;
}
inline bool beginRadio() {
  radioReady = false;
  SPI.begin(RADIO_SCK, RADIO_MISO, RADIO_MOSI, RADIO_CS);
  LoRa.setPins(RADIO_CS, RADIO_RESET, RADIO_DIO0);
  LoRa.setSPIFrequency(4000000);
  if (!LoRa.begin(LORA_FREQUENCY_HZ)) return false;
  LoRa.setSpreadingFactor(7);
  LoRa.setSignalBandwidth(125000);
  LoRa.setCodingRate4(5);
  LoRa.setPreambleLength(8);
  LoRa.setSyncWord(0x42);
  LoRa.enableCrc();
  LoRa.setTxPower(10); // short-range initial test, not maximum power
  LoRa.receive();
  radioReady = true;
  return radioHealthy();
}
inline void maintainRadio() {
  if (millis() - lastRadioCheck < 1000UL) return;
  lastRadioCheck = millis();
  if (radioHealthy()) return;
  Serial.println("RADIO FAULT: reinitializing; servo target unchanged.");
  Serial.println(beginRadio() ? "RADIO RECOVERED" : "Radio unavailable; will retry.");
}
inline bool sendPacket(const ServoLink::Packet& packet) {
  if (!radioHealthy()) return false;
  uint8_t bytes[ServoLink::PACKET_SIZE];
  ServoLink::encode(packet, bytes);
  LoRa.idle();
  if (!LoRa.beginPacket()) return false;
  LoRa.write(bytes, sizeof(bytes));
  // LoRa 0.8.0 has no public TX-busy API. Poll SX127x IRQ_FLAGS directly,
  // clearing any previous TX_DONE flag before starting this transmission.
  writeRadioRegister(0x12, 0x08);
  LoRa.endPacket(true); // bounded wait: synchronous endPacket has no timeout
  const uint32_t started = millis();
  while ((readRadioRegister(0x12) & 0x08) == 0) {
    if (millis() - started >= TX_TIMEOUT_MS) {
      radioReady = false;
      return false;
    }
    delay(1);
  }
  writeRadioRegister(0x12, 0x08); // clear TX_DONE (write-one-to-clear)
  if (!radioHealthy()) { radioReady = false; return false; }
  LoRa.receive();
  return true;
}
inline bool receivePacket(ServoLink::Packet& packet) {
  const int size = LoRa.parsePacket();
  if (size == 0) return false;
  uint8_t bytes[ServoLink::PACKET_SIZE];
  size_t used = 0;
  while (LoRa.available()) {
    const int value = LoRa.read();
    if (used < sizeof(bytes)) bytes[used++] = uint8_t(value);
  }
  const bool valid = size == int(sizeof(bytes)) &&
      ServoLink::decode(bytes, used, packet);
  LoRa.receive();
  return valid;
}
inline void printRadioStatus() {
  Serial.print("Radio: "); Serial.println(radioHealthy() ? "READY" : "UNAVAILABLE");
  Serial.print("Frequency Hz: "); Serial.println(LORA_FREQUENCY_HZ);
  Serial.print("Servo pin: GPIO"); Serial.println(SERVO_PIN);
}
