#pragma once
#include <stddef.h>
#include <stdint.h>

namespace ServoLink {
constexpr size_t PACKET_SIZE = 14;
constexpr uint8_t COMMAND = 1;
constexpr uint8_t ACK = 2;
struct Packet {
  uint8_t type;
  uint8_t angle;
  uint32_t session;
  uint32_t sequence;
};
inline void put32(uint8_t* out, uint32_t n) {
  for (unsigned i = 0; i < 4; ++i) out[i] = uint8_t(n >> (8 * i));
}
inline uint32_t get32(const uint8_t* in) {
  uint32_t n = 0;
  for (unsigned i = 0; i < 4; ++i) n |= uint32_t(in[i]) << (8 * i);
  return n;
}
inline void encode(const Packet& p, uint8_t* out) {
  out[0] = 'S'; out[1] = 'R'; out[2] = 'V'; out[3] = 1;
  out[4] = p.type; out[5] = p.angle;
  put32(out + 6, p.session);
  put32(out + 10, p.sequence);
}
inline bool decode(const uint8_t* in, size_t size, Packet& p) {
  if (size != PACKET_SIZE || in[0] != 'S' || in[1] != 'R' ||
      in[2] != 'V' || in[3] != 1 ||
      (in[4] != COMMAND && in[4] != ACK) || in[5] > 180) return false;
  p = {in[4], in[5], get32(in + 6), get32(in + 10)};
  return true;
}
inline bool matches(const Packet& ack, const Packet& command) {
  return ack.type == ACK && ack.angle == command.angle &&
      ack.session == command.session && ack.sequence == command.sequence;
}
// Duplicate commands are acknowledged again without issuing another servo write.
// Ignore older commands within the active transmitter session.
inline bool stale(const Packet& incoming, const Packet& previous) {
  return incoming.session == previous.session &&
      incoming.sequence < previous.sequence;
}
inline uint32_t usDuty(uint32_t pulseUs) {
  return (pulseUs * 65535UL + 10000) / 20000; // 50Hz, 16-bit LEDC
}
inline uint32_t servoDuty(uint8_t angle, uint16_t minUs, uint16_t maxUs) {
  return usDuty(minUs + (uint32_t(angle) * (maxUs - minUs) + 90) / 180);
}

// Winch speed rides in the packet's angle byte: 0 = full down, 90 = stop, 180 = full up.
// R2 (up) and L2 (down) are 0..1023. Both or neither pressed = stop.
constexpr uint8_t WINCH_STOP = 90;
inline uint8_t winchAngle(int up, int down, int deadzone) {
  up = up < deadzone ? 0 : (up > 1023 ? 1023 : up);
  down = down < deadzone ? 0 : (down > 1023 ? 1023 : down);
  if ((up > 0) == (down > 0)) return WINCH_STOP;
  return up ? WINCH_STOP + up * 90 / 1023 : WINCH_STOP - down * 90 / 1023;
}
inline uint16_t winchPulseUs(uint8_t angle, uint16_t stopUs, uint16_t spanUs, bool reverse) {
  int speed = int(angle) - WINCH_STOP;   // -90..90
  if (reverse) speed = -speed;
  return uint16_t(int(stopUs) + speed * int(spanUs) / 90);
}
}
