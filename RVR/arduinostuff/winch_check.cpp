// host check for the winch math: c++ -std=c++17 winch_check.cpp -o /tmp/wc && /tmp/wc
#include <cassert>
#include <cstdio>
#include "ClawReceiver/ServoProtocol.h"
using namespace ServoLink;

int main() {
  assert(winchAngle(0, 0, 40) == 90);        // nothing pressed
  assert(winchAngle(30, 20, 40) == 90);      // under deadzone
  assert(winchAngle(1023, 1023, 40) == 90);  // both = stop
  assert(winchAngle(1023, 0, 40) == 180);    // R2 full = up
  assert(winchAngle(0, 1023, 40) == 0);      // L2 full = down
  assert(winchAngle(2000, 0, 40) == 180);    // clamped
  assert(winchAngle(512, 0, 40) == 135);     // half R2
  assert(winchPulseUs(90, 1500, 500, false) == 1500);
  assert(winchPulseUs(180, 1500, 500, false) == 2000);
  assert(winchPulseUs(0, 1500, 500, false) == 1000);
  assert(winchPulseUs(180, 1500, 500, true) == 1000);
  assert(winchPulseUs(90, 1510, 500, false) == 1510);  // trimmed stop
  assert(usDuty(1500) == 4915);
  puts("winch math ok");
}
