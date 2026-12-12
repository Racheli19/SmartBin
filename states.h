// states.h - system states (in a header so the Arduino IDE sees the type
// before the function prototypes it generates for SmartBin.ino)
#pragma once
#include <Arduino.h>

enum SystemState : uint8_t {
  STATE_OK,           // green  - has room
  STATE_ALMOST_FULL,  // yellow - almost full
  STATE_FULL,         // red (PWM breathing) - full
  STATE_CALIBRATING,  // measuring the empty bin height
  STATE_FAULT         // sensor gives no valid reading
};
