// hal.h - Hardware Abstraction Layer.
// The application logic (SmartBin.ino) talks to the hardware only through
// these functions, so it does not need to know pins, registers or libraries.
#pragma once
#include <Arduino.h>
#include "config.h"

// ---- general ----
void hal_init();

// ---- LEDs ----
void hal_ledWrite(uint8_t pin, bool on);     // GPIO on/off
void hal_ledPwm(uint8_t pin, uint8_t duty);  // PWM 0..255 (PWM pins only)

// ---- ultrasonic sensor ----
// Returns distance in cm, or -1 if there was no echo (timeout).
int16_t hal_ultrasonicReadCm();

// ---- button (interrupt driven, debounced) ----
enum ButtonEvent : uint8_t { BTN_NONE, BTN_PRESSED, BTN_RELEASED };
// Call often from loop(). Returns an event after debounce.
// edgeUs = micros() timestamp of the first edge (taken inside the ISR),
// used to measure response time.
ButtonEvent hal_buttonPoll(uint32_t nowMs, uint32_t &edgeUs);

// ---- LCD ----
void hal_lcdPrintLine(uint8_t row, const char *text);

// ---- settings in EEPROM ----
struct Settings {
  uint8_t magic;
  int16_t binHeightCm;
  uint8_t yellowPct;
  uint8_t redPct;
};
bool hal_settingsLoad(Settings &s);   // false if EEPROM has no valid data
void hal_settingsSave(const Settings &s);

// ---- UART ----
int   hal_uartReadByte();             // -1 if nothing received
Print &hal_uart();                    // for printing reports
