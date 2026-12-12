// hal.cpp - hardware access: pins, registers, libraries.
#include "hal.h"
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <EEPROM.h>
#include <avr/interrupt.h>

// The pin-change interrupt below is written for D4 (PD4 = PCINT20).
static_assert(PIN_BUTTON == 4, "Button interrupt setup assumes D4 (PCINT20)");

static LiquidCrystal_I2C lcd(LCD_I2C_ADDRESS, LCD_COLS, LCD_ROWS);

// ======================================================
//  Button interrupt (ISR) - kept as short as possible
// ======================================================
// Shared between the ISR and the main loop.
// volatile = always read from memory; a 32-bit value is still NOT atomic on an
// 8-bit AVR, so the main loop reads it with interrupts disabled.
static volatile bool     s_edgePending = false;
static volatile uint32_t s_edgeUs      = 0;

ISR(PCINT2_vect) {
  if (!s_edgePending) {       // keep the time of the FIRST edge only
    s_edgeUs = micros();
    s_edgePending = true;
  }
}

// Atomic copy of the shared ISR data
static bool takeEdge(uint32_t &edgeUs) {
  bool pending;
  uint32_t t;
  noInterrupts();
  pending = s_edgePending;
  t = s_edgeUs;
  s_edgePending = false;
  interrupts();
  if (pending) edgeUs = t;
  return pending;
}

// Direct register read: PIND bit 4 is the D4 pin level (0 = pressed, pull-up)
static bool buttonRawDown() {
  return (PIND & _BV(PIND4)) == 0;
}

// ======================================================
//  Init
// ======================================================
void hal_init() {
  Serial.begin(UART_BAUD);

  pinMode(PIN_LED_GREEN, OUTPUT);
  pinMode(PIN_LED_YELLOW, OUTPUT);
  pinMode(PIN_LED_RED, OUTPUT);
  pinMode(PIN_US_TRIG, OUTPUT);
  digitalWrite(PIN_US_TRIG, LOW);
  pinMode(PIN_US_ECHO, INPUT);
  pinMode(PIN_BUTTON, INPUT_PULLUP);

  // Pin-change interrupt on D4:
  //   PCMSK2 bit PCINT20 -> watch pin PD4
  //   PCIFR  bit PCIF2   -> clear an old pending flag (write 1 to clear)
  //   PCICR  bit PCIE2   -> enable the PCINT2 group (pins D0..D7)
  PCMSK2 |= _BV(PCINT20);
  PCIFR  |= _BV(PCIF2);
  PCICR  |= _BV(PCIE2);

  lcd.init();
  lcd.backlight();
}

// ======================================================
//  LEDs
// ======================================================
void hal_ledWrite(uint8_t pin, bool on) {
  digitalWrite(pin, on ? HIGH : LOW);
}

void hal_ledPwm(uint8_t pin, uint8_t duty) {
  analogWrite(pin, duty);
}

// ======================================================
//  Ultrasonic
// ======================================================
int16_t hal_ultrasonicReadCm() {
  digitalWrite(PIN_US_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_US_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_US_TRIG, LOW);

  uint32_t duration = pulseIn(PIN_US_ECHO, HIGH, US_TIMEOUT_US);
  if (duration == 0) return -1;
  return (int16_t)(duration / US_US_PER_CM);
}

// ======================================================
//  Button debounce (runs in the main loop, not in the ISR)
// ======================================================
ButtonEvent hal_buttonPoll(uint32_t nowMs, uint32_t &edgeUs) {
  static bool     stableDown = false;
  static bool     waiting = false;
  static uint32_t lastEdgeMs = 0;
  static uint32_t firstEdgeUs = 0;

  uint32_t t;
  if (takeEdge(t)) {
    if (!waiting) {
      waiting = true;
      firstEdgeUs = t;
    }
    lastEdgeMs = nowMs;           // every bounce restarts the debounce time
  }

  if (waiting && nowMs - lastEdgeMs >= BUTTON_DEBOUNCE_MS) {
    waiting = false;
    bool down = buttonRawDown();
    if (down != stableDown) {
      stableDown = down;
      edgeUs = firstEdgeUs;
      return down ? BTN_PRESSED : BTN_RELEASED;
    }
  }
  return BTN_NONE;
}

// ======================================================
//  LCD
// ======================================================
void hal_lcdPrintLine(uint8_t row, const char *text) {
  char buf[LCD_COLS + 1];
  snprintf(buf, sizeof(buf), "%-16s", text);   // pad / cut to 16 chars
  lcd.setCursor(0, row);
  lcd.print(buf);
}

// ======================================================
//  EEPROM settings
// ======================================================
bool hal_settingsLoad(Settings &s) {
  EEPROM.get(0, s);
  return s.magic == SETTINGS_MAGIC;
}

void hal_settingsSave(const Settings &s) {
  EEPROM.put(0, s);   // put() only writes bytes that changed
}

// ======================================================
//  UART
// ======================================================
int hal_uartReadByte() {
  return Serial.available() > 0 ? Serial.read() : -1;
}

Print &hal_uart() {
  return Serial;
}
