// config.h - hardware pins and system constants (one place to change settings)
#pragma once
#include <Arduino.h>

// ---------------- Pins ----------------
constexpr uint8_t PIN_LED_GREEN  = 5;   // GPIO
constexpr uint8_t PIN_LED_YELLOW = 6;   // GPIO
constexpr uint8_t PIN_LED_RED    = 3;   // PWM (Timer2) - "breathing" when full
constexpr uint8_t PIN_BUTTON     = 4;   // GPIO + pin-change interrupt (PCINT20)
constexpr uint8_t PIN_US_TRIG    = 9;   // ultrasonic trigger
constexpr uint8_t PIN_US_ECHO    = 10;  // ultrasonic echo

// ---------------- LCD (I2C) ----------------
constexpr uint8_t LCD_I2C_ADDRESS = 0x27; // try 0x3F if the screen stays empty
constexpr uint8_t LCD_COLS = 16;
constexpr uint8_t LCD_ROWS = 2;

// ---------------- UART ----------------
constexpr uint32_t UART_BAUD       = 9600;
constexpr uint8_t  CMD_BUFFER_SIZE = 32;   // max command length incl. '\0'

// ---------------- Timing (ms) ----------------
constexpr uint16_t SENSOR_PERIOD_MS   = 100;   // sensor sample: 10 times per second
constexpr uint16_t DISPLAY_PERIOD_MS  = 500;   // LCD refresh: twice per second
constexpr uint16_t REPORT_PERIOD_MS   = 1000;  // UART status: once per second
constexpr uint16_t STABLE_TIME_MS     = 1500;  // distance must stay the same this long to count
constexpr uint16_t CAL_DURATION_MS    = 1000;  // calibration collects samples this long
constexpr uint16_t BUTTON_DEBOUNCE_MS = 30;
constexpr uint16_t LONG_PRESS_MS      = 2000;  // hold for calibration
constexpr uint16_t DETAILS_SHOW_MS    = 3000;  // details page after a short press
constexpr uint16_t MESSAGE_SHOW_MS    = 2000;
constexpr uint16_t FAULT_BLINK_MS     = 300;
constexpr uint16_t BREATH_PERIOD_MS   = 2000;  // red LED fade in + out when full
constexpr uint32_t BUTTON_TARGET_US   = 100000UL; // response target: 100 ms

// ---------------- Ultrasonic ----------------
constexpr uint32_t US_TIMEOUT_US      = 12000UL; // ~2 m max -> pulseIn blocks at most 12 ms
constexpr uint8_t  US_US_PER_CM       = 58;
constexpr int16_t  MIN_VALID_CM       = 2;
constexpr int16_t  MAX_VALID_CM       = 200;
constexpr uint8_t  MEDIAN_SIZE        = 5;       // ring buffer of last valid samples
constexpr uint8_t  MIN_SAMPLES        = 3;
constexpr int16_t  STABLE_TOLERANCE_CM = 2;
constexpr uint8_t  SENSOR_FAIL_LIMIT  = 5;  // 5 bad samples in a row (0.5 s) -> FAULT
constexpr uint8_t  SENSOR_RECOVER_COUNT = 3; // 3 good samples in a row -> recover

// ---------------- Bin & thresholds ----------------
constexpr int16_t DEFAULT_BIN_HEIGHT_CM = 40;
constexpr int16_t MIN_BIN_HEIGHT_CM     = 5;
constexpr int16_t MAX_BIN_HEIGHT_CM     = 150;
constexpr uint8_t DEFAULT_YELLOW_PCT    = 50;
constexpr uint8_t DEFAULT_RED_PCT       = 80;
constexpr uint8_t MIN_YELLOW_PCT        = 10;
constexpr uint8_t MAX_RED_PCT           = 100;
constexpr uint8_t MIN_THRESHOLD_GAP     = 10;  // red must be at least 10% above yellow
constexpr uint8_t HYSTERESIS_PCT        = 3;   // avoid flicker around a threshold

// ---------------- EEPROM ----------------
constexpr uint8_t SETTINGS_MAGIC = 0xB2;
