/*
  Smart Bin - Fill Level Monitoring
  =================================
  Application logic only. All hardware access goes through hal.h.

  Inputs : ultrasonic sensor (fill level), button (interrupt), UART commands
  Outputs: 3 LEDs (green / yellow / red with PWM), LCD 16x2 over I2C, UART reports

  States : OK -> ALMOST_FULL -> FULL      (by fill level, with hysteresis)
           CALIBRATING                    (long press or "CAL" command)
           FAULT                          (sensor gives no valid reading)

  Button : short press -> details page for 3 s
           long press (2 s) -> calibration (bin must be EMPTY)

  UART commands (9600 baud, end with newline):
    HELP | STATUS | CAL | REPORT ON|OFF | FAULT ON|OFF
    SET YELLOW <10-90> | SET RED <20-100>
*/

#include "config.h"
#include "hal.h"
#include "states.h"

// ======================================================
//  States
// ======================================================
static const char *stateName(SystemState s) {
  switch (s) {
    case STATE_OK:          return "OK";
    case STATE_ALMOST_FULL: return "ALMOST_FULL";
    case STATE_FULL:        return "FULL";
    case STATE_CALIBRATING: return "CALIBRATING";
    case STATE_FAULT:       return "FAULT";
  }
  return "?";
}

// ======================================================
//  Flags - one byte, one bit per option (bit operations)
// ======================================================
constexpr uint8_t FLAG_REPORT_ON    = 0;  // periodic UART report enabled
constexpr uint8_t FLAG_FAULT_INJECT = 1;  // simulated sensor fault (for testing)
constexpr uint8_t FLAG_FORCE_LCD    = 2;  // redraw LCD now

static uint8_t g_flags = (1u << FLAG_REPORT_ON);

static inline void flagSet(uint8_t bit)   { g_flags |= (uint8_t)(1u << bit); }
static inline void flagClear(uint8_t bit) { g_flags &= (uint8_t)~(1u << bit); }
static inline bool flagTest(uint8_t bit)  { return (g_flags & (1u << bit)) != 0; }

// ======================================================
//  Global data (all static - no malloc / heap)
// ======================================================
static Settings    g_settings;
static SystemState g_state = STATE_OK;

// sensor ring buffer (fixed size)
static int16_t g_samples[MEDIAN_SIZE];
static uint8_t g_sampleCount = 0;
static uint8_t g_sampleIndex = 0;
static uint8_t g_failStreak = 0;
static uint8_t g_okStreak = 0;

static int16_t  g_stableCm = -1;
static int16_t  g_candidateCm = -1;
static uint32_t g_candidateSinceMs = 0;
static uint8_t  g_fillPct = 0;

static uint32_t g_calStartMs = 0;

// timers
static uint32_t g_lastSensorMs = 0;
static uint32_t g_lastDisplayMs = 0;
static uint32_t g_lastReportMs = 0;
static uint32_t g_detailsUntilMs = 0;
static uint32_t g_messageUntilMs = 0;
static char     g_msg1[LCD_COLS + 1] = "";
static char     g_msg2[LCD_COLS + 1] = "";

// button
static bool     g_btnDown = false;
static bool     g_longHandled = false;
static uint32_t g_btnDownSinceMs = 0;

// UART command buffer (fixed size, overflow is detected)
static char    g_cmdBuf[CMD_BUFFER_SIZE];
static uint8_t g_cmdLen = 0;
static bool    g_cmdOverflow = false;

// ======================================================
//  Helpers
// ======================================================
static void showMessage(const char *l1, const char *l2, uint32_t now) {
  snprintf(g_msg1, sizeof(g_msg1), "%s", l1);
  snprintf(g_msg2, sizeof(g_msg2), "%s", l2);
  g_messageUntilMs = now + MESSAGE_SHOW_MS;
  flagSet(FLAG_FORCE_LCD);
}

static void changeState(SystemState next) {
  if (next == g_state) return;
  Print &out = hal_uart();
  out.print(F("EVENT state "));
  out.print(stateName(g_state));
  out.print(F(" -> "));
  out.println(stateName(next));
  g_state = next;
  flagSet(FLAG_FORCE_LCD);
}

static void loadSettings() {
  bool ok = hal_settingsLoad(g_settings);
  // Validate what we read - EEPROM may hold old or random data
  if (!ok ||
      g_settings.binHeightCm < MIN_BIN_HEIGHT_CM || g_settings.binHeightCm > MAX_BIN_HEIGHT_CM ||
      g_settings.yellowPct < MIN_YELLOW_PCT ||
      g_settings.redPct > MAX_RED_PCT ||
      g_settings.redPct < g_settings.yellowPct + MIN_THRESHOLD_GAP) {
    g_settings.magic = SETTINGS_MAGIC;
    g_settings.binHeightCm = DEFAULT_BIN_HEIGHT_CM;
    g_settings.yellowPct = DEFAULT_YELLOW_PCT;
    g_settings.redPct = DEFAULT_RED_PCT;
    hal_uart().println(F("INFO settings: defaults"));
  }
}

// ======================================================
//  Sensor: sampling, ring buffer, median, stability
// ======================================================
static void addSample(int16_t cm) {
  g_samples[g_sampleIndex] = cm;
  g_sampleIndex = (uint8_t)((g_sampleIndex + 1) % MEDIAN_SIZE);
  if (g_sampleCount < MEDIAN_SIZE) g_sampleCount++;
}

static int16_t medianCm() {
  int16_t tmp[MEDIAN_SIZE];
  for (uint8_t i = 0; i < g_sampleCount; i++) tmp[i] = g_samples[i];
  // insertion sort - small array, no heap
  for (uint8_t i = 1; i < g_sampleCount; i++) {
    int16_t v = tmp[i];
    int8_t j = (int8_t)i - 1;
    while (j >= 0 && tmp[j] > v) {
      tmp[j + 1] = tmp[j];
      j--;
    }
    tmp[j + 1] = v;
  }
  return tmp[g_sampleCount / 2];
}

static void sampleSensor() {
  int16_t cm = flagTest(FLAG_FAULT_INJECT) ? -1 : hal_ultrasonicReadCm();
  bool valid = (cm >= MIN_VALID_CM && cm <= MAX_VALID_CM);   // input check

  if (!valid) {
    if (g_failStreak < 255) g_failStreak++;
    g_okStreak = 0;
    return;
  }
  g_failStreak = 0;
  if (g_okStreak < 255) g_okStreak++;
  addSample(cm);
}

static void updateFill(uint32_t now) {
  if (g_sampleCount < MIN_SAMPLES) return;
  int16_t m = medianCm();

  // accept only a distance that stays about the same for STABLE_TIME_MS
  if (g_candidateCm < 0 || abs(m - g_candidateCm) > STABLE_TOLERANCE_CM) {
    g_candidateCm = m;
    g_candidateSinceMs = now;
  }
  if (g_stableCm >= 0 && now - g_candidateSinceMs < STABLE_TIME_MS) return;

  g_stableCm = g_candidateCm;
  int16_t h = g_settings.binHeightCm;
  int32_t pct = (int32_t)(h - g_stableCm) * 100L / h;
  g_fillPct = (uint8_t)constrain(pct, 0L, 100L);
}

// Level with hysteresis: leaving a level needs HYSTERESIS_PCT below its threshold
static SystemState levelFromFill(uint8_t pct, SystemState current) {
  uint8_t y = g_settings.yellowPct;
  uint8_t r = g_settings.redPct;
  switch (current) {
    case STATE_FULL:
      if (pct + HYSTERESIS_PCT >= r) return STATE_FULL;
      return (pct >= y) ? STATE_ALMOST_FULL : STATE_OK;
    case STATE_ALMOST_FULL:
      if (pct >= r) return STATE_FULL;
      if (pct + HYSTERESIS_PCT < y) return STATE_OK;
      return STATE_ALMOST_FULL;
    default:
      if (pct >= r) return STATE_FULL;
      if (pct >= y) return STATE_ALMOST_FULL;
      return STATE_OK;
  }
}

// ======================================================
//  Calibration
// ======================================================
static void startCalibration(uint32_t now) {
  if (g_state == STATE_FAULT) {
    hal_uart().println(F("ERR cannot calibrate: sensor fault"));
    return;
  }
  g_sampleCount = 0;            // collect fresh samples
  g_sampleIndex = 0;
  g_calStartMs = now;
  changeState(STATE_CALIBRATING);
}

static void finishCalibration(uint32_t now) {
  if (g_sampleCount < MIN_SAMPLES) {
    hal_uart().println(F("ERR calibration: not enough samples"));
    showMessage("Calibration", "failed - retry", now);
    changeState(levelFromFill(g_fillPct, STATE_OK));
    return;
  }
  int16_t h = medianCm();
  if (h < MIN_BIN_HEIGHT_CM || h > MAX_BIN_HEIGHT_CM) {
    hal_uart().print(F("ERR calibration: height out of range "));
    hal_uart().println(h);
    showMessage("Calibration", "failed - retry", now);
    changeState(levelFromFill(g_fillPct, STATE_OK));
    return;
  }

  g_settings.binHeightCm = h;
  hal_settingsSave(g_settings);
  g_stableCm = h;
  g_candidateCm = h;
  g_candidateSinceMs = now;
  g_fillPct = 0;

  hal_uart().print(F("OK calibrated height="));
  hal_uart().println(h);
  char line2[LCD_COLS + 1];
  snprintf(line2, sizeof(line2), "Height: %d cm", h);
  showMessage("Calibrated!", line2, now);
  changeState(STATE_OK);
}

// ======================================================
//  State machine
// ======================================================
static void runStateMachine(uint32_t now) {
  bool sensorFailed = g_failStreak >= SENSOR_FAIL_LIMIT;

  switch (g_state) {
    case STATE_CALIBRATING:
      if (sensorFailed) {
        hal_uart().println(F("ERR calibration aborted: sensor fault"));
        changeState(STATE_FAULT);
      } else if (now - g_calStartMs >= CAL_DURATION_MS) {
        finishCalibration(now);
      }
      break;

    case STATE_FAULT:
      // Recovery: several good readings in a row and no simulated fault
      if (!flagTest(FLAG_FAULT_INJECT) && g_okStreak >= SENSOR_RECOVER_COUNT) {
        hal_uart().println(F("EVENT sensor recovered"));
        changeState(levelFromFill(g_fillPct, STATE_OK));
      }
      break;

    default:  // OK / ALMOST_FULL / FULL
      if (sensorFailed) {
        hal_uart().println(F("EVENT sensor fault: no valid echo"));
        changeState(STATE_FAULT);
      } else {
        changeState(levelFromFill(g_fillPct, g_state));
      }
      break;
  }
}

// ======================================================
//  Outputs
// ======================================================
static void updateLeds(uint32_t now) {
  bool g = false, y = false;
  uint8_t redDuty = 0;

  switch (g_state) {
    case STATE_OK:
      g = true;
      break;
    case STATE_ALMOST_FULL:
      y = true;
      break;
    case STATE_FULL: {
      // PWM "breathing": fade in and out every BREATH_PERIOD_MS
      uint16_t half = BREATH_PERIOD_MS / 2;
      uint16_t phase = now % BREATH_PERIOD_MS;
      uint16_t ramp = (phase < half) ? phase : (BREATH_PERIOD_MS - phase);
      redDuty = (uint8_t)((uint32_t)ramp * 255UL / half);
      break;
    }
    case STATE_CALIBRATING:
      g = ((now / 100) % 2) == 0;          // fast green blink
      break;
    case STATE_FAULT: {
      bool phase = ((now / FAULT_BLINK_MS) % 2) == 0;  // yellow / red alternate
      y = phase;
      redDuty = phase ? 0 : 255;
      break;
    }
  }
  hal_ledWrite(PIN_LED_GREEN, g);
  hal_ledWrite(PIN_LED_YELLOW, y);
  hal_ledPwm(PIN_LED_RED, redDuty);
}

static void updateDisplay(uint32_t now) {
  // Only rewrite a line when its text changed (saves I2C traffic and time)
  static char shown[LCD_ROWS][LCD_COLS + 1] = {"", ""};
  char l1[LCD_COLS + 1];
  char l2[LCD_COLS + 1];

  if (now < g_messageUntilMs) {
    snprintf(l1, sizeof(l1), "%s", g_msg1);
    snprintf(l2, sizeof(l2), "%s", g_msg2);
  } else if (g_state == STATE_CALIBRATING) {
    snprintf(l1, sizeof(l1), "Calibrating...");
    snprintf(l2, sizeof(l2), "Keep bin empty");
  } else if (g_state == STATE_FAULT) {
    snprintf(l1, sizeof(l1), "SENSOR ERROR");
    snprintf(l2, sizeof(l2), "Check wiring");
  } else if (now < g_detailsUntilMs) {
    if (g_stableCm < 0) snprintf(l1, sizeof(l1), "Dist:-- H:%dcm", g_settings.binHeightCm);
    else snprintf(l1, sizeof(l1), "Dist:%d H:%dcm", g_stableCm, g_settings.binHeightCm);
    snprintf(l2, sizeof(l2), "Y:%u%% R:%u%%", g_settings.yellowPct, g_settings.redPct);
  } else {
    snprintf(l1, sizeof(l1), "Fill: %u%%", g_fillPct);
    if (g_state == STATE_FULL)             snprintf(l2, sizeof(l2), "FULL! Empty me");
    else if (g_state == STATE_ALMOST_FULL) snprintf(l2, sizeof(l2), "Almost full");
    else                                   snprintf(l2, sizeof(l2), "OK - has room");
  }

  if (strcmp(l1, shown[0]) != 0) {
    hal_lcdPrintLine(0, l1);
    strcpy(shown[0], l1);
  }
  if (strcmp(l2, shown[1]) != 0) {
    hal_lcdPrintLine(1, l2);
    strcpy(shown[1], l2);
  }
}

static void sendReport() {
  Print &out = hal_uart();
  out.print(F("STATUS state="));
  out.print(stateName(g_state));
  out.print(F(" fill="));
  out.print(g_fillPct);
  out.print(F("% dist="));
  if (g_stableCm < 0) out.print(F("--"));
  else out.print(g_stableCm);
  out.print(F("cm height="));
  out.print(g_settings.binHeightCm);
  out.print(F("cm yellow="));
  out.print(g_settings.yellowPct);
  out.print(F("% red="));
  out.print(g_settings.redPct);
  out.println('%');
}

// ======================================================
//  Button
// ======================================================
static void handleButton(uint32_t now) {
  uint32_t edgeUs = 0;
  ButtonEvent ev = hal_buttonPoll(now, edgeUs);

  if (ev == BTN_PRESSED) {
    g_btnDown = true;
    g_longHandled = false;
    g_btnDownSinceMs = now;
  } else if (ev == BTN_RELEASED) {
    g_btnDown = false;
    if (!g_longHandled) {
      // Short press: show details. Measure time from the button edge (ISR)
      // until the LCD shows the new page.
      g_detailsUntilMs = now + DETAILS_SHOW_MS;
      updateDisplay(now);
      uint32_t latencyUs = micros() - edgeUs;
      Print &out = hal_uart();
      out.print(F("EVENT button short, response_us="));
      out.print(latencyUs);
      out.println(latencyUs <= BUTTON_TARGET_US ? F(" (target met)") : F(" (TARGET MISSED)"));
    }
  }

  if (g_btnDown && !g_longHandled && now - g_btnDownSinceMs >= LONG_PRESS_MS) {
    g_longHandled = true;
    hal_uart().println(F("EVENT button long -> calibration"));
    startCalibration(now);
  }
}

// ======================================================
//  UART commands
// ======================================================
static bool parseNumber(const char *s, long &out) {
  if (s == nullptr) return false;
  char *end;
  out = strtol(s, &end, 10);
  return end != s && *end == '\0';
}

static void printHelp() {
  Print &out = hal_uart();
  out.println(F("Commands: HELP | STATUS | CAL | REPORT ON|OFF | FAULT ON|OFF"));
  out.println(F("          SET YELLOW <10-90> | SET RED <20-100>"));
}

static void handleSet(const char *what, const char *value) {
  long v;
  if (!parseNumber(value, v)) {
    hal_uart().println(F("ERR value must be a number"));
    return;
  }
  uint8_t newYellow = g_settings.yellowPct;
  uint8_t newRed = g_settings.redPct;

  if (strcmp(what, "YELLOW") == 0) {
    if (v < MIN_YELLOW_PCT || v > MAX_RED_PCT - MIN_THRESHOLD_GAP) {
      hal_uart().println(F("ERR YELLOW out of range (10-90)"));
      return;
    }
    newYellow = (uint8_t)v;
  } else if (strcmp(what, "RED") == 0) {
    if (v < MIN_YELLOW_PCT + MIN_THRESHOLD_GAP || v > MAX_RED_PCT) {
      hal_uart().println(F("ERR RED out of range (20-100)"));
      return;
    }
    newRed = (uint8_t)v;
  } else {
    hal_uart().println(F("ERR use SET YELLOW <n> or SET RED <n>"));
    return;
  }

  if (newRed < newYellow + MIN_THRESHOLD_GAP) {
    hal_uart().println(F("ERR RED must be at least 10 above YELLOW"));
    return;
  }
  g_settings.yellowPct = newYellow;
  g_settings.redPct = newRed;
  hal_settingsSave(g_settings);
  hal_uart().println(F("OK thresholds saved"));
  sendReport();
}

static void handleOnOff(const char *arg, uint8_t flagBit, const __FlashStringHelper *name) {
  Print &out = hal_uart();
  if (arg != nullptr && strcmp(arg, "ON") == 0) {
    flagSet(flagBit);
  } else if (arg != nullptr && strcmp(arg, "OFF") == 0) {
    flagClear(flagBit);
  } else {
    out.println(F("ERR use ON or OFF"));
    return;
  }
  out.print(F("OK "));
  out.print(name);
  out.print(' ');
  out.println(arg);
}

static void processCommand(char *line, uint32_t now) {
  char *cmd = strtok(line, " ");
  char *a1 = strtok(nullptr, " ");
  char *a2 = strtok(nullptr, " ");
  char *extra = strtok(nullptr, " ");

  if (cmd == nullptr) return;                 // empty line
  if (extra != nullptr) {
    hal_uart().println(F("ERR too many arguments"));
    return;
  }

  if (strcmp(cmd, "HELP") == 0)        printHelp();
  else if (strcmp(cmd, "STATUS") == 0) sendReport();
  else if (strcmp(cmd, "CAL") == 0)    startCalibration(now);
  else if (strcmp(cmd, "REPORT") == 0) handleOnOff(a1, FLAG_REPORT_ON, F("REPORT"));
  else if (strcmp(cmd, "FAULT") == 0)  handleOnOff(a1, FLAG_FAULT_INJECT, F("FAULT"));
  else if (strcmp(cmd, "SET") == 0) {
    if (a1 == nullptr) hal_uart().println(F("ERR use SET YELLOW <n> or SET RED <n>"));
    else handleSet(a1, a2);
  } else {
    hal_uart().print(F("ERR unknown command: "));
    hal_uart().println(cmd);
  }
}

static void pollUart(uint32_t now) {
  int c;
  while ((c = hal_uartReadByte()) >= 0) {
    if (c == '\r') continue;
    if (c == '\n') {
      if (g_cmdOverflow) {
        hal_uart().println(F("ERR line too long"));
      } else {
        g_cmdBuf[g_cmdLen] = '\0';
        processCommand(g_cmdBuf, now);
      }
      g_cmdLen = 0;
      g_cmdOverflow = false;
    } else if (g_cmdLen < CMD_BUFFER_SIZE - 1) {
      g_cmdBuf[g_cmdLen++] = (char)toupper(c);   // commands are not case sensitive
    } else {
      g_cmdOverflow = true;                       // never write past the buffer
    }
  }
}

// ======================================================
//  Setup & loop
// ======================================================
void setup() {
  hal_init();
  loadSettings();
  hal_lcdPrintLine(0, "Smart Bin");
  hal_lcdPrintLine(1, "Starting...");
  hal_uart().println(F("INFO Smart Bin started. Type HELP"));
  sendReport();
}

void loop() {
  uint32_t now = millis();

  handleButton(now);
  pollUart(now);

  if (now - g_lastSensorMs >= SENSOR_PERIOD_MS) {     // 10 Hz
    g_lastSensorMs = now;
    sampleSensor();
    updateFill(now);
  }

  runStateMachine(now);
  updateLeds(now);

  if (flagTest(FLAG_FORCE_LCD) || now - g_lastDisplayMs >= DISPLAY_PERIOD_MS) {  // 2 Hz
    flagClear(FLAG_FORCE_LCD);
    g_lastDisplayMs = now;
    updateDisplay(now);
  }

  if (flagTest(FLAG_REPORT_ON) && now - g_lastReportMs >= REPORT_PERIOD_MS) {   // 1 Hz
    g_lastReportMs = now;
    sendReport();
  }
}
