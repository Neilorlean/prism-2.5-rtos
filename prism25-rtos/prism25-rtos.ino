// ============================================================================
// PRISM 2.5 — Particulate Removal & Intelligent System Monitoring
// FreeRTOS multi-task rewrite
// ============================================================================
#include <Arduino.h>
#include <WiFi.h>
#include <TFT_eSPI.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "prism_types.h"
static SharedState stateSnapshot();
static void        updateMainDynamic(const SharedState &s);
static void        logData(const SharedState &s);

// PINS
#define PMS_TX_PIN  13
#define BUZZER_PIN  14
#define RELAY_PIN   15
#define MOSFET_PIN  21
#define TFT_CS_PIN   5
#define TFT_DC_PIN   2
#define TFT_RST_PIN  4

// THRESHOLDS / TIMING
static constexpr float PM_ON_THRESHOLD  = 25.0f;
static constexpr float PM_OFF_THRESHOLD = 20.0f;
static constexpr float AQ_BAR_MAX       = 50.0f;

static constexpr uint32_t WARMUP_MS            = 10000UL;
static constexpr uint32_t LOG_PERIOD_MS        = 5000UL;
static constexpr uint32_t MAIN_REDRAW_MS       = 300UL;
static constexpr uint32_t WARMUP_REDRAW_MS     = 250UL;
static constexpr uint32_t PMS_TIMEOUT_MS       = 4000UL;
static constexpr uint32_t CONTROL_PERIOD_MS    = 100UL;   // control task tick
static constexpr uint32_t SENSOR_POLL_MS       = 20UL;    // sensor task tick

// Time-based hysteresis: a candidate status must be sustained continuously
static constexpr uint32_t STATUS_HYSTERESIS_MS = 3000UL;

// FAN PWM
static constexpr int     PWM_FREQ       = 5000;
static constexpr int     PWM_RESOLUTION = 8;
static constexpr uint8_t FAN_SPEED      = 255;

// SENSOR SMOOTHING (EMA)
static constexpr float PM_EMA_ALPHA = 0.35f;

// BUZZER PATTERNS  (BuzzPattern struct is in prism_types.h)
static constexpr BuzzPattern PATTERN_BAD       = {3, 150, 200, 2000};
static constexpr BuzzPattern PATTERN_WARMUP_OK = {1, 200,   0, 2600};
static constexpr BuzzPattern PATTERN_STARTUP   = {2, 150, 150, 2200};

// SYSTEM STATUS  (SysStatus, StatusMeta, BuzzPattern, SharedState are in
// prism_types.h — see include note above)

// TOKYO NIGHT PALETTE (RGB565)
#define TN_BG          0x18C5
#define TN_PANEL       0x1107
#define TN_BORDER      0x09AC
#define TN_CYAN        0x7E7F
#define TN_PURPLE      0xBCDE
#define TN_GREEN       0x9E6D
#define TN_RED         0xF3B1
#define TN_MUTED       0x3AD4
#define TN_DIM         0xAD9A

#define TN_BAD_BG      0x1841
#define TN_BAD_PANEL   0x2841
#define TN_BAD_BORDER  0x5884
#define TN_BAD_MUTED   0x7946

static const StatusMeta STATUS_META[] = {
  { TN_PURPLE, "WARMUP" },
  { TN_GREEN,  "GOOD"   },
  { TN_PURPLE, "NORMAL" },
  { TN_RED,    "BAD"    },
};
static inline void statusMeta(SysStatus s, uint16_t &color, const char *&label) {
  const StatusMeta &m = STATUS_META[static_cast<uint8_t>(s)];
  color = m.color;
  label = m.label;
}

// SHARED STATE  (protected by g_stateMutex — the ONLY way tasks talk;
// SharedState struct itself is defined in prism_types.h)
static SharedState        g_state;
static SemaphoreHandle_t  g_stateMutex;
static QueueHandle_t      g_buzzQueue;   // holds BuzzPattern requests

static uint32_t g_bootTime = 0;          // written once in setup(), read-only after

// Small helpers to take a consistent snapshot / apply an update under lock.
static SharedState stateSnapshot() {
  SharedState copy;
  xSemaphoreTake(g_stateMutex, portMAX_DELAY);
  copy = g_state;
  xSemaphoreGive(g_stateMutex);
  return copy;
}

// OBJECTS
TFT_eSPI    tft = TFT_eSPI();
TFT_eSprite sprPM(&tft);       // PM2.5 numeric value
TFT_eSprite sprStatus(&tft);   // status word
TFT_eSprite sprBar(&tft);      // AQ bar
TFT_eSprite sprNIGM(&tft);     // NIGM value
TFT_eSprite sprVFM(&tft);      // VFM value
TFT_eSprite sprHeart(&tft);    // heartbeat dot
TFT_eSprite sprWarm(&tft);     // warm-up progress panel

// PMS5003 FRAME PARSER (non-blocking, called from TaskSensor)
static uint8_t pmsFrame[32];
static uint8_t pmsPos = 0;

static bool pmsRead(float &out) {
  while (Serial1.available()) {
    uint8_t b = Serial1.read();
    if (pmsPos == 0 && b != 0x42) continue;
    if (pmsPos == 1 && b != 0x4D) { pmsPos = 0; continue; }
    pmsFrame[pmsPos++] = b;
    if (pmsPos < 32) continue;
    pmsPos = 0;
    uint16_t sum = 0;
    for (int i = 0; i < 30; i++) sum += pmsFrame[i];
    uint16_t crc = ((uint16_t)pmsFrame[30] << 8) | pmsFrame[31];
    if (sum != crc) return false;
    out = (float)(((uint16_t)pmsFrame[12] << 8) | pmsFrame[13]);
    return true;
  }
  return false;
}

// STATUS EVALUATION (pure function — raw threshold status, no hysteresis)
static SysStatus evaluateRawStatus(float pm25, bool pm25Valid) {
  if (!pm25Valid)               return SysStatus::GOOD;  // fail-safe
  if (pm25 <= PM_OFF_THRESHOLD) return SysStatus::GOOD;
  if (pm25 <= PM_ON_THRESHOLD)  return SysStatus::NORMAL;
  return SysStatus::BAD;
}

// OUTPUTS (called only from TaskControl — sole writer of relay/fan)
static void setOutputs(bool relay, uint8_t fan) {
  xSemaphoreTake(g_stateMutex, portMAX_DELAY);
  bool relayChanged  = (relay != g_state.relayState);
  bool fanChanged    = (fan   != g_state.fanDuty);
  g_state.relayState = relay;
  g_state.fanDuty     = fan;
  xSemaphoreGive(g_stateMutex);
  if (relayChanged) digitalWrite(RELAY_PIN, relay ? HIGH : LOW);
  if (fanChanged)   ledcWrite(MOSFET_PIN, fan);
}

static void applyOutputs(SysStatus status, bool relayWasOn) {
  switch (status) {
    case SysStatus::GOOD:
      setOutputs(false, 0);
      break;
    case SysStatus::NORMAL:
      setOutputs(relayWasOn, relayWasOn ? FAN_SPEED : 0);  // hold relay as-is
      break;
    case SysStatus::BAD:
      if (!relayWasOn) {
        BuzzPattern p = PATTERN_BAD;
        xQueueSend(g_buzzQueue, &p, 0);   // OFF->ON transition beep only
      }
      setOutputs(true, FAN_SPEED);
      break;
    case SysStatus::WARMUP:
      setOutputs(false, 0);
      break;
  }
}

// DRAWING HELPERS (shared by static skeleton + sprites)
static void drawBoldLabel(TFT_eSPI &d, int16_t x, int16_t y, const char *text, uint16_t color, uint16_t bg) {
  d.setTextSize(1);
  d.setTextColor(color, bg);
  d.setCursor(x, y);
  d.print(text);
  d.setCursor(x + 1, y);
  d.print(text);
}

static void drawCard(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t panel, uint16_t border) {
  tft.fillRoundRect(x, y, w, h, 3, panel);
  tft.drawRoundRect(x, y, w, h, 3, border);
}

// Fill + color + place text + push, in one call. Covers the 4 identical
// text-only sprite updates in updateMainDynamic() (status/PM2.5/NIGM/VFM).
static void renderTextSprite(TFT_eSprite &spr, uint16_t bg, uint8_t size, uint16_t color,
                              int16_t x, int16_t y, const char *text, int16_t pushX, int16_t pushY) {
  spr.fillSprite(bg);
  spr.setTextSize(size);
  spr.setTextColor(color, bg);
  spr.setCursor(x, y);
  spr.print(text);
  spr.pushSprite(pushX, pushY);
}

// DISPLAY — WARM-UP SCREEN
static void drawWarmupStatic() {
  tft.fillScreen(TN_BG);
  tft.setTextWrap(false);

  tft.setTextSize(3);
  tft.setTextColor(TN_PURPLE, TN_BG);
  tft.setCursor(14, 14);
  tft.print("PRISM 2.5");

  tft.setTextSize(1);
  tft.setTextColor(TN_DIM, TN_BG);
  tft.setCursor(14, 46);
  tft.print("PARTICULATE REMOVAL & INTELLIGENT");
  tft.setCursor(14, 56);
  tft.print("SYSTEM MONITORING 2.5u");

  drawCard(14, 76, 292, 70, TN_PANEL, TN_BORDER);
  tft.setTextColor(TN_MUTED, TN_PANEL);
  tft.setCursor(24, 84);
  tft.print("> SENSOR INIT...");

  tft.setTextColor(TN_MUTED, TN_BG);
  tft.setCursor(60, 200);
  tft.print("P L E A S E   S T A N D   B Y");

  sprWarm.setColorDepth(16);
  sprWarm.createSprite(278, 46);
}

// Redraws only the sub-panel below "> SENSOR INIT..." into a sprite, then
// pushes it in one go — no per-segment fillRect flicker on the live screen.
static void updateWarmupDynamic(uint32_t remaining) {
  static uint32_t lastDraw = 0;
  uint32_t now = millis();
  if (now - lastDraw < WARMUP_REDRAW_MS) return;
  lastDraw = now;

  sprWarm.fillSprite(TN_PANEL);

  uint8_t filled = (uint8_t)constrain(10UL - (remaining * 10UL) / WARMUP_MS, 0, 10);
  int x = 10, y = 12;
  for (uint8_t i = 0; i < 10; i++) {
    if (i < filled) {
      sprWarm.fillRect(x, y, 23, 14, TN_PURPLE);
    } else {
      sprWarm.fillRect(x, y, 23, 14, TN_PANEL);
      sprWarm.drawRect(x, y, 23, 14, TN_BORDER);
    }
    x += 27;
  }

  char buf[8];
  snprintf(buf, sizeof(buf), "%2lus", (unsigned long)(remaining / 1000));

  sprWarm.setTextSize(1);
  sprWarm.setTextColor(TN_MUTED, TN_PANEL);
  sprWarm.setCursor(10, 38);
  sprWarm.print("> WARMING UP ");
  sprWarm.setTextColor(TN_GREEN, TN_PANEL);
  sprWarm.print(buf);
  sprWarm.setTextColor(TN_MUTED, TN_PANEL);
  sprWarm.print(" REMAINING_");

  sprWarm.pushSprite(16, 92);

  bool on = (now % 1000) < 500;
  tft.fillCircle(304, 224, 4, on ? TN_GREEN : TN_BG);
}

// DISPLAY — MAIN SCREEN
static uint16_t curBg, curPanel, curBorder, curMuted, curTitle;
static bool     curAlarm = false;

static void drawMainStatic(bool alarm) {
  curAlarm  = alarm;
  curBg     = alarm ? TN_BAD_BG     : TN_BG;
  curPanel  = alarm ? TN_BAD_PANEL  : TN_PANEL;
  curBorder = alarm ? TN_BAD_BORDER : TN_BORDER;
  curMuted  = alarm ? TN_BAD_MUTED  : TN_MUTED;
  curTitle  = alarm ? TN_RED        : TN_PURPLE;

  tft.fillScreen(curBg);
  tft.setTextWrap(false);

  tft.fillRect(0, 0, 320, 30, curPanel);
  tft.drawFastHLine(0, 30, 320, curBorder);
  tft.setTextSize(2);
  tft.setTextColor(curTitle, curPanel);
  tft.setCursor(10, 7);
  tft.print("PRISM 2.5");

  drawCard(8, 38, 195, 80, curPanel, curBorder);
  drawBoldLabel(tft, 16, 46, "PM2.5", curMuted, curPanel);
  drawBoldLabel(tft, 16, 104, "ug/m3", curMuted, curPanel);

  drawCard(211, 38, 101, 80, curPanel, curBorder);
  drawBoldLabel(tft, 219, 46, "STATUS", curMuted, curPanel);

  drawCard(8, 126, 304, 40, curPanel, curBorder);
  drawBoldLabel(tft, 16, 132, "AIR QUALITY", curMuted, curPanel);

  drawCard(8, 174, 148, 56, curPanel, curBorder);
  drawBoldLabel(tft, 16, 182, "NIGM", curMuted, curPanel);

  drawCard(164, 174, 148, 56, curPanel, curBorder);
  drawBoldLabel(tft, 172, 182, "VFM", curMuted, curPanel);
}

// Sprites for the main screen are (re)colored here since panel/bg colors
// change between normal and alarm themes.
static void primeMainSprites() {
  sprPM.setColorDepth(16);      sprPM.createSprite(170, 40);
  sprStatus.setColorDepth(16);  sprStatus.createSprite(98, 40);
  sprBar.setColorDepth(16);     sprBar.createSprite(264, 10);
  sprNIGM.setColorDepth(16);    sprNIGM.createSprite(132, 18);
  sprVFM.setColorDepth(16);     sprVFM.createSprite(132, 18);
  sprHeart.setColorDepth(16);   sprHeart.createSprite(10, 10);
}

static void updateMainDynamic(const SharedState &s) {
  uint16_t statusColor; const char *label;
  statusMeta(s.status, statusColor, label);

  int statusW = strlen(label) * 12;
  renderTextSprite(sprStatus, curPanel, 2, statusColor, (98 - statusW) / 2, 14, label, 212, 58);

  char pmBuf[12];
  snprintf(pmBuf, sizeof(pmBuf), "%6.1f", (double)s.pm25);
  renderTextSprite(sprPM, curPanel, 4, curAlarm ? TN_RED : TN_CYAN, 0, 4, pmBuf, 33, 60);

  renderTextSprite(sprNIGM, curPanel, 2, s.relayState ? TN_GREEN : TN_RED,
                    0, 0, s.relayState ? "ACTIVE" : "IDLE", 16, 200);

  renderTextSprite(sprVFM, curPanel, 2, (s.fanDuty > 0) ? TN_GREEN : TN_RED,
                    0, 0, (s.fanDuty > 0) ? "INDUCED" : "STAGNANT", 172, 200);

  // ---- AQ bar (graphic, not text — kept separate) ----
  float    pct      = constrain(s.pm25 / AQ_BAR_MAX, 0.0f, 1.0f);
  int      fillW    = (int)(264 * pct);
  uint16_t barColor = curAlarm                      ? TN_RED
                     : (s.status == SysStatus::GOOD) ? TN_GREEN
                                                      : TN_PURPLE;
  sprBar.fillSprite(curBg);
  if (fillW > 0) sprBar.fillRect(0, 0, fillW, 10, barColor);
  sprBar.drawRect(0, 0, 264, 10, curBorder);
  sprBar.pushSprite(28, 152);

  // ---- heartbeat dot ----
  bool on = (millis() % 1000) < 500;
  sprHeart.fillSprite(curBg);
  if (on) sprHeart.fillCircle(5, 5, 4, statusColor);
  sprHeart.pushSprite(303, 229);
}

// LOGGING — snprintf into a fixed buffer, single Serial write (req. #4)
static void logData(const SharedState &s) {
  uint16_t c; const char *label;
  statusMeta(s.status, c, label);

  char line[128];
  int n = snprintf(line, sizeof(line),
    "[%lus] PM2.5=%.1fug/m3 PMValid=%s Status=%s NIGM=%s VFM=%s\n",
    (unsigned long)(millis() / 1000), (double)s.pm25,
    s.pm25Valid       ? "Y"       : "N",
    label,
    s.relayState      ? "ACTIVE"  : "IDLE",
    (s.fanDuty > 0)   ? "INDUCED" : "STAGNANT");

  if (n > 0) {
    Serial.write((const uint8_t *)line, (size_t)min((int)sizeof(line) - 1, n));
  }
}

// TASK: Sensor — owns Serial1 + PMS5003 parsing + EMA smoothing
static void TaskSensor(void *pv) {
  bool havePMEma = false;
  float pm25Local = 0.0f;

  for (;;) {
    float newPM;
    if (pmsRead(newPM)) {
      pm25Local = havePMEma
                  ? (PM_EMA_ALPHA * newPM + (1.0f - PM_EMA_ALPHA) * pm25Local)
                  : newPM;
      havePMEma = true;

      xSemaphoreTake(g_stateMutex, portMAX_DELAY);
      g_state.pm25      = pm25Local;
      g_state.pm25Valid = true;
      g_state.lastPmsMs = millis();
      xSemaphoreGive(g_stateMutex);
    }
    vTaskDelay(pdMS_TO_TICKS(SENSOR_POLL_MS));
  }
}

// TASK: Control — evaluates status with time-based hysteresis, drives outputs
static void TaskControl(void *pv) {
  SysStatus stableStatus  = SysStatus::WARMUP;
  SysStatus pendingStatus = SysStatus::WARMUP;
  uint32_t  pendingSince  = 0;

  for (;;) {
    uint32_t now = millis();

    if (now - g_bootTime < WARMUP_MS) {
      vTaskDelay(pdMS_TO_TICKS(CONTROL_PERIOD_MS));
      continue;   // outputs stay off during warm-up (set once in setup())
    }

    // Snapshot sensor data, applying the timeout fail-safe.
    xSemaphoreTake(g_stateMutex, portMAX_DELAY);
    float    pm25      = g_state.pm25;
    bool     pm25Valid = g_state.pm25Valid;
    uint32_t lastPmsMs  = g_state.lastPmsMs;
    bool     relayWasOn = g_state.relayState;
    if (pm25Valid && (now - lastPmsMs > PMS_TIMEOUT_MS)) {
      pm25Valid = false;
      g_state.pm25Valid = false;
    }
    xSemaphoreGive(g_stateMutex);

    // ---- time-based hysteresis ----
    SysStatus candidate = evaluateRawStatus(pm25, pm25Valid);
    if (candidate == stableStatus) {
      pendingStatus = candidate;             // nothing pending, stay put
    } else {
      if (candidate != pendingStatus) {
        pendingStatus = candidate;
        pendingSince  = now;                 // new candidate, restart timer
      } else if (now - pendingSince >= STATUS_HYSTERESIS_MS) {
        stableStatus = candidate;            // sustained long enough, commit
      }
    }

    applyOutputs(stableStatus, relayWasOn);

    // Publish status alongside the fail-safe pm25Valid write above would be
    // ideal, but stableStatus isn't known until after evaluateRawStatus() /
    // applyOutputs() run — so this stays a second, minimal critical section
    // (a single field write) rather than two separate read+write locks.
    xSemaphoreTake(g_stateMutex, portMAX_DELAY);
    g_state.status = stableStatus;
    xSemaphoreGive(g_stateMutex);

    vTaskDelay(pdMS_TO_TICKS(CONTROL_PERIOD_MS));
  }
}

// TASK: Buzzer — blocks on queue, plays pattern with plain vTaskDelay
static void TaskBuzzer(void *pv) {
  BuzzPattern p;
  for (;;) {
    if (xQueueReceive(g_buzzQueue, &p, portMAX_DELAY) == pdTRUE) {
      for (uint8_t i = 0; i < p.count; i++) {
        tone(BUZZER_PIN, p.freqHz);
        vTaskDelay(pdMS_TO_TICKS(p.onMs));
        noTone(BUZZER_PIN);
        if (p.offMs > 0 && i + 1 < p.count) {
          vTaskDelay(pdMS_TO_TICKS(p.offMs));
        }
      }
    }
  }
}

// TASK: Display — warm-up screen, then main dashboard via sprites
static void TaskDisplay(void *pv) {
  drawWarmupStatic();

  bool mainDrawn = false;
  bool lastAlarm = false;
  SysStatus lastLoggedStatus = SysStatus::WARMUP;
  uint32_t lastRedraw = 0;

  for (;;) {
    uint32_t now = millis();
    uint32_t elapsed = now - g_bootTime;

    if (elapsed < WARMUP_MS) {
      updateWarmupDynamic(WARMUP_MS - elapsed);
      vTaskDelay(pdMS_TO_TICKS(WARMUP_REDRAW_MS));
      continue;
    }

    if (!mainDrawn) {
      sprWarm.deleteSprite();
      drawMainStatic(false);
      primeMainSprites();
      mainDrawn = true;
      lastAlarm = false;

      BuzzPattern p = PATTERN_WARMUP_OK;
      xQueueSend(g_buzzQueue, &p, 0);
    }

    SharedState snap = stateSnapshot();
    bool alarm = (snap.status == SysStatus::BAD);
    if (alarm != lastAlarm) {
      drawMainStatic(alarm);   // theme change → full redraw of static parts
      lastAlarm = alarm;
    }

    if (snap.status != lastLoggedStatus || now - lastRedraw >= MAIN_REDRAW_MS) {
      updateMainDynamic(snap);
      lastRedraw = now;
      lastLoggedStatus = snap.status;
    }

    vTaskDelay(pdMS_TO_TICKS(MAIN_REDRAW_MS));
  }
}

// TASK: Logger — periodic snprintf-based serial log
static void TaskLogger(void *pv) {
  for (;;) {
    SharedState snap = stateSnapshot();
    logData(snap);
    vTaskDelay(pdMS_TO_TICKS(LOG_PERIOD_MS));
  }
}

// SETUP
void setup() {
  WiFi.mode(WIFI_OFF);
  btStop();

  Serial.begin(115200);
  Serial1.begin(9600, SERIAL_8N1, PMS_TX_PIN, -1);

  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(RELAY_PIN,  OUTPUT);
  digitalWrite(RELAY_PIN, LOW);

  ledcAttach(MOSFET_PIN, PWM_FREQ, PWM_RESOLUTION);
  ledcWrite(MOSFET_PIN, 0);

  tft.init();
  tft.setRotation(1);

#ifdef TFT_BL
  pinMode(TFT_BL, OUTPUT);
  #ifdef TFT_BACKLIGHT_ON
    digitalWrite(TFT_BL, TFT_BACKLIGHT_ON);
  #else
    digitalWrite(TFT_BL, HIGH);
  #endif
#endif

  g_stateMutex = xSemaphoreCreateMutex();
  g_buzzQueue  = xQueueCreate(4, sizeof(BuzzPattern));

  g_bootTime = millis();

  {
    BuzzPattern p = PATTERN_STARTUP;
    xQueueSend(g_buzzQueue, &p, 0);
  }

  {
    char line[96];
    int n = snprintf(line, sizeof(line),
      "\n=== PRISM 2.5 — FreeRTOS build | setup complete ===\n");
    if (n > 0) Serial.write((const uint8_t *)line, (size_t)min((int)sizeof(line) - 1, n));
  }

  // Pin tasks across both ESP32 cores: sensor + control on core 1 (protocol
  // CPU is free on core 0 for WiFi/BT even though they're disabled here),
  // display + logger on core 0 so slow SPI transfers never delay control.
  xTaskCreatePinnedToCore(TaskSensor,  "Sensor",  4096, nullptr, 3, nullptr, 1);
  xTaskCreatePinnedToCore(TaskControl, "Control", 4096, nullptr, 3, nullptr, 1);
  xTaskCreatePinnedToCore(TaskBuzzer,  "Buzzer",  2048, nullptr, 2, nullptr, 1);
  xTaskCreatePinnedToCore(TaskDisplay, "Display", 10240, nullptr, 2, nullptr, 0);
  xTaskCreatePinnedToCore(TaskLogger,  "Logger",  3072, nullptr, 1, nullptr, 0);
}

void loop() {
  vTaskDelay(portMAX_DELAY);
}
