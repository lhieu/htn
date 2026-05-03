#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_MLX90614.h>
#include <Adafruit_NeoPixel.h>
#include <DHT.h>
#include <DFRobotDFPlayerMini.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/event_groups.h"
#include "freertos/timers.h"
#include "freertos/semphr.h"

// ======================================================
// PIN CONFIG
// ======================================================
#define PIN_I2C_SDA       4      // OLED + MLX90614
#define PIN_I2C_SCL       5
#define PIN_DHT           6
#define PIN_TOUCH         3
#define PIN_NEOPIXEL     10
#define PIN_DF_TX         0      // ESP32 -> DFPlayer RX
#define PIN_DF_RX         1      // ESP32 <- DFPlayer TX

#define PIN_HCSR04_TRIG   18     // HC-SR04 TRIG
#define PIN_HCSR04_ECHO   19     // HC-SR04 ECHO phai qua cau phan ap

// ======================================================
// DEVICE CONFIG
// ======================================================
#define SCREEN_WIDTH      128
#define SCREEN_HEIGHT     64
#define OLED_ADDR         0x3C

#define DHTTYPE DHT22
#define NUM_PIXELS 8

#define FEVER_THRESHOLD 37.5f
const float BODY_TEMP_OFFSET     = 5.0f;
const float MIN_BODY_TEMP_VALID  = 20.0f;
const float MAX_BODY_TEMP_VALID  = 50.0f;

// HC-SR04 zones
const float DESK_MAX_CM          = 50.0f;    // <= 50cm: desk zone
const float RGB_MAX_CM           = 100.0f;   // <= 100cm: RGB ON
const uint8_t ZONE_CONFIRM_COUNT = 3;
const uint8_t ZONE_RELEASE_COUNT = 6;

// DFPlayer file map
// /mp3/0001.mp3 = welcome
// /mp3/0002.mp3 = temp ok
// /mp3/0003.mp3 = fever
// /mp3/0004.mp3 = sleep music
// /mp3/0005.mp3 = reminder
#define TRACK_WELCOME   1
#define TRACK_TEMP_OK   2
#define TRACK_FEVER     3
#define TRACK_SLEEP     4
#define TRACK_REMINDER  5

// ======================================================
// EVENT BITS
// ======================================================
#define EVT_PRESENCE    (1 << 0)
#define EVT_TOUCH_EDGE  (1 << 1)
#define EVT_FEVER       (1 << 2)
#define EVT_REMINDER    (1 << 3)

// ======================================================
// TYPES
// ======================================================
enum UiMsgType : uint8_t {
  UI_SENSOR = 0,
  UI_HEALTH,
  UI_REMINDER
};

struct UiMessage {
  UiMsgType type;
  bool presence;
  bool dhtValid;
  bool mlxValid;
  bool fever;
  float roomTemp;
  float humidity;
  float bodyTemp;
  float distanceCm;
  bool inDeskZone;
  bool inRgbZone;
};

enum AudioCmdType : uint8_t {
  AUDIO_PLAY_EXCLUSIVE = 0,
  AUDIO_STOP
};

struct AudioMessage {
  AudioCmdType cmd;
  uint8_t track;
};

// ======================================================
// GLOBAL OBJECTS
// ======================================================
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);
Adafruit_MLX90614 mlx = Adafruit_MLX90614();
DHT dht(PIN_DHT, DHTTYPE);
Adafruit_NeoPixel pixels(NUM_PIXELS, PIN_NEOPIXEL, NEO_GRB + NEO_KHZ800);
HardwareSerial dfSerial(1);
DFRobotDFPlayerMini dfPlayer;

QueueHandle_t qUI = nullptr;
QueueHandle_t qAudio = nullptr;
EventGroupHandle_t egSystem = nullptr;
TimerHandle_t reminderTimer = nullptr;
SemaphoreHandle_t mtxI2C = nullptr;   // OLED + MLX90614 dung chung I2C

bool oledReady = false;
bool mlxReady = false;
bool dfReady = false;
volatile bool gReminderExpired = false;

volatile TickType_t gLastTouchIsrTick = 0;
uint8_t gTouchIdleLevel = HIGH;
uint8_t gTouchActiveLevel = LOW;

// ======================================================
// I2C SCAN
// ======================================================
void i2cScan() {
  Serial.println("=== I2C Scan: OLED + MLX90614 ===");

  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      Serial.print("Found I2C device at 0x");
      if (addr < 16) Serial.print("0");
      Serial.println(addr, HEX);
    }
  }

  Serial.println("================");
}

// ======================================================
// TOUCH
// ======================================================
void detectTouchPolarity() {
  int highCount = 0;
  int lowCount = 0;

  Serial.println("Detecting touch idle level... do NOT touch sensor now.");

  for (int i = 0; i < 200; i++) {
    int v = digitalRead(PIN_TOUCH);
    if (v == HIGH) highCount++;
    else lowCount++;
    delay(5);
  }

  gTouchIdleLevel = (highCount >= lowCount) ? HIGH : LOW;
  gTouchActiveLevel = (gTouchIdleLevel == HIGH) ? LOW : HIGH;

  Serial.print("Touch idle level = ");
  Serial.println(gTouchIdleLevel == HIGH ? "HIGH" : "LOW");
  Serial.print("Touch active level assumed = ");
  Serial.println(gTouchActiveLevel == HIGH ? "HIGH" : "LOW");
}

void IRAM_ATTR onTouchISR() {
  TickType_t now = xTaskGetTickCountFromISR();

  if ((now - gLastTouchIsrTick) < pdMS_TO_TICKS(80)) {
    return;
  }

  gLastTouchIsrTick = now;

  BaseType_t highTaskWoken = pdFALSE;
  xEventGroupSetBitsFromISR(egSystem, EVT_TOUCH_EDGE, &highTaskWoken);

  if (highTaskWoken) {
    portYIELD_FROM_ISR();
  }
}

// ======================================================
// HC-SR04 READ
// ======================================================
float readDistanceCmRaw() {
  digitalWrite(PIN_HCSR04_TRIG, LOW);
  delayMicroseconds(3);

  digitalWrite(PIN_HCSR04_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_HCSR04_TRIG, LOW);

  unsigned long duration = pulseIn(PIN_HCSR04_ECHO, HIGH, 30000UL);
  if (duration == 0) return NAN;

  float distanceCm = duration * 0.0343f / 2.0f;
  return distanceCm;
}

float readDistanceCm() {
  float sum = 0.0f;
  int count = 0;

  for (int i = 0; i < 3; i++) {
    float d = readDistanceCmRaw();

    if (!isnan(d) && d >= 2.0f && d <= 400.0f) {
      sum += d;
      count++;
    }

    delayMicroseconds(200);
  }

  if (count == 0) return NAN;
  return sum / count;
}

// ======================================================
// QUEUE HELPERS
// ======================================================
void pushAudioPlay(uint8_t track) {
  if (!qAudio) return;

  AudioMessage msg = {};
  msg.cmd = AUDIO_PLAY_EXCLUSIVE;
  msg.track = track;

  xQueueSend(qAudio, &msg, 0);
}

void pushAudioStop() {
  if (!qAudio) return;

  AudioMessage msg = {};
  msg.cmd = AUDIO_STOP;
  msg.track = 0;

  xQueueSend(qAudio, &msg, 0);
}

void pushUiSensor(bool presence, bool dhtValid, float roomTemp, float humidity,
                  float distanceCm, bool inDeskZone, bool inRgbZone) {
  if (!qUI) return;

  UiMessage msg = {};
  msg.type = UI_SENSOR;
  msg.presence = presence;
  msg.dhtValid = dhtValid;
  msg.roomTemp = roomTemp;
  msg.humidity = humidity;
  msg.distanceCm = distanceCm;
  msg.inDeskZone = inDeskZone;
  msg.inRgbZone = inRgbZone;

  xQueueSend(qUI, &msg, 0);
}

void pushUiHealth(float bodyTemp, bool fever, bool mlxValid) {
  if (!qUI) return;

  UiMessage msg = {};
  msg.type = UI_HEALTH;
  msg.bodyTemp = bodyTemp;
  msg.fever = fever;
  msg.mlxValid = mlxValid;

  xQueueSend(qUI, &msg, 0);
}

void pushUiReminder() {
  if (!qUI) return;

  UiMessage msg = {};
  msg.type = UI_REMINDER;

  xQueueSend(qUI, &msg, 0);
}

// ======================================================
// LED
// ======================================================
void setAllPixels(uint8_t r, uint8_t g, uint8_t b, uint8_t brightness = 255) {
  pixels.setBrightness(brightness);

  for (int i = 0; i < NUM_PIXELS; i++) {
    pixels.setPixelColor(i, pixels.Color(r, g, b));
  }

  pixels.show();
}

void clearPixels() {
  for (int i = 0; i < NUM_PIXELS; i++) {
    pixels.setPixelColor(i, 0);
  }

  pixels.show();
}

void updateLedState(bool inRgbZone, bool inDeskZone, bool fever, bool reminder, bool normalTempMeasured) {
  bool rgbShouldOn = inRgbZone || inDeskZone;

  if (!rgbShouldOn) {
    clearPixels();
    return;
  }

  uint32_t now = millis();

  if (fever) {
    bool on = ((now / 250) % 2) == 0;
    if (on) setAllPixels(100, 0, 0);
    else clearPixels();
    return;
  }

  if (reminder) {
    for (int i = 0; i < NUM_PIXELS; i++) {
      pixels.setPixelColor(i, 0);
    }

    int pos = (now / 150) % NUM_PIXELS;
    pixels.setPixelColor(pos, pixels.Color(120, 40, 0));
    pixels.show();
    return;
  }

  if (inDeskZone && normalTempMeasured) {
    setAllPixels(0, 60, 0);
    return;
  }

  setAllPixels(0, 0, 80);
}

// ======================================================
// OLED DRAW
// ======================================================
void drawSleepingFace(float distanceCm) {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);

  display.setCursor(30, 0);
  display.println("Sleeping...");

  display.drawCircle(64, 30, 18, SSD1306_WHITE);
  display.drawLine(55, 26, 60, 26, SSD1306_WHITE);
  display.drawLine(68, 26, 73, 26, SSD1306_WHITE);
  display.drawLine(59, 37, 69, 37, SSD1306_WHITE);

  uint8_t frame = (millis() / 500) % 3;

  display.drawChar(90, 12, 'Z', SSD1306_WHITE, SSD1306_BLACK, 1);
  if (frame >= 1) display.drawChar(98, 6, 'Z', SSD1306_WHITE, SSD1306_BLACK, 1);
  if (frame >= 2) display.drawChar(106, 0, 'Z', SSD1306_WHITE, SSD1306_BLACK, 1);

  display.setCursor(0, 50);
  display.print("HC: ");
  if (isnan(distanceCm)) display.print("--");
  else display.print(distanceCm, 1);
  display.print("cm");
}

void drawMainScreen(bool dhtValid, bool mlxValid, bool fever, bool reminder,
                    float roomTemp, float humidity, float bodyTemp, float distanceCm,
                    bool inDeskZone, bool inRgbZone,
                    bool timerActive, bool timerExpired, int remainSec) {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);

  display.setCursor(0, 0);
  display.println("SMART DESKTOP ASST");

  display.setCursor(0, 10);
  display.print("HC: ");
  if (isnan(distanceCm)) display.print("--");
  else display.print(distanceCm, 1);
  display.println(" cm");

  display.setCursor(0, 20);
  display.print("Room: ");
  if (dhtValid) {
    display.print(roomTemp, 1);
    display.print("C ");
    display.print(humidity, 0);
    display.print("%");
  } else {
    display.print("--");
  }

  display.setCursor(0, 32);
  display.print("Forehead: ");
  if (mlxValid && !isnan(bodyTemp)) {
    display.print(bodyTemp, 1);
    display.print("C");
  } else {
    display.print("Cham de do");
  }

  display.setCursor(0, 44);
  if (fever) {
    display.print("Status: FEVER ALERT");
  } else if (reminder) {
    display.print("Status: TAKE A BREAK");
  } else if (inDeskZone) {
    display.print("Status: DESK ZONE");
  } else if (inRgbZone) {
    display.print("Status: RGB ON");
  } else {
    display.print("Status: READY");
  }

  display.setCursor(0, 56);
  if (timerExpired) {
    display.print("Sitting: 00:00s");
  } else if (timerActive) {
    int m = remainSec / 60;
    int s = remainSec % 60;

    display.print("Sitting: ");

    if (m < 10) display.print("0");
    display.print(m);

    display.print(":");

    if (s < 10) display.print("0");
    display.print(s);

    display.print("s");
  } else {
    display.print("Touch to check temp");
  }
}

// ======================================================
// TIMER CALLBACK
// ======================================================
void onReminderTimer(TimerHandle_t xTimer) {
  (void)xTimer;

  if (egSystem == nullptr) return;

  EventBits_t bits = xEventGroupGetBits(egSystem);

  if (bits & EVT_PRESENCE) {
    gReminderExpired = true;
    xEventGroupSetBits(egSystem, EVT_REMINDER);
    pushUiReminder();
    pushAudioPlay(TRACK_REMINDER);
  }
}

// ======================================================
// TASK: SENSORS
// ======================================================
void Task_Sensors(void *pvParameters) {
  (void)pvParameters;

  bool awakeStable = false;
  bool deskStable = false;

  uint8_t awakeHighCount = 0;
  uint8_t awakeLowCount = 0;
  uint8_t deskHighCount = 0;
  uint8_t deskLowCount = 0;

  float cachedRoomTemp = NAN;
  float cachedHumidity = NAN;
  bool dhtValid = false;
  float cachedDistance = NAN;

  uint32_t lastDhtReadMs = 0;
  uint32_t lastDebugMs = 0;

  TickType_t lastWake = xTaskGetTickCount();

  for (;;) {
    uint32_t nowMs = millis();

    cachedDistance = readDistanceCm();

    bool rawAwakeZone = !isnan(cachedDistance) && cachedDistance <= RGB_MAX_CM;
    bool rawDeskZone = !isnan(cachedDistance) && cachedDistance <= DESK_MAX_CM;

    if (rawAwakeZone) {
      if (awakeHighCount < 255) awakeHighCount++;
      awakeLowCount = 0;
    } else {
      if (awakeLowCount < 255) awakeLowCount++;
      awakeHighCount = 0;
    }

    if (rawDeskZone) {
      if (deskHighCount < 255) deskHighCount++;
      deskLowCount = 0;
    } else {
      if (deskLowCount < 255) deskLowCount++;
      deskHighCount = 0;
    }

    bool newAwakeStable = awakeStable;
    bool newDeskStable = deskStable;

    if (!awakeStable && awakeHighCount >= ZONE_CONFIRM_COUNT) {
      newAwakeStable = true;
    } else if (awakeStable && awakeLowCount >= ZONE_RELEASE_COUNT) {
      newAwakeStable = false;
    }

    if (!deskStable && deskHighCount >= ZONE_CONFIRM_COUNT) {
      newDeskStable = true;
    } else if (deskStable && deskLowCount >= ZONE_RELEASE_COUNT) {
      newDeskStable = false;
    }

    if (newAwakeStable != awakeStable) {
      awakeStable = newAwakeStable;

      if (awakeStable) {
        xEventGroupSetBits(egSystem, EVT_PRESENCE);
        Serial.println("[HC] Entered RGB zone");
      } else {
        xEventGroupClearBits(egSystem, EVT_PRESENCE | EVT_REMINDER | EVT_FEVER);

        if (reminderTimer != nullptr) {
          xTimerStop(reminderTimer, 0);
        }

        gReminderExpired = false;
        Serial.println("[HC] Left RGB zone");
      }
    }

    if (newDeskStable != deskStable) {
      deskStable = newDeskStable;

      if (deskStable) {
        xEventGroupSetBits(egSystem, EVT_PRESENCE);

        gReminderExpired = false;
        xEventGroupClearBits(egSystem, EVT_REMINDER);

        if (reminderTimer != nullptr) {
          xTimerStop(reminderTimer, 0);
          xTimerReset(reminderTimer, 0);
        }

        pushAudioPlay(TRACK_WELCOME);
        Serial.println("[HC] Entered desk zone -> Welcome");
      } else {
        xEventGroupClearBits(egSystem, EVT_REMINDER);

        if (reminderTimer != nullptr) {
          xTimerStop(reminderTimer, 0);
        }

        gReminderExpired = false;

        pushAudioPlay(TRACK_SLEEP);
        Serial.println("[HC] Left desk zone -> Sleep music");
      }
    }

    if ((nowMs - lastDhtReadMs >= 2000) || !dhtValid) {
      float t = dht.readTemperature();
      float h = dht.readHumidity();

      if (!isnan(t) && !isnan(h)) {
        cachedRoomTemp = t;
        cachedHumidity = h;
        dhtValid = true;
      }

      lastDhtReadMs = nowMs;
    }

    if (nowMs - lastDebugMs >= 1000) {
      Serial.print("[HC] distance=");
      if (isnan(cachedDistance)) Serial.print("NaN");
      else Serial.print(cachedDistance, 1);

      Serial.print(" cm | awake=");
      Serial.print(awakeStable ? "YES" : "NO");

      Serial.print(" | desk=");
      Serial.println(deskStable ? "YES" : "NO");

      lastDebugMs = nowMs;
    }

    pushUiSensor(
      awakeStable,
      dhtValid,
      cachedRoomTemp,
      cachedHumidity,
      cachedDistance,
      deskStable,
      awakeStable
    );

    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(120));
  }
}

// ======================================================
// TASK: HEALTH CHECK
// ======================================================
void Task_HealthCheck(void *pvParameters) {
  (void)pvParameters;

  TickType_t lastHandled = 0;

  for (;;) {
    xEventGroupWaitBits(
      egSystem,
      EVT_TOUCH_EDGE,
      pdTRUE,
      pdFALSE,
      portMAX_DELAY
    );

    vTaskDelay(pdMS_TO_TICKS(20));

    TickType_t now = xTaskGetTickCount();

    if ((now - lastHandled) < pdMS_TO_TICKS(800)) {
      continue;
    }

    lastHandled = now;

    if (!mlxReady) {
      Serial.println("[Health] MLX90614 not ready");
      pushUiHealth(NAN, false, false);
      continue;
    }

    float sum = 0.0f;
    int validCount = 0;

    for (int i = 0; i < 8; i++) {
      if (xSemaphoreTake(mtxI2C, pdMS_TO_TICKS(200)) == pdTRUE) {
        float obj = mlx.readObjectTempC();
        float amb = mlx.readAmbientTempC();

        xSemaphoreGive(mtxI2C);

        Serial.print("[MLX] Obj=");
        Serial.print(obj, 2);
        Serial.print("  Amb=");
        Serial.println(amb, 2);

        bool saneAmbient = !isnan(amb) && amb > -40.0f && amb < 85.0f;
        bool saneObject = !isnan(obj) && obj > MIN_BODY_TEMP_VALID && obj < MAX_BODY_TEMP_VALID;

        if (saneAmbient && saneObject) {
          sum += obj;
          validCount++;
        }
      }

      vTaskDelay(pdMS_TO_TICKS(60));
    }

    Serial.print("[Health] validCount = ");
    Serial.println(validCount);

    if (validCount == 0) {
      Serial.println("[Health] No valid forehead temperature");
      xEventGroupClearBits(egSystem, EVT_FEVER);
      pushUiHealth(NAN, false, false);
      continue;
    }

    float bodyTemp = (sum / validCount) + BODY_TEMP_OFFSET;
    bool fever = (bodyTemp > FEVER_THRESHOLD);

    if (fever) {
      xEventGroupSetBits(egSystem, EVT_FEVER);
    } else {
      xEventGroupClearBits(egSystem, EVT_FEVER);
    }

    pushUiHealth(bodyTemp, fever, true);
    pushAudioPlay(fever ? TRACK_FEVER : TRACK_TEMP_OK);

    Serial.print("[Health] Body temp = ");
    Serial.println(bodyTemp, 2);
  }
}

// ======================================================
// TASK: UI
// ======================================================
void Task_UI(void *pvParameters) {
  (void)pvParameters;

  bool presence = false;
  bool dhtValid = false;
  bool mlxValid = false;
  bool fever = false;
  bool reminder = false;
  bool normalTempMeasured = false;

  float roomTemp = NAN;
  float humidity = NAN;
  float bodyTemp = NAN;
  float distanceCm = NAN;

  bool inDeskZone = false;
  bool inRgbZone = false;

  uint32_t lastRenderMs = 0;

  for (;;) {
    UiMessage msg;

    if (xQueueReceive(qUI, &msg, pdMS_TO_TICKS(100)) == pdTRUE) {
      switch (msg.type) {
        case UI_SENSOR:
          presence = msg.presence;
          dhtValid = msg.dhtValid;
          roomTemp = msg.roomTemp;
          humidity = msg.humidity;
          distanceCm = msg.distanceCm;
          inDeskZone = msg.inDeskZone;
          inRgbZone = msg.inRgbZone;
          break;

        case UI_HEALTH:
          bodyTemp = msg.bodyTemp;
          fever = msg.fever;
          mlxValid = msg.mlxValid;

          if (mlxValid && !isnan(bodyTemp)) {
            normalTempMeasured = !fever;
          }
          break;

        case UI_REMINDER:
          break;
      }
    }

    EventBits_t bits = xEventGroupGetBits(egSystem);

    presence = (bits & EVT_PRESENCE) != 0;
    fever = (bits & EVT_FEVER) != 0;
    reminder = (bits & EVT_REMINDER) != 0;

    if (!inDeskZone && !fever) {
      normalTempMeasured = false;
    }

    updateLedState(inRgbZone, inDeskZone, fever, reminder, normalTempMeasured);

    if (!oledReady) {
      vTaskDelay(pdMS_TO_TICKS(100));
      continue;
    }

    if (millis() - lastRenderMs < 200) {
      continue;
    }

    lastRenderMs = millis();

    if (xSemaphoreTake(mtxI2C, pdMS_TO_TICKS(100)) == pdTRUE) {
      if (!(inRgbZone || inDeskZone)) {
        drawSleepingFace(distanceCm);
      } else {
        bool timerActive = false;
        bool timerExpired = gReminderExpired;
        int remainSec = 0;

        if (reminderTimer != nullptr && xTimerIsTimerActive(reminderTimer) != pdFALSE) {
          timerActive = true;

          TickType_t expiry = xTimerGetExpiryTime(reminderTimer);
          TickType_t now = xTaskGetTickCount();

          if (expiry > now) {
            remainSec = (expiry - now) * portTICK_PERIOD_MS / 1000;
          } else {
            remainSec = 0;
          }
        }

        drawMainScreen(
          dhtValid,
          mlxValid,
          fever,
          reminder,
          roomTemp,
          humidity,
          bodyTemp,
          distanceCm,
          inDeskZone,
          inRgbZone,
          timerActive,
          timerExpired,
          remainSec
        );
      }

      display.display();
      xSemaphoreGive(mtxI2C);
    }
  }
}

// ======================================================
// TASK: AUDIO
// ======================================================
void Task_Audio(void *pvParameters) {
  (void)pvParameters;

  for (;;) {
    AudioMessage msg;

    if (xQueueReceive(qAudio, &msg, portMAX_DELAY) == pdTRUE) {
      if (dfReady) {
        switch (msg.cmd) {
          case AUDIO_STOP:
            dfPlayer.stop();
            break;

          case AUDIO_PLAY_EXCLUSIVE:
            dfPlayer.stop();
            vTaskDelay(pdMS_TO_TICKS(200));
            dfPlayer.play(msg.track);
            break;
        }
      } else {
        Serial.print("[Audio] cmd=");
        Serial.print(msg.cmd);
        Serial.print(" track=");
        Serial.println(msg.track);
      }

      vTaskDelay(pdMS_TO_TICKS(100));
    }
  }
}

// ======================================================
// SETUP
// ======================================================
void setup() {
  Serial.begin(115200);
  delay(300);

  pinMode(PIN_TOUCH, INPUT_PULLUP);
  pinMode(PIN_DHT, INPUT);

  pinMode(PIN_HCSR04_TRIG, OUTPUT);
  digitalWrite(PIN_HCSR04_TRIG, LOW);
  pinMode(PIN_HCSR04_ECHO, INPUT);

  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(100000);

  qUI = xQueueCreate(10, sizeof(UiMessage));
  qAudio = xQueueCreate(8, sizeof(AudioMessage));
  egSystem = xEventGroupCreate();
  mtxI2C = xSemaphoreCreateMutex();

  if (qUI == nullptr || qAudio == nullptr || egSystem == nullptr || mtxI2C == nullptr) {
    Serial.println("[Init] FreeRTOS object create failed");

    while (true) {
      delay(1000);
    }
  }

  i2cScan();

  dht.begin();

  pixels.begin();
  pixels.setBrightness(180);
  setAllPixels(0, 0, 80);

  if (xSemaphoreTake(mtxI2C, pdMS_TO_TICKS(500)) == pdTRUE) {
    oledReady = display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR);
    xSemaphoreGive(mtxI2C);
  }

  if (oledReady) {
    display.clearDisplay();
    display.setTextColor(SSD1306_WHITE);
    display.setTextSize(1);
    display.setCursor(0, 0);
    display.println("Booting SSD1306...");
    display.display();
    Serial.println("[Init] SSD1306 OK");
  } else {
    Serial.println("[Init] SSD1306 failed");
  }

  if (xSemaphoreTake(mtxI2C, pdMS_TO_TICKS(500)) == pdTRUE) {
    mlxReady = mlx.begin();
    xSemaphoreGive(mtxI2C);
  }

  if (mlxReady) {
    Serial.println("[Init] MLX90614 OK");
  } else {
    Serial.println("[Init] MLX90614 failed");
  }

  dfSerial.begin(9600, SERIAL_8N1, PIN_DF_RX, PIN_DF_TX);
  delay(1200);

  dfReady = false;

  for (int i = 0; i < 5; i++) {
    if (dfPlayer.begin(dfSerial)) {
      dfReady = true;
      break;
    }

    delay(500);
  }

  if (dfReady) {
    dfPlayer.volume(30);
    Serial.println("[Init] DFPlayer OK");
  } else {
    Serial.println("[Init] DFPlayer failed");
  }

  detectTouchPolarity();

  reminderTimer = xTimerCreate(
    "Reminder1h",
    pdMS_TO_TICKS(60000),  // test 60s. Doi thanh 3600000 neu muon 1 gio.
    pdFALSE,
    nullptr,
    onReminderTimer
  );

  if (reminderTimer == nullptr) {
    Serial.println("[Init] Reminder timer create failed");
  }

  int touchInterruptMode = (gTouchActiveLevel == HIGH) ? RISING : FALLING;
  attachInterrupt(digitalPinToInterrupt(PIN_TOUCH), onTouchISR, touchInterruptMode);

  xTaskCreate(Task_Sensors,     "Task_Sensors",      4096, nullptr, 3, nullptr);
  xTaskCreate(Task_HealthCheck, "Task_HealthCheck",  4096, nullptr, 4, nullptr);
  xTaskCreate(Task_UI,          "Task_UI",           4096, nullptr, 1, nullptr);
  xTaskCreate(Task_Audio,       "Task_Audio",        4096, nullptr, 1, nullptr);
}

// ======================================================
// LOOP NOT USED
// ======================================================
void loop() {
  vTaskDelay(pdMS_TO_TICKS(1000));
}
