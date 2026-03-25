// 正在烧录的版本 (ESP-NOW + deep sleep polling):
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_sleep.h>

// -------- ESP-NOW channel --------
static const uint8_t ESPNOW_CHANNEL = 1;

// -------- Car ID --------
static const int CAR_ID = 1;
static const int CARS_PER_LEVEL = 10;
static const int CAR_LEVEL = (CAR_ID - 1) / CARS_PER_LEVEL;
static const int CAR_INDEX = CAR_ID - CAR_LEVEL * CARS_PER_LEVEL;

// -------- Motor pins --------
const int APHASE = D3;
const int AENBL  = D2;
const int BPHASE = D1;
const int BENBL  = D0;

// -------- PWM config --------
static const uint32_t PWM_FREQ = 20000;
static const uint8_t PWM_RES = 8;

// -------- Calibration --------
static const int LEFT_MAX = 255;
static const int RIGHT_MAX = 255;

// -------- Timeouts --------
static const uint32_t CMD_TIMEOUT_MS = 200;
static const uint32_t ACTIVE_IDLE_BEFORE_POLL_MS = 180000; // 3 minutes
static const uint32_t POLL_LISTEN_WINDOW_MS = 1000;        // 1 second
static const uint64_t DEEP_SLEEP_US = 10000000ULL;         // 10 seconds

RTC_DATA_ATTR uint32_t wakeCycleCount = 0;
RTC_DATA_ATTR bool pollModeEnabled = false;

static volatile uint32_t lastCmdMs = 0;
static volatile bool commandSeenThisBoot = false;

// ---------- helpers ----------
static inline int decodeThrust(uint8_t b) {
  int mag = (int)(b & 0x7F);
  int sgn = (b & 0x80) ? -1 : 1;
  return mag * sgn;
}

static inline int dutyFromThrust(int thrustAbs, int maxDuty) {
  int d = (thrustAbs * maxDuty) / 127;
  if (d < 0) d = 0;
  if (d > 255) d = 255;
  return d;
}

const char* wakeupReasonToString(esp_sleep_wakeup_cause_t reason) {
  switch (reason) {
    case ESP_SLEEP_WAKEUP_TIMER: return "timer";
    case ESP_SLEEP_WAKEUP_GPIO: return "gpio";
    case ESP_SLEEP_WAKEUP_UNDEFINED: return "power_on";
    default: return "other";
  }
}

// -------- motor control --------
void setupMotor() {
  pinMode(APHASE, OUTPUT);
  pinMode(BPHASE, OUTPUT);

  if (!ledcAttach(AENBL, PWM_FREQ, PWM_RES)) {
    Serial.println("[CAR] ledcAttach AENBL failed");
  }
  if (!ledcAttach(BENBL, PWM_FREQ, PWM_RES)) {
    Serial.println("[CAR] ledcAttach BENBL failed");
  }

  digitalWrite(APHASE, LOW);
  digitalWrite(BPHASE, LOW);
  ledcWrite(AENBL, 0);
  ledcWrite(BENBL, 0);
}

void runMotors(int rightThrust, int leftThrust) {
  digitalWrite(BPHASE, (rightThrust >= 0) ? LOW : HIGH);
  digitalWrite(APHASE, (leftThrust >= 0) ? LOW : HIGH);
  ledcWrite(BENBL, dutyFromThrust(abs(rightThrust), RIGHT_MAX));
  ledcWrite(AENBL, dutyFromThrust(abs(leftThrust), LEFT_MAX));
}

void stopMotors() {
  ledcWrite(AENBL, 0);
  ledcWrite(BENBL, 0);
}

// -------- ESP-NOW setup --------
static void setupWiFiForEspNow() {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);

  esp_wifi_set_promiscuous(true);
  esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);
  esp_wifi_set_promiscuous(false);

  Serial.print("[CAR] STA MAC: ");
  Serial.println(WiFi.macAddress());
  Serial.printf("[CAR] ESPNOW channel=%u\n", ESPNOW_CHANNEL);
}

static void onEspNowRecv(const esp_now_recv_info_t* info, const uint8_t* data, int len) {
  (void)info;
  if (len != 33 || data == nullptr) return;

  uint8_t level = data[0];
  if ((int)level != CAR_LEVEL) return;

  const uint8_t* payload = &data[1];
  int rightPos = 3 * CAR_INDEX;
  int leftPos = 3 * CAR_INDEX - 1;
  if (!(rightPos >= 0 && rightPos < 32 && leftPos >= 0 && leftPos < 32)) return;

  int rightThrust = decodeThrust(payload[rightPos]);
  int leftThrust = decodeThrust(payload[leftPos]);

  lastCmdMs = millis();
  commandSeenThisBoot = true;
  runMotors(rightThrust, leftThrust);
}

static void setupEspNow() {
  if (esp_now_init() != ESP_OK) {
    Serial.println("[CAR][ERR] esp_now_init failed");
    while (true) delay(1000);
  }

  esp_now_register_recv_cb(onEspNowRecv);
  Serial.println("[CAR] esp_now_init OK");
}

void enterDeepSleepCycle() {
  stopMotors();
  Serial.println("[PWR] Poll mode: no command in listen window -> deep sleep for 10 seconds");
  Serial.flush();

  esp_sleep_enable_timer_wakeup(DEEP_SLEEP_US);
  esp_deep_sleep_start();
}

void setup() {
  Serial.begin(115200);
  delay(300);

  wakeCycleCount++;
  commandSeenThisBoot = false;

  esp_sleep_wakeup_cause_t wakeReason = esp_sleep_get_wakeup_cause();

  Serial.println("=== Xiao Car ESP-NOW Deep Sleep Polling ===");
  Serial.printf("[CAR] CAR_ID=%d CAR_LEVEL=%d CAR_INDEX=%d\n", CAR_ID, CAR_LEVEL, CAR_INDEX);
  Serial.printf("[PWR] Wake cycle=%lu reason=%s\n", (unsigned long)wakeCycleCount, wakeupReasonToString(wakeReason));

  setupMotor();
  setupWiFiForEspNow();
  setupEspNow();

  lastCmdMs = millis();

  if (wakeReason == ESP_SLEEP_WAKEUP_TIMER && pollModeEnabled) {
    Serial.printf("[PWR] Poll wake: listening for %lu ms\n", (unsigned long)POLL_LISTEN_WINDOW_MS);
  } else if (!pollModeEnabled) {
    Serial.println("[PWR] Active mode: continuous listening");
  }
}

void loop() {
  uint32_t idleTime = millis() - lastCmdMs;

  if (idleTime > CMD_TIMEOUT_MS) {
    stopMotors();
  }

  if (!pollModeEnabled && idleTime >= ACTIVE_IDLE_BEFORE_POLL_MS) {
    pollModeEnabled = true;
    stopMotors();
    Serial.println("[PWR] No command for 3 minutes -> enter 10s deep-sleep polling mode");
    Serial.flush();
    enterDeepSleepCycle();
  }

  if (pollModeEnabled) {
    if (commandSeenThisBoot) {
      pollModeEnabled = false;
      lastCmdMs = millis();
      Serial.println("[PWR] Command received -> exit poll mode and stay awake");
      Serial.flush();
    } else if (millis() >= POLL_LISTEN_WINDOW_MS) {
      enterDeepSleepCycle();
    }
  }

  static uint32_t lastLogMs = 0;
  uint32_t now = millis();
  if (now - lastLogMs >= 5000) {
    lastLogMs = now;
    if (pollModeEnabled) {
      Serial.printf("[PWR] Poll mode awake, waiting up to %lu ms for command\n",
                    (unsigned long)POLL_LISTEN_WINDOW_MS);
    } else {
      Serial.printf("[PWR] Active mode listening, idle=%lu ms\n", (unsigned long)idleTime);
    }
  }

  delay(10);
}
