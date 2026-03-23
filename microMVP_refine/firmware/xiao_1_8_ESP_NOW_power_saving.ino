#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_pm.h>      // 引入电源管理
#include <esp_sleep.h>   // 引入睡眠功能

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
static const uint8_t  PWM_RES  = 8;

// -------- Calibration --------
static const int LEFT_MAX  = 255;
static const int RIGHT_MAX = 255;

// -------- Safety & Sleep Times --------
static const uint32_t CMD_TIMEOUT_MS = 200;
static const uint32_t LIGHT_SLEEP_TIMEOUT_MS = 30000;  // 30秒
static const uint32_t DEEP_SLEEP_TIMEOUT_MS  = 300000; // 5分钟 (300,000ms)
static uint32_t lastCmdMs = 0;

// -------- Debug stats (保持不变) --------
static uint32_t dbg_any = 0;
static uint32_t dbg_len33 = 0;
static uint32_t dbg_level_ok = 0;
static uint32_t dbg_slot_ok = 0;
static uint32_t dbg_nonzero = 0;
static uint32_t dbg_timeout = 0;
static uint32_t dbg_lastPrintMs = 0;
static int dbg_lastL = 0;
static int dbg_lastR = 0;

// ---------- helpers (保持不变) ----------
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

// -------- motor control (保持不变) --------
void setupMotor() {
  pinMode(APHASE, OUTPUT);
  pinMode(BPHASE, OUTPUT);
  ledcAttach(AENBL, PWM_FREQ, PWM_RES);
  ledcAttach(BENBL, PWM_FREQ, PWM_RES);
  digitalWrite(APHASE, LOW);
  digitalWrite(BPHASE, LOW);
  ledcWrite(AENBL, 0);
  ledcWrite(BENBL, 0);
}

void runMotors(int rightThrust, int leftThrust) {
  digitalWrite(BPHASE, (rightThrust >= 0) ? LOW : HIGH);
  digitalWrite(APHASE, (leftThrust  >= 0) ? LOW : HIGH);
  ledcWrite(BENBL, dutyFromThrust(abs(rightThrust), RIGHT_MAX));
  ledcWrite(AENBL, dutyFromThrust(abs(leftThrust), LEFT_MAX));
}

void stopMotors() {
  ledcWrite(AENBL, 0);
  ledcWrite(BENBL, 0);
}

// -------- Power Management Setup --------
void setupPowerManagement() {
  esp_pm_config_t pm_config = {
    .max_freq_mhz = 160,    // Changed from max_cpu_freq
    .min_freq_mhz = 40,     // Changed from min_cpu_freq
    .light_sleep_enable = true
  };

  esp_err_t err = esp_pm_configure(&pm_config);
  if (err == ESP_OK) {
    Serial.println("[PWR] Automatic Light Sleep Enabled");
  } else {
    Serial.printf("[PWR] Failed to configure PM (0x%x)\n", err);
  }
}

// -------- ESP-NOW setup --------
static void setupWiFiForEspNow() {
  WiFi.mode(WIFI_STA);
  // 注意：启用电源管理时，WiFi 会自动进入 Modem Sleep 模式
  // 不需要显式 WiFi.setSleep(true)，由 pm_configure 接管
  esp_wifi_set_promiscuous(true);
  esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);
  esp_wifi_set_promiscuous(false);
}

static void onEspNowRecv(const esp_now_recv_info_t* info, const uint8_t* data, int len) {
  dbg_any++;
  if (len != 33 || data == nullptr) return;
  dbg_len33++;

  uint8_t level = data[0];
  if ((int)level != CAR_LEVEL) return;
  
  const uint8_t* payload = &data[1];
  int rightPos = 3 * CAR_INDEX;
  int leftPos  = 3 * CAR_INDEX - 1;

  if (!(rightPos >= 0 && rightPos < 32 && leftPos >= 0 && leftPos < 32)) return;
  
  lastCmdMs = millis(); // 成功收到有效指令，重置计时器

  int rightThrust = decodeThrust(payload[rightPos]);
  int leftThrust  = decodeThrust(payload[leftPos]);

  runMotors(rightThrust, leftThrust);

  // Debug (省略部分统计逻辑以保持简洁)
}

void setup() {
  Serial.begin(115200);
  delay(1000); // 增加延迟，防止 Deep Sleep 唤醒太快无法烧录
  
  Serial.println("\n=== Xiao Car Power Optimized ===");
  
  setupMotor();
  setupWiFiForEspNow();
  
  if (esp_now_init() == ESP_OK) {
    esp_now_register_recv_cb(onEspNowRecv);
    Serial.println("[CAR] ESPNOW Initialized");
  }

  // 激活电源管理
  setupPowerManagement();

  lastCmdMs = millis();
}

void loop() {
  uint32_t idleTime = millis() - lastCmdMs;

  // 1级：安全停止电机 (200ms)
  if (idleTime > CMD_TIMEOUT_MS) {
    stopMotors();
  }

  // 2级：Light Sleep 提示 (30s)
  // 实际上由于 setupPowerManagement，当 stopMotors() 后系统进入 delay(10) 时，
  // 会自动进入轻度睡眠，无需额外指令。
  if (idleTime > LIGHT_SLEEP_TIMEOUT_MS) {
    static uint32_t lastLog = 0;
    if (millis() - lastLog > 5000) {
      Serial.println("[PWR] Idle > 30s: System in Light Sleep mode...");
      lastLog = millis();
    }
  }

  // 3级：强制进入 Deep Sleep (5min)
  if (idleTime > DEEP_SLEEP_TIMEOUT_MS) {
    Serial.println("[PWR] NO COMMAND FOR 5 MIN. ENTERING DEEP SLEEP...");
    Serial.flush();
    
    // 在深睡前确保电机彻底切断
    stopMotors();
    
    // 进入深度睡眠。注意：C6 深度睡眠只能通过 Reset 或 GPIO 唤醒
    // 这里没有配置特定 GPIO 唤醒，所以需要按物理 Reset 键
    esp_deep_sleep_start();
  }

  // 这里的 delay(10) 非常关键！
  // 开启电源管理后，CPU 在 delay 期间会真正进入低功耗状态。
  delay(10); 
}