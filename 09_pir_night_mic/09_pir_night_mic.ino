/**
 * @file 09_pir_night_mic.ino
 * @brief HC-SR501 人体红外感应小夜灯 + MIC2 录音/回放/监听（ESP32-C6-Touch-LCD-1.83）
 *
 * 合并自 08_pir_night_light 与 esp_mic_fixed。
 * PIR 接线：HC-SR501 OUT -> U0RXD (GPIO17)，VCC/GND -> 3.3V/GND
 * 小夜灯：GPIO18 PWM（外接 LED）；无外接 LED 时 USE_LCD_BACKLIGHT_AS_LIGHT=1 用背光演示
 */

#include <Arduino.h>
#include <Wire.h>
#include <ESP_I2S.h>
#include <LittleFS.h>
#include "music.h"   // 24000Hz 16bit 音乐数据（语音检测 + 超时提醒都用它）
#include "es8311.h"
#include <Arduino_GFX_Library.h>
#include "Arduino_DriveBus_Library.h"
#include "Arduino_CST816x.h"
#include "HWCDC.h"

HWCDC USBSerial;

// ── 引脚定义 (Waveshare ESP32-C6-Touch-LCD-1.83 Rev1.2) ──
#define I2C_SDA         7
#define I2C_SCL         8
#define AXP2101_ADDR    0x34
#define ES7210_ADDR     0x40
#define ES8311_ADDR     0x18

// I2S 共享引脚
#define I2S_MCK         19
#define I2S_BCK         20
#define I2S_WS          22
#define I2S_DIN         21   // ES7210 → ESP32 (录音数据输入)
#define I2S_DOUT        23   // ESP32 → ES8311 (放音数据输出)
#define PA_CTRL         0    // 功放使能 NS4150B

// ── 显示屏引脚 (ST7789 240x284 SPI) ──────────────────────
#define LCD_SCK  1
#define LCD_DIN  2
#define LCD_CS   5
#define LCD_DC   3
#define LCD_RST  4
#define LCD_BL   6
#define TP_INT   11   // 触摸中断引脚

// ── PIR 人体红外 + 小夜灯（来自 08_pir_night_light）──────
#define PIR_PIN              17   // HC-SR501 OUT -> U0RXD
#define NIGHT_LIGHT_PIN      18   // 外接小夜灯 PWM（MOSFET Gate）

#define USE_LCD_BACKLIGHT_AS_LIGHT  1   // 1=背光演示；0=GPIO18 外接 LED
#define UI_BACKLIGHT_MIN            40  // 背光演示时屏幕最低亮度（保证 UI 可读）
#define PIR_WARMUP_MS               30000UL
#define LIGHT_HOLD_MS               60000UL
#define PIR_LOOP_MS                 100
#define LEDC_FREQ_HZ                5000
#define LEDC_RES_BITS               8
#define NIGHT_LIGHT_BRIGHT          80

enum class PirState : uint8_t { WarmingUp, NoMotion, Motion };
PirState pirState = PirState::WarmingUp;
bool pirLightOn = false;
bool pirRawHigh = false;
unsigned long pirBootMs = 0;
unsigned long pirLastMotionMs = 0;
unsigned long pirLastUiMs = 0;

// ── 显示屏 & 触摸对象 ───────────────────────────────────
Arduino_DataBus *disp_bus = new Arduino_HWSPI(LCD_DC, LCD_CS, LCD_SCK, LCD_DIN);
Arduino_GFX *gfx = new Arduino_ST7789(disp_bus, LCD_RST, 0, true, 240, 284);

std::shared_ptr<Arduino_IIC_DriveBus> IIC_Bus =
    std::make_shared<Arduino_HWIIC>(I2C_SDA, I2C_SCL, &Wire);

std::unique_ptr<Arduino_IIC> cst816t(new Arduino_CST816x(
    IIC_Bus, CST816T_DEVICE_ADDRESS, -1, TP_INT, nullptr));

// ── 应用状态 ───────────────────────────────────────────
enum AppState { STATE_IDLE, STATE_RECORDING, STATE_PLAYING, STATE_MONITORING };
AppState g_app_state = STATE_IDLE;

// ============================================================
// 录音参数
// ============================================================
#define SAMPLE_RATE     16000
#define RECORD_SEC      5
#define CHANNELS        1    // 单声道 MIC2
#define BUF_SAMPLES     (SAMPLE_RATE * RECORD_SEC)
#define BUF_BYTES       (BUF_SAMPLES * 2)

// WAV 文件名
#define WAV_PATH        "/rec.wav"

// ============================================================
// ES7210 寄存器
// ============================================================
#define REG00_RESET              0x00
#define REG02_MAINCLK            0x02
#define REG04_LRCK_DIVH          0x04
#define REG05_LRCK_DIVL          0x05
#define REG06_POWER_DOWN         0x06
#define REG07_OSR                0x07
#define REG09_TIME_CTRL0         0x09
#define REG0A_TIME_CTRL1         0x0A
#define REG11_SDP_INTERFACE1     0x11
#define REG12_SDP_INTERFACE2     0x12
#define REG22_ADC12_HPF2         0x22
#define REG23_ADC12_HPF1         0x23
#define REG40_ANALOG             0x40
#define REG41_MIC12_BIAS         0x41
#define REG43_MIC1_GAIN          0x43
#define REG44_MIC2_GAIN          0x44
#define REG47_MIC1_POWER         0x47
#define REG48_MIC2_POWER         0x48
#define REG4B_MIC12_PWR          0x4B

I2SClass i2s;
int16_t *recBuf = NULL;  // 动态分配
int32_t  g_samples = 0;  // 实际采样数（录了多少就是多少，不用常量）
bool     g_hasFlash = false;  // WAV 是否已写入 Flash

// ── 监听模式（'h' 激活）──────────────────────────────────
#define VOICE_THRESHOLD   2000    // 语音检测阈值（16bit 幅值）
#define DETECT_CHUNK      256     // 每次检测读多少采样点
#define MUSIC_SAMPLE_RATE 24000   // 音乐数据采样率（与 music.h 一致）
#define REMINDER_SEC      60      // 多少秒没收到 'j' 就放提醒
#define MUSIC_PLAY_SEC    15      // 每次放音乐时长（秒）

bool     g_monitoring = false;    // 是否在监听模式
bool     g_playing   = false;    // 是否正在放音乐
bool     g_j_received = false;   // 本周期内是否收到 'j'
bool     g_rx_ready   = false;   // I2S RX 模式是否就绪（用于语音检测）
uint32_t g_rx_warmup_ms = 0;     // I2S RX 切换后的预热时间戳（防假触发）
uint32_t g_monitor_start = 0;    // 监听开始 / 上次重置的时间
uint32_t g_play_pos  = 0;        // 音乐播放位置（采样索引）
uint32_t g_play_end  = 0;        // 音乐播放结束位置
const int16_t *g_play_src = NULL;// 当前播放源（audio_data 或 g_beep）

// 提醒蜂鸣音（800Hz，哔-哔-哔）
int16_t  *g_beep = NULL;
uint32_t  g_beep_samples = 0;

// ── 触摸按钮 ────────────────────────────────────────────
#define BTN_X   20
#define BTN_W   200
#define BTN_H   40       // 从44缩小到40，屏幕放5个按钮
#define BTN_GAP 6
#define BTN_Y0  68       // 第一个按钮的Y（status bar下面）

struct Button {
  int16_t x, y, w, h;
  const char *label;
  uint16_t color;
};
Button buttons[] = {
  {BTN_X, 68,  BTN_W, BTN_H, "[ REC ]   Record 5s",    0xF800},  // RED
  {BTN_X, 114, BTN_W, BTN_H, "[ PLAY ]  Playback",     0x07E0},  // GREEN
  {BTN_X, 160, BTN_W, BTN_H, "[ DOWN ]  Download WAV", 0x001F},  // BLUE
  {BTN_X, 206, BTN_W, BTN_H, "[ MON ]   Monitor OFF",  0xFD20},  // ORANGE
  {BTN_X, 252, BTN_W, 28,      "[ STOP ]  J / Reset",  0xF81F},  // MAGENTA (28px)
};
const int NUM_BTNS = sizeof(buttons) / sizeof(buttons[0]);

// 触摸去抖
int16_t g_touch_x = -1, g_touch_y = -1;
bool    g_touched = false;
bool    g_touch_was_down = false;
uint32_t g_touch_last_ms = 0;

// ── 非阻塞录音上下文 ───────────────────────────────────
struct RecCtx {
  bool active = false;
  int32_t pos = 0;
  uint32_t start_ms = 0;
  int last_sec = -1;
} g_rec;

// ── 非阻塞回放上下文 ───────────────────────────────────
struct PlayCtx {
  bool active = false;
  bool codec_ready = false;
  int32_t pos = 0;
  int last_pct = -1;
} g_play_pcm;

// ============================================================
// PIR 小夜灯（后台运行，与录音/监听并行）
// ============================================================
static void nightLightInit(void) {
#if USE_LCD_BACKLIGHT_AS_LIGHT
  pinMode(LCD_BL, OUTPUT);
  analogWrite(LCD_BL, UI_BACKLIGHT_MIN);
#else
  ledcAttach(NIGHT_LIGHT_PIN, LEDC_FREQ_HZ, LEDC_RES_BITS);
  ledcWrite(NIGHT_LIGHT_PIN, 0);
  pinMode(LCD_BL, OUTPUT);
  digitalWrite(LCD_BL, HIGH);
#endif
}

static void nightLightSet(bool on, uint8_t brightness) {
  pirLightOn = on;
#if USE_LCD_BACKLIGHT_AS_LIGHT
  analogWrite(LCD_BL, on ? brightness : UI_BACKLIGHT_MIN);
#else
  ledcWrite(NIGHT_LIGHT_PIN, on ? brightness : 0);
#endif
}

static bool pirReadDebounced(void) {
  static uint8_t stableCount = 0;
  static bool lastStable = false;

  bool sample = (digitalRead(PIR_PIN) == HIGH);
  if (sample == lastStable) {
    if (stableCount < 3) stableCount++;
  } else {
    stableCount = 0;
    lastStable = sample;
  }
  return (stableCount >= 3) ? lastStable : pirRawHigh;
}

static void drawPirStatusLine(void) {
  const char *stateStr = "?";
  uint16_t color = RGB565_YELLOW;
  switch (pirState) {
    case PirState::WarmingUp: stateStr = "Warmup"; color = RGB565_YELLOW; break;
    case PirState::Motion:    stateStr = "Motion"; color = RGB565_GREEN;  break;
    case PirState::NoMotion:  stateStr = pirRawHigh ? "Motion" : "Idle"; color = pirRawHigh ? RGB565_GREEN : RGB565_DARKGREY; break;
  }
  gfx->fillRect(0, 42, 240, 18, RGB565_BLACK);
  gfx->setTextSize(1);
  gfx->setCursor(6, 42);
  gfx->setTextColor(color);
  gfx->printf("PIR:%s", stateStr);
  gfx->setTextColor(RGB565_CYAN);
  gfx->setCursor(100, 42);
  gfx->printf("Light:%s", pirLightOn ? "ON" : "OFF");
  unsigned long now = millis();
  if (pirState == PirState::WarmingUp) {
    unsigned long left = (PIR_WARMUP_MS - (now - pirBootMs)) / 1000;
    gfx->setTextColor(RGB565_WHITE);
    gfx->setCursor(170, 42);
    gfx->printf("%lus", left);
  } else if (pirLightOn && !pirRawHigh) {
    unsigned long left = (LIGHT_HOLD_MS - (now - pirLastMotionMs)) / 1000;
    gfx->setTextColor(RGB565_WHITE);
    gfx->setCursor(170, 42);
    gfx->printf("H%lus", left);
  }
}

static void updatePirLogic(void) {
  static unsigned long lastPirMs = 0;
  unsigned long now = millis();
  if (now - lastPirMs < PIR_LOOP_MS) return;
  lastPirMs = now;

  pirRawHigh = pirReadDebounced();

  switch (pirState) {
    case PirState::WarmingUp:
      if (now - pirBootMs >= PIR_WARMUP_MS) {
        pirState = PirState::NoMotion;
        USBSerial.println("[PIR] 预热完成，开始检测");
      }
      return;

    case PirState::Motion:
    case PirState::NoMotion:
      if (pirRawHigh) {
        if (pirState != PirState::Motion) {
          pirState = PirState::Motion;
          USBSerial.println("[PIR] 检测到人体");
        }
        pirLastMotionMs = now;
        nightLightSet(true, NIGHT_LIGHT_BRIGHT);
      } else {
        if (pirState == PirState::Motion) {
          pirState = PirState::NoMotion;
          USBSerial.println("[PIR] 人体离开（保持计时）");
        }
        if (pirLightOn && (now - pirLastMotionMs >= LIGHT_HOLD_MS)) {
          nightLightSet(false, 0);
          USBSerial.println("[灯] 无人超时，小夜灯关闭");
        }
      }
      break;
  }

  if (now - pirLastUiMs >= 500) {
    pirLastUiMs = now;
    drawPirStatusLine();
  }
}

// ============================================================
// I2C 辅助
// ============================================================
void writeReg(uint8_t dev, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(dev);
  Wire.write(reg); Wire.write(val);
  Wire.endTransmission();
}

void esWriteCheck(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(ES7210_ADDR);
  Wire.write(reg); Wire.write(val);
  if (Wire.endTransmission() != 0) {
    USBSerial.print("  NACK reg 0x"); USBSerial.println(reg, HEX);
    return;
  }
  delayMicroseconds(100);
  Wire.beginTransmission(ES7210_ADDR);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom(ES7210_ADDR, (uint8_t)1);
  if (Wire.available()) {
    uint8_t rb = Wire.read();
    if (rb == val) {
      USBSerial.print("  OK reg 0x"); USBSerial.print(reg, HEX);
      USBSerial.print(" = 0x"); USBSerial.println(val, HEX);
    } else {
      USBSerial.print("  ERR reg 0x"); USBSerial.print(reg, HEX);
      USBSerial.print(" w=0x"); USBSerial.print(val, HEX);
      USBSerial.print(" r=0x"); USBSerial.println(rb, HEX);
    }
  }
}

// ============================================================
// ES7210 初始化
// ============================================================
void es7210_init() {
  USBSerial.println("\n=== ES7210 Init ===");

  esWriteCheck(REG00_RESET, 0xFF); delay(30);
  esWriteCheck(REG00_RESET, 0x32);
  USBSerial.println("  Step 1: Reset");

  esWriteCheck(REG09_TIME_CTRL0, 0x30);
  esWriteCheck(REG0A_TIME_CTRL1, 0x30);
  USBSerial.println("  Step 2: Timing");

  esWriteCheck(REG23_ADC12_HPF1, 0x2A);
  esWriteCheck(REG22_ADC12_HPF2, 0x0A);
  USBSerial.println("  Step 3: HPF");

  esWriteCheck(REG11_SDP_INTERFACE1, 0x60);  // 16-bit I2S
  esWriteCheck(REG12_SDP_INTERFACE2, 0x00);  // TDM=OFF
  USBSerial.println("  Step 4: I2S 16bit");

  esWriteCheck(REG40_ANALOG, 0xC3);
  USBSerial.println("  Step 5: Analog");

  esWriteCheck(REG41_MIC12_BIAS, 0x70);      // 2.87V
  USBSerial.println("  Step 6: MIC bias");

  esWriteCheck(REG43_MIC1_GAIN, 0x1A);       // 30dB
  esWriteCheck(REG44_MIC2_GAIN, 0x1A);
  USBSerial.println("  Step 7: Gain 30dB");

  esWriteCheck(REG47_MIC1_POWER, 0x08);
  esWriteCheck(REG48_MIC2_POWER, 0x08);
  USBSerial.println("  Step 8: MIC power");

  // Clock: 16kHz, MCLK=4.096MHz
  esWriteCheck(REG02_MAINCLK,    0xC1);
  esWriteCheck(REG04_LRCK_DIVH,  0x01);
  esWriteCheck(REG05_LRCK_DIVL,  0x00);
  esWriteCheck(REG07_OSR,        0x20);
  esWriteCheck(REG06_POWER_DOWN, 0x04);
  USBSerial.println("  Step 9: Clock 16k");

  esWriteCheck(REG4B_MIC12_PWR, 0x0F);  // Bias+ADC+PGA on
  USBSerial.println("  Step 10: ADC power");

  esWriteCheck(REG00_RESET, 0x71);
  esWriteCheck(REG00_RESET, 0x41);
  USBSerial.println("  ES7210 enabled");
}

// ============================================================
// 构建 WAV 文件头（44 字节到 buf，不依赖文件系统）
// ============================================================
void buildWavHeader(uint8_t *buf, uint32_t dataSize) {
  uint32_t sampleRate = SAMPLE_RATE;
  uint16_t ch = CHANNELS;
  uint16_t bits = 16;
  uint32_t byteRate = sampleRate * ch * (bits / 8);
  uint32_t chunkSize = 36 + dataSize;
  uint32_t fmtSize = 16;
  uint16_t audioFmt = 1;
  uint16_t blockAlign = ch * (bits / 8);

  memset(buf, 0, 44);
  memcpy(buf,      "RIFF", 4);
  memcpy(buf + 4,  &chunkSize, 4);
  memcpy(buf + 8,  "WAVEfmt ", 8);
  memcpy(buf + 16, &fmtSize, 4);
  memcpy(buf + 20, &audioFmt, 2);
  memcpy(buf + 22, &ch, 2);
  memcpy(buf + 24, &sampleRate, 4);
  memcpy(buf + 28, &byteRate, 4);
  memcpy(buf + 32, &blockAlign, 2);
  memcpy(buf + 34, &bits, 2);
  memcpy(buf + 36, "data", 4);
  memcpy(buf + 40, &dataSize, 4);
}

// ============================================================
// 录音 5 秒 → buffer
// ============================================================
bool record5s() {
  USBSerial.println("\n+-----------------------------------+");
  USBSerial.println("|  🔴 RECORDING - 5 seconds         |");
  USBSerial.println("|  Please speak into the MIC now!   |");
  USBSerial.println("+-----------------------------------+");

  i2s.setPins(I2S_BCK, I2S_WS, -1, I2S_DIN, I2S_MCK);
  if (!i2s.begin(I2S_MODE_STD, SAMPLE_RATE, I2S_DATA_BIT_WIDTH_16BIT,
                 I2S_SLOT_MODE_STEREO, I2S_STD_SLOT_RIGHT)) {
    USBSerial.println("  [ERROR] I2S RX init failed!");
    return false;
  }

  if (!recBuf) recBuf = (int16_t *)malloc(BUF_BYTES);
  if (!recBuf) {
    USBSerial.println("  [ERROR] Memory alloc failed!");
    return false;
  }

  int32_t collected = 0;
  int32_t total = BUF_SAMPLES;
  int16_t pair[2];
  unsigned long start = millis();
  int lastSec = -1;

  while (collected < total) {
    size_t n = i2s.readBytes((char *)pair, sizeof(pair));
    if (n == sizeof(pair)) {
      recBuf[collected++] = pair[1];  // 只取右声道 (MIC2)
    }
    // 每秒打印倒计时
    int sec = collected / SAMPLE_RATE;
    if (sec != lastSec) {
      lastSec = sec;
      USBSerial.print("  ... "); USBSerial.print(RECORD_SEC - sec);
      USBSerial.println("s remaining");
    }
    if (millis() - start > (RECORD_SEC + 2) * 1000) break;
  }

  i2s.end();
  g_samples = collected;
  USBSerial.print("  [OK] Recorded ");
  USBSerial.print(collected);
  USBSerial.print(" samples (");
  USBSerial.print((float)collected / SAMPLE_RATE);
  USBSerial.println("s)");
  return collected > 0;
}

// ============================================================
// 保存 WAV 到 LittleFS
// ============================================================
bool saveWav() {
  if (!recBuf || g_samples <= 0) return false;
  USBSerial.println("\n=== Save WAV ===");

  File f = LittleFS.open(WAV_PATH, FILE_WRITE);
  if (!f) {
    USBSerial.println("  Cannot open file! LittleFS mounted?");
    return false;
  }

  uint32_t dataSize = g_samples * 2;
  uint8_t header[44];
  buildWavHeader(header, dataSize);
  f.write(header, 44);
  f.write((uint8_t *)recBuf, dataSize);
  f.close();
  g_hasFlash = true;

  USBSerial.print("  Saved "); USBSerial.print(dataSize + 44);
  USBSerial.println(" bytes to " WAV_PATH);
  return true;
}

// ============================================================
// 从 LittleFS 加载 WAV
// ============================================================
bool loadWav() {
  USBSerial.println("\n=== Load WAV ===");

  File f = LittleFS.open(WAV_PATH, FILE_READ);
  if (!f) {
    USBSerial.println("  No saved recording found!");
    return false;
  }

  size_t size = f.size();
  USBSerial.print("  File size: "); USBSerial.println(size);

  if (size < 44) { f.close(); return false; }

  uint32_t dataSize = size - 44;
  if (!recBuf) recBuf = (int16_t *)malloc(dataSize);
  else recBuf = (int16_t *)realloc(recBuf, dataSize);
  if (!recBuf) { f.close(); return false; }
  memset(recBuf, 0, dataSize);

  f.seek(44);  // skip WAV header
  f.read((uint8_t *)recBuf, dataSize);
  f.close();
  g_samples = dataSize / 2;

  USBSerial.print("  Loaded "); USBSerial.print(dataSize);
  USBSerial.println(" bytes into RAM");
  return true;
}

// ============================================================
// ES8311 放音初始化 + 播放
// ============================================================
void playback() {
  if (!recBuf) {
    USBSerial.println("  No audio to play! Record first ('r')");
    return;
  }

  USBSerial.println("\n=== Playback ===");

  // 1. 初始化 ES8311 codec
  USBSerial.println("  Init ES8311...");
  es8311_handle_t es_handle = es8311_create(I2C_NUM_0, ES8311_ADDR);
  if (!es_handle) {
    USBSerial.println("  ES8311 create failed!");
    return;
  }

  es8311_clock_config_t es_clk = {
    .mclk_inverted = false,
    .sclk_inverted = false,
    .mclk_from_mclk_pin = true,
    .mclk_frequency = SAMPLE_RATE * 256,   // 4.096MHz
    .sample_frequency = SAMPLE_RATE
  };

  esp_err_t err = es8311_init(es_handle, &es_clk,
                               ES8311_RESOLUTION_16,
                               ES8311_RESOLUTION_16);
  if (err != ESP_OK) {
    USBSerial.print("  ES8311 init err: "); USBSerial.println(err);
    return;
  }

  es8311_voice_volume_set(es_handle, 80, NULL);
  es8311_microphone_config(es_handle, false);  // 禁用内部 MIC
  USBSerial.println("  ES8311 ready");

  // 2. 打开功放
  pinMode(PA_CTRL, OUTPUT);
  digitalWrite(PA_CTRL, HIGH);
  delay(50);

  // 3. I2S TX 模式
  i2s.setPins(I2S_BCK, I2S_WS, I2S_DOUT, -1, I2S_MCK);
  if (!i2s.begin(I2S_MODE_STD, SAMPLE_RATE, I2S_DATA_BIT_WIDTH_16BIT,
                 I2S_SLOT_MODE_MONO, I2S_STD_SLOT_LEFT)) {
    USBSerial.println("  I2S TX failed!");
    digitalWrite(PA_CTRL, LOW);
    return;
  }

  // 4. 播放（使用实际采样数 g_samples）
  USBSerial.print("  Playing "); USBSerial.print(g_samples);
  USBSerial.print(" samples [");
  int32_t pos = 0;
  int16_t buf[256];
  int lastPct = -1;

  while (pos < g_samples) {
    int chunk = min(256, (int)(g_samples - pos));
    for (int i = 0; i < chunk; i++) {
      buf[i] = recBuf[pos + i];
    }
    i2s.write((uint8_t *)buf, chunk * 2);
    pos += chunk;
    int pct = pos * 100 / g_samples;
    if (pct != lastPct && pct % 20 == 0) {
      lastPct = pct;
      USBSerial.print(".");
    }
  }

  delay(100);  // 等待最后的数据输出
  USBSerial.println("] 100%");

  // 5. 清理
  i2s.end();
  digitalWrite(PA_CTRL, LOW);
  USBSerial.println("  [OK] Playback finished");
}

// ============================================================
// 串口下载 WAV — 直接从 RAM 发送，不依赖 LittleFS
// 协议: 文本头 "SIZE:xxxxx\\n" → 二进制 WAV → 文本尾 "END"
// ============================================================
void downloadWav() {
  if (!recBuf || g_samples <= 0) {
    USBSerial.println("[ERROR] No recording in RAM! Press 'r' first.");
    return;
  }

  uint32_t dataSize = g_samples * 2;
  uint32_t fileSize = dataSize + 44;

  // 发送文本头
  USBSerial.println("\n========================================");
  USBSerial.println("  WAV DOWNLOAD START (from RAM)");
  USBSerial.print("  File size: "); USBSerial.print(fileSize);
  USBSerial.println(" bytes");
  USBSerial.print("  SIZE:"); USBSerial.println(fileSize);
  USBSerial.println("========================================");

  // 发送 WAV 头
  uint8_t header[44];
  buildWavHeader(header, dataSize);
  USBSerial.write(header, 44);

  // 发送 PCM 数据（分批避免一次 write 太大）
  int32_t sent = 0;
  while (sent < (int32_t)dataSize) {
    int chunk = min(1024, (int)(dataSize - sent));
    USBSerial.write((uint8_t *)recBuf + sent, chunk);
    sent += chunk;
  }

  // 发送文本尾
  USBSerial.println("\n========================================");
  USBSerial.println("  WAV DOWNLOAD END");
  USBSerial.println("========================================");
}

// ============================================================
// 语音检测 — I2S RX 轻量初始化（ES7210 已在 setup 配好）
// ============================================================
bool i2sRxInit() {
  i2s.end();
  i2s.setPins(I2S_BCK, I2S_WS, -1, I2S_DIN, I2S_MCK);
  if (!i2s.begin(I2S_MODE_STD, SAMPLE_RATE, I2S_DATA_BIT_WIDTH_16BIT,
                 I2S_SLOT_MODE_STEREO, I2S_STD_SLOT_RIGHT)) {
    USBSerial.println("  [ERR] I2S RX init failed!");
    return false;
  }
  g_rx_warmup_ms = millis();  // 记录切换时间，前 500ms 丢弃数据
  // 清空 I2S 缓冲区残留
  int16_t dummy[64];
  for (int i = 0; i < 5; i++) i2s.readBytes((char *)dummy, sizeof(dummy));
  g_rx_warmup_ms = millis();
  return true;
}

// ============================================================
// 读取一小段 MIC 数据，判断是否有人在说话
// ============================================================
bool detectVoice() {
  int16_t buf[DETECT_CHUNK];
  size_t n = i2s.readBytes((char *)buf, sizeof(buf));
  if (n != sizeof(buf)) return false;  // 数据不够，跳过

  int32_t peak = 0;
  for (int i = 0; i < DETECT_CHUNK; i++) {
    int32_t v = abs(buf[i]);
    if (v > peak) peak = v;
  }
  return peak > VOICE_THRESHOLD;
}

// ============================================================
// 音乐播放 — I2S TX + ES8311 初始化（24000Hz）
// ============================================================
bool i2sTxMusicInit() {
  i2s.end();

  es8311_handle_t es_handle = es8311_create(I2C_NUM_0, ES8311_ADDR);
  if (!es_handle) {
    USBSerial.println("  [ERR] ES8311 create failed!");
    return false;
  }

  es8311_clock_config_t es_clk = {
    .mclk_inverted = false,
    .sclk_inverted = false,
    .mclk_from_mclk_pin = true,
    .mclk_frequency = MUSIC_SAMPLE_RATE * 256,   // 6.144MHz
    .sample_frequency = MUSIC_SAMPLE_RATE
  };

  esp_err_t err = es8311_init(es_handle, &es_clk,
                               ES8311_RESOLUTION_16,
                               ES8311_RESOLUTION_16);
  if (err != ESP_OK) {
    USBSerial.print("  [ERR] ES8311 init err: "); USBSerial.println(err);
    return false;
  }

  es8311_voice_volume_set(es_handle, 80, NULL);
  es8311_microphone_config(es_handle, false);

  pinMode(PA_CTRL, OUTPUT);
  digitalWrite(PA_CTRL, HIGH);
  delay(50);

  i2s.setPins(I2S_BCK, I2S_WS, I2S_DOUT, -1, I2S_MCK);
  if (!i2s.begin(I2S_MODE_STD, MUSIC_SAMPLE_RATE, I2S_DATA_BIT_WIDTH_16BIT,
                 I2S_SLOT_MODE_MONO, I2S_STD_SLOT_LEFT)) {
    USBSerial.println("  [ERR] I2S TX init failed!");
    digitalWrite(PA_CTRL, LOW);
    return false;
  }
  return true;
}

// ============================================================
// 停止音乐播放，关功放
// ============================================================
void i2sTxStop() {
  i2s.end();
  digitalWrite(PA_CTRL, LOW);
}

// ============================================================
// 预生成提醒蜂鸣音（3 声 800Hz 短哔，存到 g_beep）
// ============================================================
void prepareBeep() {
  const uint32_t spb = MUSIC_SAMPLE_RATE * 300 / 1000;  // 300ms 蜂鸣
  const uint32_t spg = MUSIC_SAMPLE_RATE * 150 / 1000;  // 150ms 间隔
  const int repeat = 5;                                   // 5 声
  g_beep_samples = repeat * spb + (repeat - 1) * spg;

  g_beep = (int16_t *)malloc(g_beep_samples * 2);
  if (!g_beep) {
    USBSerial.println("  [WARN] Beep malloc FAILED!");
    return;
  }

  // 一个 800Hz 正弦周期 = 24000/800 = 30 个采样点，幅度 12000
  int16_t cycle[30];
  for (int i = 0; i < 30; i++) {
    cycle[i] = (int16_t)(12000.0f * sinf(2.0f * PI * (float)i / 30.0f));
  }

  uint32_t idx = 0;
  for (int r = 0; r < repeat; r++) {
    for (uint32_t i = 0; i < spb; i++) g_beep[idx++] = cycle[i % 30];  // 蜂鸣
    if (r < repeat - 1)
      for (uint32_t i = 0; i < spg; i++) g_beep[idx++] = 0;           // 静音间隔
  }
  USBSerial.print("  Beep tone ready: "); USBSerial.print(g_beep_samples);
  USBSerial.print(" samples ("); USBSerial.print((float)g_beep_samples / MUSIC_SAMPLE_RATE);
  USBSerial.println("s)");
}

// ============================================================
// 触摸读取 (CST816x via I2C)
// ============================================================
void readTouch() {
  int32_t fingers = cst816t->IIC_Read_Device_Value(
    cst816t->Arduino_IIC_Touch::Value_Information::TOUCH_FINGER_NUMBER);
  if (fingers > 0) {
    g_touch_x = (int16_t)cst816t->IIC_Read_Device_Value(
      cst816t->Arduino_IIC_Touch::Value_Information::TOUCH_COORDINATE_X);
    g_touch_y = (int16_t)cst816t->IIC_Read_Device_Value(
      cst816t->Arduino_IIC_Touch::Value_Information::TOUCH_COORDINATE_Y);
    g_touched = true;
  } else {
    g_touched = false;
  }
}

// ============================================================
// UI 绘制
// ============================================================
void drawButton(int idx, bool highlight) {
  Button &b = buttons[idx];
  uint16_t bg = highlight ? RGB565_WHITE : b.color;
  uint16_t fg = highlight ? b.color : RGB565_WHITE;

  gfx->fillRoundRect(b.x, b.y, b.w, b.h, 6, bg);
  gfx->drawRoundRect(b.x, b.y, b.w, b.h, 6, fg);
  gfx->setTextColor(fg);
  gfx->setTextSize(1);
  int16_t tx = b.x + 8;
  int16_t ty = b.y + (b.h - 8) / 2;
  gfx->setCursor(tx, ty);
  gfx->print(b.label);
}

void drawStatusBar() {
  // 清除状态栏区域
  gfx->fillRect(0, 0, 240, 60, RGB565_BLACK);

  gfx->setTextSize(1);
  gfx->setCursor(6, 5);
  gfx->setTextColor(RGB565_WHITE);
  gfx->print("PIR + MIC2");

  const char *state_str = "IDLE";
  uint16_t state_color = RGB565_GREEN;
  switch (g_app_state) {
    case STATE_RECORDING:  state_str = "RECORDING"; state_color = RGB565_RED;    break;
    case STATE_PLAYING:    state_str = "PLAYING";   state_color = RGB565_GREEN;  break;
    case STATE_MONITORING: state_str = "MONITORING";state_color = RGB565_ORANGE; break;
    default: break;
  }
  gfx->setCursor(130, 5);
  gfx->setTextColor(state_color);
  gfx->print("ST: "); gfx->print(state_str);

  // 第二行: 监听模式倒计时
  gfx->setCursor(6, 24);
  gfx->setTextColor(RGB565_WHITE);
  if (g_app_state == STATE_MONITORING) {
    uint32_t elapsed = (millis() - g_monitor_start) / 1000;
    int32_t remain = REMINDER_SEC - (int32_t)elapsed;
    if (remain < 0) remain = 0;
    gfx->print("Timer: "); gfx->print(remain); gfx->print("s  ");
    if (g_j_received) { gfx->setTextColor(RGB565_GREEN); gfx->print("(j OK)"); }
    else              { gfx->setTextColor(RGB565_YELLOW); gfx->print("(wait j)"); }

    if (g_playing) {
      gfx->setCursor(130, 24);
      gfx->setTextColor(RGB565_CYAN);
      gfx->print("Music...");
    }
    drawPirStatusLine();
  } else if (g_app_state == STATE_RECORDING) {
    gfx->print("Rec... "); gfx->print(g_rec.pos * 100 / BUF_SAMPLES); gfx->print("%");
    drawPirStatusLine();
  } else if (g_app_state == STATE_PLAYING) {
    gfx->print("Playing...");
    drawPirStatusLine();
  } else {
    drawPirStatusLine();
  }
}

void drawFullUI() {
  gfx->fillScreen(RGB565_BLACK);
  drawStatusBar();

  // 根据状态改变按钮标签
  if (g_app_state == STATE_MONITORING) {
    buttons[3].label = "[ MON ]   Monitor ON";
    buttons[4].label = "[ STOP ]  J / Reset";
  } else {
    buttons[3].label = "[ MON ]   Monitor OFF";
    buttons[4].label = "[  --  ]  (disabled)";
  }

  for (int i = 0; i < NUM_BTNS; i++) {
    drawButton(i, false);
  }
}

// ============================================================
// 触摸事件分发
// ============================================================
void handleTouch() {
  if (!g_touched) { g_touch_was_down = false; return; }
  if (g_touch_was_down) return;  // 等手指抬起再响应
  g_touch_was_down = true;

  for (int i = 0; i < NUM_BTNS; i++) {
    Button &b = buttons[i];
    if (g_touch_x >= b.x && g_touch_x <= b.x + b.w &&
        g_touch_y >= b.y && g_touch_y <= b.y + b.h) {
      // 高亮反馈
      drawButton(i, true);
      delay(100);
      drawButton(i, false);

      // 分发动作
      switch (i) {
        case 0: // REC
          if (g_app_state != STATE_MONITORING) {
            g_rec.active = true;
            g_rec.pos = 0;
            g_rec.start_ms = millis();
            g_rec.last_sec = -1;
            g_app_state = STATE_RECORDING;
            // 启动 I2S RX
            i2s.setPins(I2S_BCK, I2S_WS, -1, I2S_DIN, I2S_MCK);
            i2s.begin(I2S_MODE_STD, SAMPLE_RATE, I2S_DATA_BIT_WIDTH_16BIT,
                      I2S_SLOT_MODE_STEREO, I2S_STD_SLOT_RIGHT);
            if (!recBuf) recBuf = (int16_t *)malloc(BUF_BYTES);
            g_samples = 0;
            g_hasFlash = false;
            drawFullUI();
          }
          return;
        case 1: // PLAY
          if (g_app_state != STATE_MONITORING && recBuf && g_samples > 0) {
            g_play_pcm.active = true;
            g_play_pcm.codec_ready = false;
            g_play_pcm.pos = 0;
            g_play_pcm.last_pct = -1;
            g_app_state = STATE_PLAYING;
            drawFullUI();
          }
          return;
        case 2: // DOWNLOAD
          if (g_app_state != STATE_MONITORING) {
            downloadWav();
            drawFullUI();
          }
          return;
        case 3: // MONITOR TOGGLE
          if (g_app_state == STATE_MONITORING) {
            // 退出监听
            g_monitoring = false;
            if (g_playing) { g_playing = false; i2sTxStop(); }
            g_rx_ready = false;
            i2s.end();
            g_app_state = STATE_IDLE;
          } else {
            // 进入监听
            g_monitoring = true;
            g_monitor_start = millis();
            g_j_received = false;
            g_playing = false;
            g_rx_ready = i2sRxInit();
            g_app_state = STATE_MONITORING;
          }
          drawFullUI();
          return;
        case 4: // STOP/J (only in monitoring mode)
          if (g_app_state == STATE_MONITORING) {
            g_j_received = true;
            g_monitor_start = millis();
            if (g_playing) { i2sTxStop(); g_rx_ready = i2sRxInit(); g_playing = false; }
            drawStatusBar();
          }
          return;
      }
    }
  }
}

// ============================================================
// 非阻塞录音 tick（loop() 每周期调用）
// ============================================================
void recTick() {
  if (!g_rec.active) return;

  int16_t pair[2];
  int batch = 64;
  int n = 0;
  while (n < batch && g_rec.pos < BUF_SAMPLES) {
    size_t rd = i2s.readBytes((char *)pair, sizeof(pair));
    if (rd == sizeof(pair)) { recBuf[g_rec.pos++] = pair[1]; n++; }
    else break;
  }
  uint32_t elapsed = (millis() - g_rec.start_ms) / 1000;
  int sec = (int)elapsed;
  if (sec != g_rec.last_sec) { g_rec.last_sec = sec; drawStatusBar(); }

  if (g_rec.pos >= BUF_SAMPLES || elapsed >= RECORD_SEC) {
    i2s.end();
    g_samples = g_rec.pos;
    g_rec.active = false;
    g_app_state = STATE_IDLE;
    // 自动保存 + 自动回放
    saveWav();
    g_play_pcm.active = true;
    g_play_pcm.codec_ready = false;
    g_play_pcm.pos = 0;
    g_play_pcm.last_pct = -1;
    g_app_state = STATE_PLAYING;
    drawFullUI();
  }
}

// ============================================================
// 非阻塞回放 tick（loop() 每周期调用）
// ============================================================
void playTick() {
  if (!g_play_pcm.active) return;

  if (!g_play_pcm.codec_ready) {
    // 初始化 ES8311 + I2S TX
    es8311_handle_t es_handle = es8311_create(I2C_NUM_0, ES8311_ADDR);
    if (!es_handle) { g_play_pcm.active = false; g_app_state = STATE_IDLE; drawFullUI(); return; }
    es8311_clock_config_t es_clk = {
      .mclk_inverted = false, .sclk_inverted = false,
      .mclk_from_mclk_pin = true,
      .mclk_frequency = SAMPLE_RATE * 256,
      .sample_frequency = SAMPLE_RATE
    };
    es8311_init(es_handle, &es_clk, ES8311_RESOLUTION_16, ES8311_RESOLUTION_16);
    es8311_voice_volume_set(es_handle, 80, NULL);
    es8311_microphone_config(es_handle, false);
    pinMode(PA_CTRL, OUTPUT);
    digitalWrite(PA_CTRL, HIGH);
    delay(50);
    i2s.setPins(I2S_BCK, I2S_WS, I2S_DOUT, -1, I2S_MCK);
    i2s.begin(I2S_MODE_STD, SAMPLE_RATE, I2S_DATA_BIT_WIDTH_16BIT,
              I2S_SLOT_MODE_MONO, I2S_STD_SLOT_LEFT);
    g_play_pcm.codec_ready = true;
    g_play_pcm.pos = 0;
  }

  int32_t remaining = g_samples - g_play_pcm.pos;
  if (remaining > 0 && g_play_pcm.pos < BUF_SAMPLES) {
    int chunk = (remaining < 256) ? remaining : 256;
    int16_t buf[256];
    for (int i = 0; i < chunk; i++) buf[i] = recBuf[g_play_pcm.pos + i];
    i2s.write((uint8_t *)buf, chunk * 2);
    g_play_pcm.pos += chunk;
    int pct = g_play_pcm.pos * 100 / g_samples;
    if (pct != g_play_pcm.last_pct) { g_play_pcm.last_pct = pct; drawStatusBar(); }
  } else {
    // 播放完毕
    delay(100);
    i2s.end();
    digitalWrite(PA_CTRL, LOW);
    g_play_pcm.active = false;
    g_app_state = STATE_IDLE;
    drawFullUI();
  }
}

// ── 串口命令处理（触摸和串口共用）───────────────────────
void serialCmd(char cmd) {
  switch (cmd) {
    case 'r':
      if (g_app_state != STATE_IDLE) break;  // 忙碌中忽略
      g_rec.active = true; g_rec.pos = 0; g_rec.start_ms = millis(); g_rec.last_sec = -1;
      g_app_state = STATE_RECORDING;
      i2s.setPins(I2S_BCK, I2S_WS, -1, I2S_DIN, I2S_MCK);
      i2s.begin(I2S_MODE_STD, SAMPLE_RATE, I2S_DATA_BIT_WIDTH_16BIT,
                I2S_SLOT_MODE_STEREO, I2S_STD_SLOT_RIGHT);
      if (!recBuf) recBuf = (int16_t *)malloc(BUF_BYTES);
      g_samples = 0; g_hasFlash = false;
      drawFullUI();
      break;
    case 'p':
      if (g_app_state != STATE_IDLE || !recBuf || g_samples <= 0) break;
      g_play_pcm.active = true; g_play_pcm.codec_ready = false;
      g_play_pcm.pos = 0; g_play_pcm.last_pct = -1;
      g_app_state = STATE_PLAYING;
      drawFullUI();
      break;
    case 'd':
      if (g_app_state == STATE_MONITORING) break;
      downloadWav();
      break;
    case 'h':
      if (g_monitoring) {
        g_monitoring = false; if (g_playing) { g_playing = false; i2sTxStop(); }
        g_rx_ready = false; i2s.end(); g_app_state = STATE_IDLE;
      } else {
        if (g_app_state != STATE_IDLE) break;
        g_monitoring = true; g_monitor_start = millis(); g_j_received = false;
        g_playing = false; g_rx_ready = i2sRxInit(); g_app_state = STATE_MONITORING;
      }
      drawFullUI();
      break;
    case 'j':
      if (g_monitoring) {
        g_j_received = true; g_monitor_start = millis();
        if (g_playing) { i2sTxStop(); g_rx_ready = i2sRxInit(); g_playing = false; }
        drawStatusBar();
      }
      break;
  }
}

// ============================================================
// SETUP
// ============================================================
void setup() {
  USBSerial.begin(115200);
  delay(1500);
  USBSerial.println("[BOOT] USBSerial ready (115200, use USB COM port)");

  pirBootMs = millis();
  pinMode(PIR_PIN, INPUT_PULLDOWN);
  nightLightInit();
  nightLightSet(false, 0);

  Wire.begin(I2C_SDA, I2C_SCL);
  delay(500);

  USBSerial.println("\n========================================");
  USBSerial.println("  PIR Night Light + MIC2 Recorder");
  USBSerial.println("========================================");
  USBSerial.printf("PIR: GPIO%d, Light: %s\n", PIR_PIN,
#if USE_LCD_BACKLIGHT_AS_LIGHT
                   "LCD backlight");
#else
                   "GPIO18 PWM");
#endif

  // [1] I2C 扫描
  USBSerial.println("\n--- I2C Scan ---");
  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      USBSerial.print("  Device @ 0x"); USBSerial.println(addr, HEX);
    }
  }

  // [2] 电源
  USBSerial.println("\n--- AXP2101 Power ---");
  writeReg(AXP2101_ADDR, 0x90, 0xBF);
  writeReg(AXP2101_ADDR, 0x92, 0x1C);  // ALDO2 = 3.3V
  writeReg(AXP2101_ADDR, 0x93, 0x1C);  // ALDO3 = 3.3V
  delay(100);
  USBSerial.println("  Power ON");

  // [3] ES7210 初始化
  es7210_init();

  // [4] LittleFS 挂载 (用于存 WAV)
  USBSerial.println("\n--- LittleFS Mount ---");
  if (LittleFS.begin(true)) {
    USBSerial.print("  LittleFS OK, free: ");
    USBSerial.print(LittleFS.totalBytes() / 1024);
    USBSerial.println(" KB");
  } else {
    USBSerial.println("  LittleFS FAILED (recording will be RAM-only)");
  }

  // [5] 预生成提醒蜂鸣音
  prepareBeep();

  // [6] 显示 & 触摸初始化
  USBSerial.println("\n--- Display & Touch Init ---");
  gfx->begin();
  gfx->fillScreen(RGB565_BLACK);

  while (cst816t->begin() == false) {
    USBSerial.println("  Touch init fail, retry...");
    delay(1000);
  }
  cst816t->IIC_Write_Device_State(
    cst816t->Arduino_IIC_Touch::Device::TOUCH_DEVICE_INTERRUPT_MODE,
    cst816t->Arduino_IIC_Touch::Device_Mode::TOUCH_DEVICE_INTERRUPT_PERIODIC);
  USBSerial.println("  Display & Touch OK");

  drawFullUI();
  drawPirStatusLine();

  USBSerial.println("\n========================================");
  USBSerial.println("  PIR runs in background (warmup 30s)");
  USBSerial.println("  Touch buttons / serial r p d h j");
  USBSerial.println("========================================");
  USBSerial.println("\n>>> Ready.\n");
}

// ============================================================
// LOOP
// ============================================================
void loop() {
  // ── 0. PIR 小夜灯（后台，不阻塞录音/监听）──────────────
  updatePirLogic();

  // ── 1. 串口命令（保留作为备选）────────────────────────
  if (USBSerial.available()) {
    char cmd = USBSerial.read();
    while (USBSerial.available()) USBSerial.read();
    serialCmd(cmd);
  }

  // ── 2. 触摸轮询 ──────────────────────────────────────
  if (millis() - g_touch_last_ms > 30) {  // ~30Hz 轮询
    g_touch_last_ms = millis();
    readTouch();
    handleTouch();
  }

  // ── 3. 状态机调度 ────────────────────────────────────
  switch (g_app_state) {
    case STATE_RECORDING:
      recTick();
      break;
    case STATE_PLAYING:
      playTick();
      break;
    case STATE_MONITORING:
      {
        uint32_t now = millis();

        if (g_playing) {
          // 非阻塞播放音乐
          int32_t remaining = (int32_t)(g_play_end - g_play_pos);
          if (remaining > 0) {
            int chunk = (remaining < 256) ? remaining : 256;
            i2s.write((uint8_t *)&g_play_src[g_play_pos], chunk * 2);
            g_play_pos += chunk;
          } else {
            i2sTxStop();
            g_rx_ready = i2sRxInit();
            g_playing = false;
            drawStatusBar();
          }
        } else {
          // 语音检测（预热 500ms 防假触发）
          if (g_rx_ready && (millis() - g_rx_warmup_ms > 500) && detectVoice()) {
            if (i2sTxMusicInit()) {
              g_playing = true;
              g_play_src = (const int16_t *)audio_data;
              g_play_pos = 0;
              g_play_end = (AUDIO_SAMPLES < MUSIC_SAMPLE_RATE * MUSIC_PLAY_SEC)
                           ? AUDIO_SAMPLES
                           : MUSIC_SAMPLE_RATE * MUSIC_PLAY_SEC;
              g_rx_ready = false;
              drawStatusBar();
            }
          }
        }

        // 1 分钟超时检查
        if (now - g_monitor_start >= (uint32_t)(REMINDER_SEC * 1000UL)) {
          if (!g_j_received) {
            if (g_playing) { i2sTxStop(); }
            if (i2sTxMusicInit()) {
              g_playing = true;
              g_play_src = (const int16_t *)audio_data;
              g_play_pos = 0;
              g_play_end = (AUDIO_SAMPLES < MUSIC_SAMPLE_RATE * MUSIC_PLAY_SEC)
                           ? AUDIO_SAMPLES
                           : MUSIC_SAMPLE_RATE * MUSIC_PLAY_SEC;
              g_rx_ready = false;
            }
          }
          g_monitor_start = now;
          g_j_received = false;
          drawStatusBar();
        }
      }
      break;
    default:
      break;
  }

  // ── 4. 定时刷新状态栏 ────────────────────────────────
  static uint32_t last_status_update = 0;
  if (millis() - last_status_update > 1000) {
    last_status_update = millis();
    if (g_app_state == STATE_MONITORING || g_app_state == STATE_RECORDING) {
      drawStatusBar();
    }
  }

  delay(5);
}