# 09_pir_night_mic — PIR 感应小夜灯 + MIC2 录音/监听

合并 **08_pir_night_light** 与 **esp_mic_fixed**，在同一块 ESP32-C6-Touch-LCD-1.83 上同时运行：

- **PIR**：HC-SR501 人体检测 → 自动亮/灭小夜灯（后台运行，不阻塞录音）
- **MIC2**：触摸录音 5s、回放、下载 WAV、语音监听模式

## 接线

| 模块 | 连接 |
|------|------|
| HC-SR501 VCC | 扩展口 **VCC3V3** |
| HC-SR501 GND | **GND** |
| HC-SR501 OUT | **U0RXD (GPIO17)** |
| 小夜灯 MOSFET Gate | **GPIO18**（可选，需飞线） |

勿占用 GPIO7/8（I2C）、GPIO12/13（USB）。

## 小夜灯模式

在 `09_pir_night_mic.ino` 顶部：

```cpp
#define USE_LCD_BACKLIGHT_AS_LIGHT  1   // 1=用屏幕背光演示；0=GPIO18 外接 LED
```

- **演示模式 (1)**：检测到人体时背光变亮，离开后保持 60s 再降到 `UI_BACKLIGHT_MIN`（屏幕仍可读）
- **外接 LED (0)**：GPIO18 PWM 控制小夜灯，屏幕背光常亮

## Arduino IDE

1. 板型：**ESP32-C6 Dev Module**
2. 打开：`09_pir_night_mic/09_pir_night_mic.ino`
3. 库路径包含 Demo 包内 `Arduino/libraries`
4. **工具 → USB CDC On Boot → Enabled**
5. 串口监视器 **115200**（程序使用 **USBSerial/HWCDC**）

## 操作

| 方式 | 功能 |
|------|------|
| 触摸 **[ REC ]** | 录音 5 秒并自动回放 |
| 触摸 **[ PLAY ]** | 回放上次录音 |
| 触摸 **[ DOWN ]** | 串口下载 WAV |
| 触摸 **[ MON ]** | 开关语音监听模式 |
| 触摸 **[ STOP ]** | 监听模式下重置计时（等同 `j`） |
| 串口 `r/p/d/h/j` | 同上（备选） |

PIR 逻辑（与 08 相同）：

1. 上电预热 30 s（可调 `PIR_WARMUP_MS`）
2. 检测到人体 → 亮灯
3. 人体离开 → 保持 60 s 后熄灯

状态栏第三行显示 `PIR:Motion/Idle  Light:ON/OFF`。

## 调试

- 缩短 PIR 预热：`PIR_WARMUP_MS` 改为 `5000`
- 串口无输出：关闭监视器 → 上传 → 按 RST → 再开监视器 115200
- 上电应看到：`[BOOT] USBSerial ready`
