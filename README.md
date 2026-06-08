本文档说明 09_pir_night_mic.ino 程序的全部功能。该程序将「人体红外小夜灯」与「板载麦克风录音系统」合并，运行在微雪 ESP32-C6-Touch-LCD-1.83 开发板上。
一、PIR 人体感应 + 小夜灯（后台自动运行）
功能	说明
人体检测	HC-SR501 接 GPIO16 (U0TXD)，带去抖处理
上电预热	默认 30 秒稳定期，期间不触发任何动作
亮灯	检测到人体后，小夜灯自动打开
延时熄灯	人离开后保持 60 秒再熄灯
亮灯方式	默认用屏幕背光演示；可改为 GPIO18 外接 LED
自动联动 Monitor	有人 → 自动进入监听；无人超时 → 自动退出监听

状态栏第三行实时显示：PIR:Motion/Idle、Light:ON/OFF、预热/保持倒计时。
二、MIC2 录音 / 回放
功能	说明
录音	板载 MIC2，16kHz 单声道，录 5 秒
自动保存	录完写入 Flash（LittleFS）为 /rec.wav
自动回放	录完自动播放一遍
手动回放	触摸 [ PLAY ] 或串口命令 p
非阻塞设计	录音/播放不卡死主循环，屏幕有进度显示

三、WAV 下载
触摸 [ DOWN ] 或串口命令 d，通过 USB 串口将录音以 WAV 格式发送到电脑。
传输协议：SIZE:文件大小 → 二进制 WAV 数据 → END
四、Monitor 语音监听模式
进入方式
• PIR 检测到人体（自动进入）
• 触摸 [ MON ] 或串口命令 h（手动进入）
进入后的功能
功能	说明
实时听麦克风	持续读取 MIC 数据
语音触发播放	检测到人说话（音量超阈值）→ 播放 music.h 里的音乐，最长 15 秒
60 秒超时提醒	每 60 秒若没收到确认 → 自动播放提醒音乐
重置计时	触摸 [ STOP ] 或串口命令 j，表示"已处理"，重新计时

退出方式
• PIR 无人 60 秒后自动退出
• 再按 [ MON ] 或串口命令 h 手动退出
五、触摸屏 UI
屏幕上有 5 个触摸按钮：
按钮	功能
[ REC ]	录音 5 秒
[ PLAY ]	回放上次录音
[ DOWN ]	下载 WAV 到电脑
[ MON ]	开关监听模式
[ STOP ]	监听模式下重置计时（等同 j）

顶部状态栏显示：当前模式（IDLE / RECORDING / PLAYING / MONITORING）、PIR 状态、倒计时等。
六、串口调试（USBSerial，115200）
命令	功能
r	开始录音
p	回放
d	下载 WAV
h	开关 Monitor
j	Monitor 模式下重置计时

七、硬件初始化（上电自动完成）
• AXP2101 电源管理（给音频/外设供电）
• ES7210 录音芯片初始化
• ES8311 放音芯片初始化
• I2S 音频通路配置
• ST7789 液晶屏 + CST816 触摸初始化
• LittleFS 文件系统挂载
八、整体工作流程
1. 上电 → PIR 预热 30 秒
2. 检测到人体 → 亮灯 + 自动进入 Monitor 监听模式
3. Monitor 模式下持续监听麦克风
4. 检测到人说话 → 播放音乐（最长 15 秒）
5. 每 60 秒未按 STOP/j → 播放超时提醒音乐
6. 人体离开 60 秒 → 熄灯 + 退出 Monitor
7. 待机时可手动录音、回放、开关 Monitor
九、可调参数（代码顶部宏定义）
宏名称	默认值	含义
PIR_WARMUP_MS	30000	PIR 预热时间（毫秒）
LIGHT_HOLD_MS	60000	人走后亮灯保持时间（毫秒）
USE_LCD_BACKLIGHT_AS_LIGHT	1	1=背光演示小夜灯；0=GPIO18 外接 LED
UI_BACKLIGHT_MIN	40	背光演示时熄灯后最低亮度（保证 UI 可读）
VOICE_THRESHOLD	2000	语音检测灵敏度（16bit 幅值）
REMINDER_SEC	60	Monitor 超时提醒间隔（秒）
MUSIC_PLAY_SEC	15	每次触发播放音乐时长（秒）
RECORD_SEC	5	录音时长（秒）
NIGHT_LIGHT_BRIGHT	80	小夜灯亮度（0~255）

十、硬件接线摘要
PIR 传感器（扩展口 OUT）
HC-SR501	连接
VCC	VCC3V3（3.3V）
GND	GND
OUT	U0TXD（GPIO16）

小夜灯 LED（可选，GPIO18 飞线）
接法	接线
小功率 LED	GPIO18 → 330Ω → LED+ → LED- → GND
大功率 LED	GPIO18 → N-MOS Gate；LED 经限流接电源，LED- → Drain，Source → GND

十一、Arduino IDE 设置
• 板型：ESP32-C6 Dev Module
• USB CDC On Boot：Enabled
• 串口监视器波特率：115200
• 上传端口：USB JTAG/serial
• 依赖库：GFX_Library_for_Arduino 等（见项目 libraries 目录）
