/*
 * 智能小车 · 单点测试固件  V1.0
 * 对应 car/TESTPLAN.md 的 T01~T15
 *
 * 用法：烧录 → 打开串口（115200）→ 输两位数字切换测试项 → 输 00 看菜单
 * 原则：一次只测一个模块，测完记数据，再测下一个
 *
 * 三个 env：
 *   env:car     车身端（默认），ESP-NOW 遥控
 *   env:car_ble 车身端，手机 BLE 控制（-DBLE_CONTROL=1），无需遥控板
 *   env:remote  遥控端（-DROLE_REMOTE=1），只跑摇杆
 */

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#ifndef ROLE_REMOTE
#include <Adafruit_NeoPixel.h>
#if BLE_CONTROL
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#endif
#endif

// ============================================================
// 引脚定义（与 README 3.4 冻结表一致）
// ============================================================
#define PIN_AIN1   11
#define PIN_AIN2   12
#define PIN_PWMA   13
#define PIN_BIN1   16
#define PIN_BIN2   18      // 右电机方向；2026-12-10 起 ECHO 已移到 21，不再共用
#define PIN_PWMB   45      // strap 脚，仅输出，禁止外接上拉

#define PIN_TRIG   17
#define PIN_ECHO   21      // 2026-12-10 定案：Echo 改接 21（普中 3.3V 模块直连免分压；与 BIN2=18 分开，无冲突）

#define PIN_IR_L   1
#define PIN_IR_R   10
#define PIN_IR_B   3       // 后两路并联

#define PIN_TCRT_FL 39
#define PIN_TCRT_FR 40
#define PIN_TCRT_RL 41
#define PIN_TCRT_RR 42

#define PIN_BUZZ   47
#define PIN_LED    48
#define NUM_LEDS   8       // 两块 4 位 WS2812 板级联，共 8 颗（2026-12-10 定案）
// I2C（OLED）：遥控端是经典 ESP32，GPIO15 是 strapping 脚，接 OLED 上拉可能导致上电进不了正常启动，
// 故遥控端改用经典 ESP32 默认 I2C 21/22；车端 S3 仍用 14/15（已验证，无 strapping 问题）。
#ifdef ROLE_REMOTE
#define PIN_SDA    21
#define PIN_SCL    22
#else
#define PIN_SDA    14
#define PIN_SCL    15
#endif

// 遥控端（ESP32-WROOM-32E 经典款）：34/35 是 ADC1_CH6/CH7，WiFi 开启时仍可用
// 禁用 ADC2（GPIO11~20），它和 WiFi 冲突，ESP-NOW 一开就读不到
#define PIN_VRX    34
#define PIN_VRY    35
#define PIN_SW     32

// ---- 摇杆实测标定（2026-11-16，COM7，实测值，勿改成理论值 2048）----
// 中位：VRx 1843 / VRy 1861，抖动 6~11 LSB
#define JOY_X_CENTER   1843
#define JOY_Y_CENTER   1861
// 轴向：本项目模块「前后 = VRx」「左右 = VRy」，与直觉相反，装盒时注意
// 方向：2026-12-11 摇杆模块前后方向物理对换过 → 前推 VRx 变为增大，
//       故 JOY_INVERT_THROTTLE 置 1 取反，恢复「前推 = T 正 = 前进」
#define JOY_DEADZONE   60      // 约 5% 量程，覆盖中位抖动
#define JOY_INVERT_THROTTLE  1 // 1 = 前推为负时取反（换向后需取反）
#define JOY_INVERT_STEER     1 // 实测：左推 VRy 增大，需取反才是"右为正"（已实测确认）

#ifdef ROLE_REMOTE
// 摇杆原始值 → throttle(-100..100) / steer(-100..100)
void readJoystick(int &throttle, int &steer) {
  int rx = analogRead(PIN_VRX);
  int ry = analogRead(PIN_VRY);

  // 先按「取反前的原始语义」归一化，量程按原始偏差的符号选，最后再取反符号。
  // 之前先取反再选量程，导致前推提前饱和（怎么推都全速）、后拉永远到不了 −100。
  int traw = JOY_X_CENTER - rx;   // 取反前语义：前推(rx 减小)为正
  int sraw = ry - JOY_Y_CENTER;   // 取反前语义：右推(ry 增大)为正

  int tRange = (traw >= 0) ? JOY_X_CENTER : (4095 - JOY_X_CENTER);
  int sRange = (sraw >= 0) ? (4095 - JOY_Y_CENTER) : JOY_Y_CENTER;

  int t = (abs(traw) < JOY_DEADZONE) ? 0 : constrain(traw * 100 / tRange, -100, 100);
  int s = (abs(sraw) < JOY_DEADZONE) ? 0 : constrain(sraw * 100 / sRange, -100, 100);

#if JOY_INVERT_THROTTLE
  t = -t;
#endif
#if JOY_INVERT_STEER
  s = -s;
#endif

  throttle = t;
  steer    = s;
}
#endif

// ============================================================
// ESP-NOW 遥控链路（2026-12-10 新增）
//   遥控端(ROLE_REMOTE)：每 50ms 广播一包 throttle/steer/sw
//   车身端(默认)       ：case 40 接收并驱动，失联 500ms 自动停车
//   广播地址 + magic 校验：免交叉写 MAC，两台上电即通；靠 magic 过滤陌生包
// ============================================================
// ★★★ 遥控驾驶定案参数区 —— 2026-12-11 实车验证通过，已固化，勿动 ★★★
//
// 【重要】以下数值经过实车反复验证，当前是唯一正确组合。
//  除非重新改动电机动力线 / 摇杆信号线的硬件接法，否则不要改任何一个宏。
//  改错任意一个，都会重现「左右反向打转 / 前后颠倒 / 跑偏」等老问题。
//
// 【完整方向链】摇杆意图 → 电机动作（方向约定只在这一处）
//   VRx/VRy ADC → 分侧量程归一化 → JOY_INVERT 取反 → ESP-NOW 发包
//   → 车端收包 → applyDrive: ×70%上限 → RC_DRIVE_INVERT 取反
//   → 差速(左=T+S, 右=T−S, S>0=右转) → TRIM 补偿 → MOTOR_INVERT → TB6612 → 四轮
//
// 【车速控制】比例控制，无离散档位：
//   轻推=慢，推到底=快；RC_PWM_CAP=70 是推到底时的占空比上限。
//   倒车 = 向后拉杆（走同一条比例链），无需单独切换倒挡。
//
// 【最终锁定值】
//   遥控端 env:remote : JOY_INVERT_THROTTLE=1, JOY_INVERT_STEER=1, 死区=60
//   ESP-NOW           : magic=0x5243, ch=1, 20Hz, 失联 500ms 停车
//   车端 driver       : RC_DRIVE_INVERT_T=0, RC_DRIVE_INVERT_S=0
//                       MOTOR_L_INVERT=0, MOTOR_R_INVERT=0
//                       TRIM_L_PM=1000, TRIM_R_PM=1000（直行 4m 偏左<10cm，不补）
//   PWM               : 20kHz / 10 bit（11bit 在 S3 上分频失败会静默不转）
//   灯语              : 按摇杆意图——前绿/后红常亮，左黄/右青 250ms 闪，中位灭
//   安全              : 上电回中保护 + 失联500ms停车 + 防坠(TCRT任一悬空停车)（三级）
//   注：SW 已于 12-16 由急停改为 手动40/自动42 模式切换，不再是急停
// ============================================================
#define RC_MAGIC      0x5243          // 'RC'，包合法性校验，防串扰
#define RC_CHANNEL    1               // 两端固定同一 WiFi 信道
#define RC_SEND_MS    50              // 发送周期 50ms = 20Hz
#define RC_TIMEOUT_MS 500             // 车端失联超时：500ms 无包 → 停车
#define RC_PWM_CAP    70              // 遥控最大占空比上限 70%（留余量，保护电机/齿轮）
#define IR_AVOID_BRAKE 1              // 前方避障总开关：前进遇障自动停车（当前仅超声波；前红外模块已拆）
#define US_BRAKE_CM   30              // 超声波正前方刹车距离 cm（可调 25~40，越大越早停）
#define US_SAMPLE_MS  120             // 超声波避障采样周期 ms（低频，避免 pulseIn 阻塞驾驶）
// ---- 自动避障模式（testId=42，SW 下降沿切换）----
#define AUTO_CRUISE_DUTY 40           // 巡航占空比 %（真实 PWM 占空比，经 dutyToIntent 换算）
#define AUTO_REV_DUTY    35           // 后退占空比 %
#define AUTO_TURN_DUTY   35           // 原地右转占空比 %
#define AUTO_REVERSE_MS  800          // 遇障后退时长 ms（给转向留空间，可调）
#define AUTO_TURN_MS     800          // 原地右转时长 ms（控制绕行角度，可调）
// 输出方向修正（2026-12-11 实测「前后、左右都反」后加入）：只作用于遥控驾驶，
// 不影响 04~11 等定 PWM 测试项。摇杆端不取反，保证「前推=绿灯」的灯语语义不变。
// 某一路单独反的时候，只把对应的一个改回 0 即可。
// 2026-12-11 定案：用户重插左侧 GPIO 线后硬件左右对称（MOTOR_L_INVERT=0），
// 实测四轮同向、前推=整车后退。前后、左右两个取反开关都是旧接法时加的，
// 现在必须同时关闭，四个方向才正确：
//   前推→四轮前  后拉→四轮后  右推→左前右后(右转)  左推→左后右前(左转)
#define RC_DRIVE_INVERT_T  0          // 前后：0 = 前推前进
#define RC_DRIVE_INVERT_S  0          // 左右：0 = 右推右转
// 直行跑偏补偿（千分比，1000 = 不补偿，步进 1 = 0.1%）：
// 哪一侧走得快就把那一侧调小。例：车往左偏（左轮慢）→ TRIM_R_PM 调到 995
// 2026-12-11：之前的 4m/150mm 数据是在「左右反向打转」状态下测的，全部作废。
// 两侧归 1000（不补偿），等左右同向修复后重测直行，再用真实数据定补偿。
#define TRIM_L_PM     1000
#define TRIM_R_PM     1000
// OLED 对象：两端共用（车端测试页 / 遥控端状态页）。提前声明，供后续显示函数引用。
Adafruit_SSD1306 oled(128, 64, &Wire, -1);

// 脱机自测（0 = 关闭）：设为测试编号时，车端上电后亮蓝灯 5 秒（留给摆车时间），
// 随后自动执行该测试项，无需电脑发命令。用于电池供电时的跑偏/起转标定。
// 测完把这里改回 0 再烧一次，恢复「上电自动进 40 遥控驾驶」。
// 也可用 platformio 环境 env:car_auto 从命令行覆盖（-D AUTO_TEST_ID=26）。
#ifndef AUTO_TEST_ID
#define AUTO_TEST_ID  0
#endif

typedef struct __attribute__((packed)) {
  uint16_t magic;                     // 0x5243
  int8_t   throttle;                  // -100..100 前为正
  int8_t   steer;                     // -100..100 右为正
  uint8_t  sw;                        // SW 键：0=按下
  uint16_t seq;                       // 包序号，用于看丢包
} RCPacket;                           // 8 字节

static const uint8_t RC_BCAST[6] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF};

#ifdef ROLE_REMOTE
// ---- 遥控端：发送 ----
volatile bool   rcSentOK = true;
uint16_t        rcSeq = 0;
uint32_t        rcTxCnt = 0, rcTxFail = 0, rcTxLastPrint = 0;
RCPacket        rcTx;

// 新版 core 回调签名：const esp_now_send_info_t*, esp_now_send_status_t
void onRcSent(const esp_now_send_info_t *info, esp_now_send_status_t status) {
  rcSentOK = (status == ESP_NOW_SEND_SUCCESS);
  rcTxCnt++;
  if (!rcSentOK) rcTxFail++;
}

void rcEspnowInit() {
  WiFi.mode(WIFI_STA);
  esp_wifi_set_channel(RC_CHANNEL, WIFI_SECOND_CHAN_NONE);
  esp_err_t e = esp_now_init();
  if (e != ESP_OK) { Serial.printf("[RC] esp_now_init 失败 err=%d\n", e); return; }
  esp_now_register_send_cb(onRcSent);
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, RC_BCAST, 6);
  peer.channel = RC_CHANNEL;
  peer.ifidx = WIFI_IF_STA;
  peer.encrypt = false;
  e = esp_now_add_peer(&peer);
  if (e != ESP_OK) Serial.printf("[RC] add_peer 失败 err=%d\n", e);
  uint8_t mac[6]; WiFi.macAddress(mac);
  Serial.printf("[RC] 发送端就绪 MAC=%02X:%02X:%02X:%02X:%02X:%02X ch=%d 20Hz\n",
                mac[0],mac[1],mac[2],mac[3],mac[4],mac[5], RC_CHANNEL);
}

// 发送一包（由 case 90 反复调用）
void rcSendTick() {
  static uint32_t last = 0;
  uint32_t now = millis();
  if (now - last < RC_SEND_MS) return;
  last = now;
  int t, s;
  readJoystick(t, s);
  rcTx.magic    = RC_MAGIC;
  rcTx.throttle = (int8_t)t;
  rcTx.steer    = (int8_t)s;
  rcTx.sw       = (uint8_t)digitalRead(PIN_SW);
  rcTx.seq      = rcSeq++;
  esp_now_send((uint8_t*)RC_BCAST, (uint8_t*)&rcTx, sizeof(rcTx));
  if (now - rcTxLastPrint >= 5000) {
    rcTxLastPrint = now;
    Serial.printf("TX T=%+4d S=%+4d SW=%d seq=%u ok=%u fail=%u\n",
                  (int)rcTx.throttle, (int)rcTx.steer, (int)rcTx.sw,
                  (unsigned)rcSeq, (unsigned)(rcTxCnt - rcTxFail), (unsigned)rcTxFail);
  }
}

// ---- 遥控端 OLED：显示「本地状态」（油门/转向/SW/发包/丢包）----
// 只显示遥控器自己就知道的信息，不依赖车端回传；真正车况需后续加反向回传链路。
// 在 case 90 里低频调用（约 5Hz），不跟 20Hz 发包一起刷，省 I2C 开销。
bool remoteOledReady = false;
void remoteOledInit() {
  remoteOledReady = oled.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  if (!remoteOledReady) {
    // 也试 0x3D，兼容部分模块
    remoteOledReady = oled.begin(SSD1306_SWITCHCAPVCC, 0x3D);
  }
  if (remoteOledReady) {
    oled.setTextColor(SSD1306_WHITE);
    oled.setTextSize(1);
    Serial.printf("[OLED] 遥控端就绪 I2C SDA=%d SCL=%d\n", PIN_SDA, PIN_SCL);
  } else {
    Serial.println("[OLED] 未检测到屏（检查 SDA=21/SCL=22 与 3.3V），发送功能不受影响");
  }
}

void remoteOledDraw() {
  if (!remoteOledReady) return;
  oled.clearDisplay();

  // 第 1 行：标题 + 急停状态
  oled.setCursor(0, 0);
  oled.println("REMOTE  V1.0");
  oled.setCursor(88, 0);
  if (rcTx.sw == 0) oled.println("E-STOP");   // SW 按下

  // 第 2 行：油门 T（前+/后−）
  oled.setCursor(0, 11);
  oled.printf("T %+4d", (int)rcTx.throttle);
  oled.setCursor(78, 11);
  if      (rcTx.throttle > 5)  oled.println("FWD");
  else if (rcTx.throttle < -5) oled.println("REV");
  else                         oled.println("MID");

  // 第 3 行：转向 S（右+/左−）
  oled.setCursor(0, 21);
  oled.printf("S %+4d", (int)rcTx.steer);
  oled.setCursor(78, 21);
  if      (rcTx.steer > 5)  oled.println("RIGHT");
  else if (rcTx.steer < -5) oled.println("LEFT");
  else                      oled.println("MID");

  // 第 4 行：发包 OK / FAIL
  oled.setCursor(0, 31);
  oled.print("TX ");
  oled.println(rcSentOK ? "OK" : "FAIL");

  // 第 5 行：丢包计数
  oled.setCursor(0, 41);
  oled.printf("FAIL %u / %u", (unsigned)rcTxFail, (unsigned)rcTxCnt);

  // 底部状态条
  oled.drawRect(0, 54, 128, 9, SSD1306_WHITE);
  if (rcTx.sw == 0) {
    oled.fillRect(1, 55, 126, 7, SSD1306_WHITE);   // 急停：整条填满
  } else {
    int barW = (abs((int)rcTx.throttle) * 126) / 100;
    int x0 = (rcTx.throttle >= 0) ? 1 : (127 - barW);
    oled.fillRect(x0, 55, barW, 7, SSD1306_WHITE); // 油门条：从中间向外
  }
  oled.display();
}
#endif // ROLE_REMOTE

// ============================================================
// PWM 兼容层（core 2.x / 3.x 写法不同）
// ============================================================
#define PWM_FREQ 20000
// 10 bit（0..1023）：20kHz 下 1 档 ≈ 0.1%，刚好能做 0.1% 级直行补偿
// （8 位时 1 档 0.39% 太粗；11 位在 20kHz 下 ledc 分频算不出来，会报 div_param=0）
#define PWM_RES  10
#define PWM_MAX  ((1 << PWM_RES) - 1)

#if ESP_ARDUINO_VERSION_MAJOR >= 3
static void pwmInit(int pin) { ledcAttach(pin, PWM_FREQ, PWM_RES); }
static void pwmOut(int pin, int duty) { ledcWrite(pin, duty); }
#else
static int pwmCh(int pin) { return pin % 16; }
static void pwmInit(int pin) { ledcSetup(pwmCh(pin), PWM_FREQ, PWM_RES); ledcAttachPin(pin, pwmCh(pin)); }
static void pwmOut(int pin, int duty) { ledcWrite(pwmCh(pin), duty); }
#endif

// 蜂鸣器（频率可调）
#if ESP_ARDUINO_VERSION_MAJOR >= 3
#define BUZZ_CH PIN_BUZZ
static void buzzInit() { ledcAttach(PIN_BUZZ, 2000, 8); }
static void buzzTone(int f) { ledcWriteTone(PIN_BUZZ, f); }
#else
#define BUZZ_CH 15
static void buzzInit() { ledcSetup(BUZZ_CH, 2000, 8); ledcAttachPin(PIN_BUZZ, BUZZ_CH); }
static void buzzTone(int f) { ledcWriteTone(BUZZ_CH, f); }
#endif

// ===== 有源蜂鸣器报警状态机（2026-12-17，非阻塞）=====
// 板载有源蜂鸣器：给电响同一个调，靠"响/停节奏"传信息；绝不用 delay 卡住驾驶循环。
//   遇障短鸣 = 响120ms 一声；失联长鸣 = 响300/停200 循环；防坠 = 响150/停150 循环。
//   优先级：失联 > 防坠 > 遇障。全部由主循环 buzzTick() 非阻塞推进。
static int      buzzAlarm    = 0;      // 0=静默 1=遇障短鸣 2=失联长鸣 3=防坠报警
static uint32_t buzzPhaseMs  = 0;      // 当前响/停段起始时刻
static bool     buzzSounding = false;  // 当前段是否在响

static void buzzResetAll() {
  buzzAlarm = 0; buzzSounding = false; buzzTone(0);
}
// 遇障短鸣：只在进入避障那一拍调用一次（边沿），失联报警中不插播
static void buzzAlertAvoid() {
  if (buzzAlarm >= 2) return;                    // 失联/防坠报警中不插播
  buzzAlarm = 1; buzzPhaseMs = millis(); buzzSounding = true; buzzTone(2000);
}
// 每拍同步失联状态：lost=true 触发/维持长鸣，false 关闭长鸣
static void buzzAlertLost(bool lost) {
  if (lost) {
    if (buzzAlarm != 2) { buzzAlarm = 2; buzzPhaseMs = millis(); buzzSounding = true; buzzTone(2000); }
  } else if (buzzAlarm == 2) {
    buzzResetAll();
  }
}
// 每拍同步防坠状态：on=true 触发/维持连续嘀嘀，false 关闭（失联优先，不被防坠覆盖）
static void buzzAlertCliff(bool on) {
  if (on) {
    if (buzzAlarm == 2) return;                  // 失联报警优先级更高
    if (buzzAlarm != 3) { buzzAlarm = 3; buzzPhaseMs = millis(); buzzSounding = true; buzzTone(2000); }
  } else if (buzzAlarm == 3) {
    buzzResetAll();
  }
}
// 主循环每拍推进节奏（非阻塞）
static void buzzTick() {
  if (buzzAlarm == 0) return;
  uint32_t now = millis();
  if (buzzAlarm == 1) {
    if (buzzSounding && now - buzzPhaseMs >= 120) buzzResetAll();          // 短鸣 120ms 结束
  } else if (buzzAlarm == 2) {
    if      (buzzSounding && now - buzzPhaseMs >= 300) { buzzTone(0); buzzSounding = false; buzzPhaseMs = now; }
    else if (!buzzSounding && now - buzzPhaseMs >= 200) { buzzTone(2000); buzzSounding = true; buzzPhaseMs = now; }
  } else if (buzzAlarm == 3) {
    if      (buzzSounding && now - buzzPhaseMs >= 150) { buzzTone(0); buzzSounding = false; buzzPhaseMs = now; }
    else if (!buzzSounding && now - buzzPhaseMs >= 150) { buzzTone(2000); buzzSounding = true; buzzPhaseMs = now; }
  }
}

// ============================================================
// 全局
// ============================================================
#ifndef ROLE_REMOTE
Adafruit_NeoPixel strip(NUM_LEDS, PIN_LED, NEO_GRB + NEO_KHZ800);
#endif

// ECHO 与右电机 BIN2 是否同脚：2026-12-10 起 ECHO=21、BIN2=18，恒为 false（无需切脚）
const bool ECHO_BIN2_CONFLICT = (PIN_ECHO == PIN_BIN2);

int  testId = 0;
uint32_t tStart = 0;
uint32_t tPhase = 0;
int  phase = 0;
String cmdBuf;

// 电机
void motorInit() {
  pinMode(PIN_AIN1, OUTPUT); pinMode(PIN_AIN2, OUTPUT);
  pinMode(PIN_BIN1, OUTPUT); pinMode(PIN_BIN2, OUTPUT);
  pwmInit(PIN_PWMA); pwmInit(PIN_PWMB);
  digitalWrite(PIN_AIN1, LOW); digitalWrite(PIN_AIN2, LOW);
  digitalWrite(PIN_BIN1, LOW); digitalWrite(PIN_BIN2, LOW);
  pwmOut(PIN_PWMA, 0); pwmOut(PIN_PWMB, 0);
}

// side: 0=左 1=右；spd: -100..100
// 电机极性软修正：1 = 该侧方向取反，等效于对调 AO1/AO2（左）或 BO1/BO2（右）
// 电机相序软修正：1 = 该侧方向取反。
// 2026-12-11 数值定案：applyDrive(100,0) 给左右同为 -700Pm。
//   L_INVERT=1 → 左+700/右-700 → 左右 IN 相反 → 原地打转（左后右前）。
//   L_INVERT=0 → 左-700/右-700 → 左右 IN 相同 → 同向直行。
// 故左侧不取反。架空从车侧面看容易有镜像错觉，判据以「放地上直行/打转」为准。
#define MOTOR_L_INVERT 0
#define MOTOR_R_INVERT 0

// 千分比输出（-1000..1000，即 0.1% 分辨率）：
// 普通测试按百分比用 setSide(±100)，直行/遥控补偿需要 0.1% 级步进才能生效
// （50% 占空比下 1% 就是一档，0.3% 的跑偏用百分比调不出来）
void setSidePm(int side, int spm) {
  if (side ? MOTOR_R_INVERT : MOTOR_L_INVERT) spm = -spm;   // 极性软修正
  int in1 = side ? PIN_BIN1 : PIN_AIN1;
  int in2 = side ? PIN_BIN2 : PIN_AIN2;
  int pwm = side ? PIN_PWMB : PIN_PWMA;

  if (spm == 0) {                       // 滑行（TB6612: IN1=IN2=0 → coast）
    digitalWrite(in1, LOW); digitalWrite(in2, LOW);
    pwmOut(pwm, 0); return;
  }
  if (spm > 0) { digitalWrite(in1, HIGH); digitalWrite(in2, LOW); }
  else         { digitalWrite(in1, LOW);  digitalWrite(in2, HIGH); }

  int duty = (abs(spm) * PWM_MAX) / 1000;
  if (duty > PWM_MAX) duty = PWM_MAX;
  pwmOut(pwm, duty);
}

void setSide(int side, int spd) { setSidePm(side, spd * 10); }

void stopAll() { setSide(0, 0); setSide(1, 0); }

// 统一驾驶输出：t=油门(>0前进)、s=转向(>0右转)，均为「摇杆意图层」。
// 遥控驾驶与直行测试共用这一条路径，保证方向约定只有一处（RC_DRIVE_INVERT + 差速 + 补偿）。
// 2026-12-11 修复：原 t26 直接给 setSidePm(±)，绕过 RC_DRIVE_INVERT，方向与遥控相反。
void applyDrive(int t, int s) {
  t = constrain(t, -100, 100);
  s = constrain(s, -100, 100);
  t = (t * RC_PWM_CAP) / 100;
  s = (s * RC_PWM_CAP) / 100;
#if RC_DRIVE_INVERT_T
  t = -t;
#endif
#if RC_DRIVE_INVERT_S
  s = -s;
#endif
  int left  = constrain(t + s, -100, 100);
  int right = constrain(t - s, -100, 100);
  int leftPm  = constrain((left  * 10 * TRIM_L_PM) / 1000, -1000, 1000);
  int rightPm = constrain((right * 10 * TRIM_R_PM) / 1000, -1000, 1000);
  setSidePm(0, leftPm);
  setSidePm(1, rightPm);
}

// ============================================================
// 传感器
// ============================================================
float readUS() {                        // 返回 mm，超时 -1
  digitalWrite(PIN_TRIG, LOW);  delayMicroseconds(3);
  digitalWrite(PIN_TRIG, HIGH); delayMicroseconds(12);
  digitalWrite(PIN_TRIG, LOW);
  unsigned long us = pulseIn(PIN_ECHO, HIGH, 25000);
  if (us == 0) return -1;
  return us / 5.82f;
}

// 避障用超声波缓存：低频采样一次，驾驶循环/OLED 共用，避免 pulseIn 反复阻塞
static float    g_avoidUsCm  = -1;      // 最近一次距离(cm)，-1=超时/无回波
static uint32_t g_avoidUsMs  = 0;
void avoidUsSample() {
  uint32_t now = millis();
  if (now - g_avoidUsMs < US_SAMPLE_MS) return;
  g_avoidUsMs = now;
  float d = readUS();
  g_avoidUsCm = (d < 0) ? -1 : d / 10.0f;   // mm → cm
}

bool mpuWrite(uint8_t reg, uint8_t v) {
  Wire.beginTransmission(0x68); Wire.write(reg); Wire.write(v);
  return Wire.endTransmission() == 0;
}

bool mpuRead(uint8_t reg, uint8_t *buf, uint8_t n) {
  Wire.beginTransmission(0x68); Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)0x68, n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

bool mpuInit() {
  uint8_t who = 0;
  if (!mpuRead(0x75, &who, 1)) return false;
  if (who != 0x68) { Serial.printf("  WHO_AM_I = 0x%02X (期望 0x68)\n", who); return false; }
  mpuWrite(0x6B, 0x00);                 // 解除睡眠
  delay(50);
  mpuWrite(0x1B, 0x00);                 // 陀螺 ±250 dps
  mpuWrite(0x1C, 0x00);                 // 加速度 ±2g
  mpuWrite(0x1A, 0x03);                 // DLPF 44Hz
  return true;
}

float gzBias = 0;                       // dps
float yawDeg = 0;
uint32_t yawLastUs = 0;
const float GYRO_LSB = 131.0f;          // ±250dps

// 读陀螺 z 轴（dps）
float readGz() {
  uint8_t b[14];
  if (!mpuRead(0x3B, b, 14)) return 0;
  int16_t gz = (int16_t)((b[12] << 8) | b[13]);
  return gz / GYRO_LSB;
}

// ============================================================
// 菜单
// ============================================================
void printMenu() {
  Serial.println();
  Serial.println("========= 单点测试固件 V1.0 =========");
  Serial.println(" 01  电源检查提示（T01）");
  Serial.println(" 02  I2C 总线扫描（T02）");
  Serial.println(" 03  OLED 显示（T02）");
  Serial.println(" 04  单电机 正/停/反 循环（T03）");
  Serial.println(" 05  单侧 PWM 手动 + / - / o 换侧（T03）");
  Serial.println(" 06  左侧点动 1s（T04）");
  Serial.println(" 07  右侧点动 1s（T04）");
  Serial.println(" 08  四轮前进 2s / 后退 2s（T04）");
  Serial.println(" 09  直行 1m 计时（T04）");
  Serial.println(" 10  PWM 阶梯扫描 10→100%（T05）");
  Serial.println(" 11  四轮定 PWM 25/50/75/100（T05）");
  Serial.println(" 12  超声波连续读数（T06）");
  Serial.println(" 13  超声波 20 次统计（T06）");
  Serial.println(" 14  MPU6050 WHO_AM_I（T07）");
  Serial.println(" 15  陀螺零偏校准 2s（T07）");
  Serial.println(" 16  姿态实时输出（T07）");
  Serial.println(" 17  蜂鸣器扫频 200~2000Hz（T08）");
  Serial.println(" 18  板载 WS2812 四色（T08）");
  Serial.println(" 19  WS2812 彩色循环（T08）");
  Serial.println(" 20  红外避障 3 路监测（T09/T10）");
  Serial.println(" 21  TCRT 4 路监测 + 悬空计数（T11）");
  Serial.println(" 22  外接 WS2812 8 颗（T12）");
  Serial.println(" 23  摇杆 ADC 标定（T13）");
  Serial.println(" 24  ADC 引脚扫描 33/34/35/36/39（T13 诊断）");
  Serial.println(" 25  外接灯长循环 2s/色·无限（查虚接/掉色）");
  Serial.println(" 26  直线长跑 6s @PWM50（跑偏标定）");
  Serial.println(" 27  逐路极性诊断 左+/左-/右+/右-（车架空）");
#ifdef ROLE_REMOTE
  Serial.println(" 90  ★真遥控发送：20Hz 广播 T/S/SW，OLED 显示本地状态，发 99 停");
#endif
#ifndef ROLE_REMOTE
  Serial.println(" 40  ★手动遥控驾驶(ESP-NOW)：接收 90 的包，差速转向，失联自动停车");
  Serial.println(" 42  ★自动避障驾驶：巡航40%→遇障停→后退→右转→继续；SW 按下在 40/42 间切换");
#if BLE_CONTROL
  Serial.println(" 41  ★手机BLE驾驶：收 BLE 包，差速转向，失联 500ms 停车（发 99 停）");
#endif
  Serial.println("--- 驾驶演示（需电池供 VM，车架空）---");
  Serial.println(" 30  前进三挡 30/55/80%（T04）");
  Serial.println(" 31  倒车三挡 30/55/80%（T04）");
  Serial.println(" 32  原地左转 2s×2（差速）");
  Serial.println(" 33  原地右转 2s×2（差速）");
  Serial.println(" 34  左右弧线转向（25/55 差速）");
  Serial.println(" 35  综合驾驶演示循环（99 停止）");
#endif
  Serial.println(" 00  显示本菜单 / 99 停止所有输出");
  Serial.println("====================================");
}

// ============================================================
// 各测试项的 tick
// ============================================================
void t01_power() { /* 纯人工，固件只给提示 */ }

void t02_i2cScan() {
  Serial.printf("--- I2C scan (SDA=%d SCL=%d) ---\n", PIN_SDA, PIN_SCL);
  int n = 0;
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      Serial.printf("  found 0x%02X%s\n", a,
                    a == 0x3C ? "  <- OLED" : (a == 0x68 ? "  <- MPU6050" : ""));
      n++;
    }
  }
  if (n == 0) Serial.println("  none  （查 SDA/SCL 是否接反、模块是否 3.3V 供电）");
  Serial.println("--- done ---");
  testId = 0;
}

#ifndef ROLE_REMOTE
void t03_oled() {
  if (!oled.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println("OLED begin 失败：检查地址（可能是 0x3D）与接线");
    testId = 0; return;
  }
  oled.clearDisplay();
  oled.setTextColor(SSD1306_WHITE);
  oled.setTextSize(1);
  oled.setCursor(0, 0);  oled.println("CAR TEST V1.0");
  oled.setCursor(0, 16); oled.println("OLED OK");
  oled.setCursor(0, 32); oled.println("I2C 14/15");
  oled.drawRect(4, 50, 120, 10, SSD1306_WHITE);
  oled.fillRect(6, 52, 60, 6, SSD1306_WHITE);
  oled.display();
  Serial.println("OLED 已显示测试页，检查：文字清晰 / 无花屏 / 方框完整");
  testId = 0;
}
#endif

// T03：正 1s → 停 1s → 反 1s → 停 1s
void t03_motor() {
  uint32_t t = millis() - tPhase;
  if (phase == 0 && t < 1000)      { setSide(0, 40); }
  else if (phase == 0)             { phase = 1; tPhase = millis(); setSide(0, 0); Serial.println("停"); }
  else if (phase == 1 && t < 1000) { }
  else if (phase == 1)             { phase = 2; tPhase = millis(); setSide(0, -40); Serial.println("反转 40%"); }
  else if (phase == 2 && t < 1000) { }
  else if (phase == 2)             { phase = 3; tPhase = millis(); setSide(0, 0); Serial.println("停"); }
  else if (phase == 3 && t < 1000) { }
  else if (phase == 3)             { phase = 0; tPhase = millis(); setSide(0, 40); Serial.println("正转 40%"); }
  else                             { tPhase = millis(); }
}

// T03：手动增减 PWM（+ 加 / - 减 / o 切换左右）
// 按键在 pollSerial 里处理，这里只负责输出
int manualPwm = 0;
int manualSide = 0;
void t05_manual() {
  setSide(manualSide, manualPwm);
}

void t04_left() {
  if (millis() - tPhase < 1000) { setSide(0, 35); }
  else { setSide(0, 0); Serial.println("左侧停。观察：左前 与 左后 是否同向？"); testId = 0; }
}

void t04_right() {
  if (millis() - tPhase < 1000) { setSide(1, 35); }
  else { setSide(1, 0); Serial.println("右侧停。观察：右前 与 右后 是否同向？"); testId = 0; }
}

void t04_fwd() {
  uint32_t t = millis() - tPhase;
  if (phase == 0 && t < 2000)      setSide(0, 35), setSide(1, 35);
  else if (phase == 0)             { phase = 1; tPhase = millis(); stopAll(); Serial.println("停 1s"); }
  else if (phase == 1 && t < 1000) { }
  else if (phase == 1)             { phase = 2; tPhase = millis(); setSide(0, -35); setSide(1, -35); Serial.println("后退 2s"); }
  else if (phase == 2 && t < 2000) { }
  else if (phase == 2)             { phase = 0; tPhase = millis(); stopAll(); Serial.println("完成。四轮是否同向？"); testId = 0; }
}

// T16：逐路极性/存活诊断（车必须架空）：左+ / 左- / 右+ / 右- 各 2s，间隔 1.5s
// 用途：直行跑成转弯时，判定是「某侧不转」还是「某侧极性反」
void t27_sidePolarity() {
  static int lastSeg = -1;
  uint32_t t = millis() - tPhase;
  int seg = t / 3500;
  int inSeg = t % 3500;
  if (seg > 3) { stopAll(); testId = 0; Serial.println("结束：逐段记录哪侧转、轮顶朝前还是朝后"); return; }
  if (seg != lastSeg) {
    lastSeg = seg;
    const char *s[4] = {"[1/4] 左 setSide(+40)", "[2/4] 左 setSide(-40)",
                        "[3/4] 右 setSide(+40)", "[4/4] 右 setSide(-40)"};
    Serial.println(s[seg]);
  }
  if (inSeg < 2000) {
    if      (seg == 0) setSide(0,  40);
    else if (seg == 1) setSide(0, -40);
    else if (seg == 2) setSide(1,  40);
    else               setSide(1, -40);
  } else stopAll();
}

// T15：直线长跑 6s（跑偏标定专用）
// 2026-12-11 二次修复：油门意图必须用 100（=遥控推到底），经 applyDrive 内部
// 再乘 RC_PWM_CAP=70% 后得到 70% 占空比。此前传 70 意图 → 实际仅 49% 占空比，
// 低速扭矩不足，左右微小机械差异被放大成拐弯，而遥控满推 70% 能走直。
// 必须让测试油门 == 遥控满推油门，测出来的跑偏才代表真实驾驶。
void t26_longStraight() {
  uint32_t t = millis() - tPhase;
  if (phase == 0) {
    phase = 1;
    Serial.printf("直线长测 6s @油门100意图(=遥控满推70%%，左%d%% 右%d%%)，量 L 与偏移 e\n",
                  TRIM_L_PM / 10, TRIM_R_PM / 10);
  }
  if (t < 6000) {
    applyDrive(100, 0);   // 意图 100 → 内部 cap 70% → 与遥控推到底完全相同
  }
  else {
    stopAll();
    if (phase == 1) { phase = 2; Serial.println("停。量 L(米) 与 e(毫米)、偏向，重复 3 次"); }
    testId = 0;
  }
}

void t04_straight() {
  uint32_t t = millis() - tPhase;
  if (phase == 0) {
    Serial.println("前进 3s @PWM35，起点做记号");
    phase = 1;
  }
  if (t < 3000) { setSide(0, 35); setSide(1, 35); }
  else {
    stopAll();
    if (phase == 1) { phase = 2; Serial.println("停。量横向偏移，记入 TESTPLAN 9.1 T04"); }
    testId = 0;
  }
}

// T05：10% 起，每 300ms +5%，到 100% 后停
void t05_sweep() {
  uint32_t t = millis() - tPhase;
  int idx = t / 300;
  int pwm = 10 + idx * 5;
  if (pwm > 100) { stopAll(); Serial.println("扫描结束"); testId = 0; return; }
  if (idx != phase) {
    phase = idx;
    Serial.printf("PWM = %d%%  （记录此刻哪个轮子开始转）\n", pwm);
  }
  setSide(0, pwm); setSide(1, pwm);
}

// T05：四档定 PWM，每档 3s
void t05_steps() {
  uint32_t t = millis() - tPhase;
  int ladder[4] = {25, 50, 75, 100};
  int i = t / 3000;
  if (i > 3) { stopAll(); Serial.println("结束。用慢动作视频比较四轮转速"); testId = 0; return; }
  if (i != phase) { phase = i; Serial.printf("统一 PWM = %d%%\n", ladder[i]); }
  setSide(0, ladder[i]); setSide(1, ladder[i]);
}

// T06
void t06_stream() {
  static uint32_t last = 0;
  if (millis() - last < 200) return;
  last = millis();
  float d = readUS();
  if (d < 0) Serial.println("超时（无回波）");
  else       Serial.printf("%.1f cm  (%d mm)\n", d / 10.0f, (int)d);
}

void t06_stats() {
  static int n = 0, fail = 0;
  static uint32_t last = 0;
  static float mn = 99999, mx = -1, sum = 0;
  if (millis() - last < 200) return;
  last = millis();
  float d = readUS();
  if (d < 0) { fail++; Serial.printf("[%02d] 超时\n", n + 1); }
  else {
    sum += d; mn = min(mn, d); mx = max(mx, d);
    Serial.printf("[%02d] %.1f cm\n", n + 1, d / 10.0f);
  }
  if (++n >= 20) {
    if (n - fail > 0)
      Serial.printf("\n统计：超时 %d/20，最小 %.1f cm，最大 %.1f cm，均值 %.1f cm，极差 %.1f mm\n",
                    fail, mn / 10, mx / 10, sum / (n - fail) / 10, mx - mn);
    else
      Serial.println("\n20 次全部超时：查 TRIG/ECHO 接线、模块是否 5V 供电、PIN_ECHO 是否接错");
    n = fail = 0; mn = 99999; mx = -1; sum = 0;
    testId = 0;
  }
}

// T07
void t07_whoami() {
  uint8_t who = 0;
  if (!mpuRead(0x75, &who, 1)) { Serial.println("I2C 无响应：先跑 02 项确认 0x68"); testId = 0; return; }
  Serial.printf("WHO_AM_I = 0x%02X  %s\n", who, who == 0x68 ? "OK" : "异常（假货或地址错）");
  testId = 0;
}

void t07_calib() {
  if (!mpuInit()) { Serial.println("初始化失败"); testId = 0; return; }
  Serial.println("静止校准中，请勿触碰车身（2s）…");
  delay(300);
  double sum = 0; int n = 0;
  uint32_t t0 = millis();
  while (millis() - t0 < 2000) { sum += readGz(); n++; delayMicroseconds(500); }
  gzBias = sum / n;
  Serial.printf("样本 %d，Z 轴零偏 = %.3f °/s  %s\n", n, gzBias,
                fabs(gzBias) < 0.5 ? "OK" : "偏大（检查是否静止/供电）");
  yawDeg = 0; yawLastUs = micros();
  testId = 16;   // 直接转实时输出
}

void t07_attitude() {
  static uint32_t last = 0;
  uint32_t now = micros();
  float gz = readGz() - gzBias;
  float dt = (now - yawLastUs) / 1e6f;
  yawLastUs = now;
  yawDeg += gz * dt;
  if (millis() - last < 200) return;
  last = millis();
  Serial.printf("yaw = %7.2f°   gz = %6.2f °/s   (零偏 %.2f)\n", yawDeg, gz, gzBias);
}

// T08
void t08_buzz() {
  int freqs[4] = {200, 500, 1000, 2000};
  uint32_t t = millis() - tPhase;
  int i = t / 500;
  if (i > 3) { buzzTone(0); Serial.println("结束。听到音高变化=无源；音高不变=有源"); testId = 0; return; }
  if (i != phase) { phase = i; Serial.printf("%d Hz\n", freqs[i]); buzzTone(freqs[i]); }
}

#ifndef ROLE_REMOTE
void t08_led() {
  uint32_t t = millis() - tPhase;
  int i = t / 1000;
  uint32_t cols[5] = {0xFF0000, 0x00FF00, 0x0000FF, 0xFFFFFF, 0x000000};
  if (i > 4) { strip.clear(); strip.show(); Serial.println("结束"); testId = 0; return; }
  if (i != phase) {
    phase = i;
    const char *nm[5] = {"红", "绿", "蓝", "白", "灭"};
    Serial.println(nm[i]);
    for (int p = 0; p < NUM_LEDS; p++) strip.setPixelColor(p, cols[i]);
    strip.show();
  }
}

void t08_ledCycle() {
  uint32_t cols[4] = {0xFF0000, 0xFF8C00, 0x00FFB4, 0x00FF00};
  int i = ((millis() - tPhase) / 1500) % 4;
  for (int p = 0; p < NUM_LEDS; p++) strip.setPixelColor(p, cols[i]);
  strip.show();
  static int lastI = -1;
  if (i != lastI) { lastI = i; Serial.printf("色号 %d\n", i); }
}

// T14：外接灯长循环（查虚接/掉色）——5 色 × 2s，无限循环，每轮打印轮次
// 用途：固定线束前后长时间盯着看，出现闪断/错色/某颗滞后即为接触不良
void t25_ledLoop() {
  const uint32_t cols[5] = {0xFF0000, 0x00FF00, 0x0000FF, 0xFFFFFF, 0x000000};
  const char *nm[5] = {"红", "绿", "蓝", "白", "灭"};
  static int lastI = -1;
  static int roundNo = 0;
  int i = ((millis() - tPhase) / 2000) % 5;
  if (i == lastI) return;
  lastI = i;
  if (i == 0) { roundNo++; Serial.printf("--- 第 %d 轮 ---\n", roundNo); }
  Serial.println(nm[i]);
  for (int p = 0; p < NUM_LEDS; p++) strip.setPixelColor(p, cols[i]);
  strip.show();
}
#endif

// T09/T10：红外三路
void t20_ir() {
  static uint32_t last = 0;
  static int cnt[3] = {0, 0, 0};
  int v[3] = {digitalRead(PIN_IR_L), digitalRead(PIN_IR_R), digitalRead(PIN_IR_B)};
  for (int i = 0; i < 3; i++) if (v[i] == LOW) cnt[i]++;
  if (millis() - last < 200) return;
  last = millis();
  Serial.printf("左=%d 右=%d 后=%d   触发计数 %d/%d/%d\n", v[0], v[1], v[2], cnt[0], cnt[1], cnt[2]);
}

// T11：TCRT 四路 + 悬空计数
int cliffCnt[4] = {0, 0, 0, 0};
void t21_tcrt() {
  int p[4] = {PIN_TCRT_FL, PIN_TCRT_FR, PIN_TCRT_RL, PIN_TCRT_RR};
  const char *nm[4] = {"前左", "前右", "后左", "后右"};
  for (int i = 0; i < 4; i++) {
    int v = digitalRead(p[i]);
    if (v == HIGH) {                       // HIGH = 无地面（模块阈值决定，实测确认）
      if (cliffCnt[i] < 999) cliffCnt[i]++;
    } else cliffCnt[i] = 0;
  }
  static uint32_t last = 0;
  if (millis() - last < 300) return;
  last = millis();
  for (int i = 0; i < 4; i++)
    Serial.printf("%s=%d(%d) ", nm[i], digitalRead(p[i]), cliffCnt[i]);
  Serial.println();
}

// ===== 防坠保护（2026-12-17）：任一路 TCRT 悬空 → 强制停车+红灯闪+蜂鸣 =====
//   TCRT 极性：HIGH(1)=悬空/无地面=危险，LOW(0)=有地面=安全（实测标定确认）。
//   ★防抖动：任一路连续 CLIFF_ON_PKTS 拍为危险才锁定，单拍毛刺不触发（车行驶颠簸时探头
//     可能瞬间离地）。锁定后四路全部恢复安全连续 CLIFF_OFF_PKTS 拍才解除，防反复通断。
//   手动 rcDriveTick / 自动 autoDriveTick 共用，作为最高机械安全底线叠加，不改动取反/TRIM/避障。
#define CLIFF_ON_PKTS   4      // 连续 4 拍危险才触发（每拍=一次驾驶循环，约几十 ms）
#define CLIFF_OFF_PKTS  6      // 连续 6 拍全安全才解除
static bool  cliffActive   = false;   // 当前防坠锁定态
static int   cliffOnPkts   = 0;
static int   cliffOffPkts  = 0;

// 每拍调用：返回 true 表示当前处于防坠锁定（调用方应立即停车）。蜂鸣状态在 loop 里统一同步。
static bool cliffTick() {
  int p[4] = {PIN_TCRT_FL, PIN_TCRT_FR, PIN_TCRT_RL, PIN_TCRT_RR};
  bool danger = false;
  for (int i = 0; i < 4; i++) if (digitalRead(p[i]) == HIGH) { danger = true; break; }

  if (danger) {
    cliffOnPkts++;
    cliffOffPkts = 0;
    if (!cliffActive && cliffOnPkts >= CLIFF_ON_PKTS) {
      cliffActive = true;
      Serial.println("[CLIFF] 防坠触发：TCRT 悬空 → 停车+红灯+蜂鸣");
    }
  } else {
    cliffOffPkts++;
    cliffOnPkts = 0;
    if (cliffActive && cliffOffPkts >= CLIFF_OFF_PKTS) {
      cliffActive = false;
      Serial.println("[CLIFF] 四路恢复地面 → 解除防坠");
    }
  }
  buzzAlertCliff(cliffActive);
  return cliffActive;
}

#ifndef ROLE_REMOTE
// T12：外接灯（与 T08 相同逻辑，独立一项便于区分）
void t22_extLed() {
  t08_led();
}
#endif

#ifndef ROLE_REMOTE
// T13 在车身端做时是"读车端无用"，实际在 remote env 跑
void t23_joy() {
  static uint32_t last = 0;
  if (millis() - last < 200) return;
  last = millis();
  Serial.printf("VRx=%4d  VRy=%4d  SW=%d\n", analogRead(PIN_VRX), analogRead(PIN_VRY), digitalRead(PIN_SW));
}
#endif

// ============================================================
// 驾驶演示（30~35）：四轮协调 + 三挡 + 转向 + 灯语
// 前提：电池给 VM（7.4V），车架空！主板可暂用 USB（逻辑电），必须共地
// 灯语（板载灯代演，外接灯到货后同款逻辑）：
//   绿=前进  红=倒车  黄闪=左转  青闪=右转  熄=停
// ============================================================
#ifndef ROLE_REMOTE
void driveLight(uint32_t color) {
  strip.clear();
  for (int p = 0; p < NUM_LEDS; p++) strip.setPixelColor(p, color);
  strip.show();
}
const uint32_t C_FWD = 0x006400, C_REV = 0x640000, C_LEFT = 0x646400, C_RIGHT = 0x006464;

// ---- ESP-NOW 车端接收 + 遥控驾驶 ----
volatile int    rcThrottle = 0, rcSteer = 0, rcSW = 1;
static uint8_t  prevSw = 1;                    // SW 上一状态，用于下降沿检测
static uint32_t lastSwToggleMs = 0;            // 模式切换消抖时间戳
void autoPhaseReset();                          // 自动模式状态机复位（定义在驾驶逻辑区）
volatile uint16_t rcLastSeq = 0;
volatile uint32_t rcLastMs = 0;        // 最后一次收到包的 millis
volatile uint32_t rcRxCnt = 0, rcBadCnt = 0;
uint8_t           rcPeerMAC[6] = {0};

// 新版 core 回调签名：const esp_now_recv_info_t*, const uint8_t*, int
void onRcRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (len != (int)sizeof(RCPacket)) { rcBadCnt = rcBadCnt + 1; return; }
  RCPacket p;
  memcpy((void*)&p, data, sizeof(RCPacket));
  if (p.magic != RC_MAGIC) { rcBadCnt = rcBadCnt + 1; return; }
  rcThrottle = p.throttle;
  rcSteer    = p.steer;
  rcSW       = p.sw;
  rcLastSeq  = p.seq;
  rcLastMs   = millis();
  rcRxCnt    = rcRxCnt + 1;
  if (info && info->src_addr) memcpy(rcPeerMAC, info->src_addr, 6);

  // SW 下降沿切换手动/自动（2026-12-16）：SW 只在驾驶模式 40/42 下有意义。
  // 仅在 1→0 那一包切换一次，长按不会连切；切换时 stopAll 防止模式交替瞬间窜车。
#ifndef ROLE_REMOTE
  if (prevSw == 1 && p.sw == 0) {
    uint32_t now = millis();
    if (now - lastSwToggleMs > 400) {          // 400ms 消抖，防机械抖动连切
      lastSwToggleMs = now;
      if (testId == 40) { testId = 42; autoPhaseReset(); }
      else if (testId == 42) { testId = 40; }
      else { prevSw = p.sw; return; }          // 非驾驶模式不切换
      stopAll();
      Serial.printf("[MODE] SW → %s (testId=%d)\n",
                    testId == 42 ? "自动避障" : "手动遥控", testId);
    }
  }
  prevSw = p.sw;
#endif
}

void rcEspnowInit() {
  WiFi.mode(WIFI_STA);
  esp_wifi_set_channel(RC_CHANNEL, WIFI_SECOND_CHAN_NONE);
  esp_err_t e = esp_now_init();
  if (e != ESP_OK) { Serial.printf("[RC] esp_now_init 失败 err=%d\n", e); return; }
  esp_now_register_recv_cb(onRcRecv);
  uint8_t mac[6]; WiFi.macAddress(mac);
  Serial.printf("[RC] 接收端就绪 MAC=%02X:%02X:%02X:%02X:%02X:%02X ch=%d 等 40 进入驾驶\n",
                mac[0],mac[1],mac[2],mac[3],mac[4],mac[5], RC_CHANNEL);
}

// ---- 手机 BLE 接收（env:car_ble，BLE_CONTROL=1）----
// 复用 RCPacket 8 字节包 + RC_MAGIC，与 ESP-NOW 格式完全一致。
// 回调只把 T/S/SW 填进同一组 rc* 变量，后面 rcDriveTick() 的安全/驾驶逻辑全部复用。
#if BLE_CONTROL
#define BLE_DEVICE_NAME   "CAR-BLE"
#define BLE_SVC_UUID      "4fafc201-1fb5-459e-8fcc-c5c9c331914b"
#define BLE_CHR_UUID      "beb5483e-36e1-4688-b7f5-ea07361b26a8"

// 把一包 RCPacket 数据填进共享变量（ESP-NOW 与 BLE 共用的唯一入口）
void feedRcPacket(const uint8_t *data, int len) {
  if (len != (int)sizeof(RCPacket)) { rcBadCnt++; return; }
  RCPacket p;
  memcpy((void*)&p, data, sizeof(RCPacket));
  if (p.magic != RC_MAGIC) { rcBadCnt++; return; }
  rcThrottle = p.throttle;
  rcSteer    = p.steer;
  rcSW       = p.sw;
  rcLastSeq  = p.seq;
  rcLastMs   = millis();
  rcRxCnt++;
}

class RcBleCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *pChar) override {
    String v = pChar->getValue();          // core 3.x 返回 String
    feedRcPacket((const uint8_t*)v.c_str(), (int)v.length());
  }
};

void rcBleInit() {
  BLEDevice::init(BLE_DEVICE_NAME);
  BLEServer *pServer = BLEDevice::createServer();
  BLEService *pService = pServer->createService(BLE_SVC_UUID);
  BLECharacteristic *pChar = pService->createCharacteristic(
      BLE_CHR_UUID, BLECharacteristic::PROPERTY_WRITE);
  pChar->setCallbacks(new RcBleCallbacks());
  pService->start();
  BLEAdvertising *pAdv = BLEDevice::getAdvertising();
  pAdv->addServiceUUID(BLE_SVC_UUID);
  pAdv->setScanResponse(true);
  pAdv->start();
  Serial.printf("[BLE] 就绪 name=%s，等手机连接后 WRITE %d 字节包\n",
                BLE_DEVICE_NAME, (int)sizeof(RCPacket));
}
#endif // BLE_CONTROL

// 差速映射 + 失联保护。与 t34/t35 一致：左=T+S，右=T−S（右转=左快右慢）
void rcDriveTick() {
  uint32_t age = millis() - rcLastMs;
  static bool rcArmed = false;    // 上电保护：确认过一次回中后全程保持放行
  static int centerPkts = 0;
  // 每秒打印一次链路健康度：收到包数/坏包/源MAC/当前T/S/SW/失联时长
  static uint32_t lastPrint = 0;
  if (millis() - lastPrint >= 1000) {
    lastPrint = millis();
    Serial.printf("RX cnt=%u bad=%u seq=%u T=%+d S=%+d SW=%d age=%ums US=%.1fcm MAC=%02X:%02X:%02X:%02X:%02X:%02X\n",
                  (unsigned)rcRxCnt, (unsigned)rcBadCnt, (unsigned)rcLastSeq,
                  (int)rcThrottle, (int)rcSteer, (int)rcSW, (unsigned)age,
                  g_avoidUsCm,
                  rcPeerMAC[0],rcPeerMAC[1],rcPeerMAC[2],rcPeerMAC[3],rcPeerMAC[4],rcPeerMAC[5]);
  }
  bool rcLost = (rcLastMs == 0 || age > RC_TIMEOUT_MS);
  buzzAlertLost(rcLost);                           // 失联长鸣/恢复即停（非阻塞，每拍同步）
  if (rcLost) {                                    // 失联 → 立即停车
    stopAll(); driveLight(0);
    rcArmed = false; centerPkts = 0;   // 失联后重新上锁，恢复通信需回中才放行
    return;
  }
  // ★防坠保护（2026-12-17）：任一路 TCRT 悬空 → 停车+红灯闪+蜂鸣，最高安全底线
  if (cliffTick()) {
    stopAll();
    driveLight((millis() / 150) % 2 ? C_REV : 0); // 红灯闪 = 防坠停车
    return;
  }
  // SW 不再作急停：按下改由接收回调检测下降沿，切换 手动40 ↔ 自动42。
  // 安全底线：失联 500ms 停车（上方 age 判断）+ 防坠 TCRT 悬空停车（下方 cliffTick）。

  // 上电保护（2026-12-15 修正）：仅上电/失联恢复时检查一次摇杆是否回中，
  // 防止摇杆卡在角落一上电就窜车；确认回中(20包≈1s)后全程保持放行，
  // 之后推摇杆不再重新锁定——修复 12-11 旧版反复锁死电机的 bug。
  int t0 = (int)rcThrottle, s0 = (int)rcSteer;
  if (abs(t0) <= 6 && abs(s0) <= 6) {
    if (!rcArmed && ++centerPkts >= 20) {
      rcArmed = true;
      Serial.println("[RC] 摇杆回中 → 允许驱动（此后保持放行）");
    }
  } else {
    centerPkts = 0;   // 尚未回中，继续等待；放行后不再因偏离中位而锁定
  }
  if (!rcArmed) {
    stopAll();
    driveLight((millis() / 150) % 2 ? C_LEFT : 0);   // 未放行 = 左黄闪
    return;
  }

  int t = constrain((int)rcThrottle, -100, 100);
  int s = constrain((int)rcSteer, -100, 100);

  // ★前方避障刹车（2026-12-16）：仅前进(t>4)时检测正前方超声波。
  //   前两路红外模块已拆除（探测距离仅约6cm、行驶中无用且占线束）——引脚悬空,
  //   若继续读会因随机读到0而误刹车，故彻底从避障判断中移除。
  //   测到障碍 → 立即停车 + 红灯闪，障碍消失后自动恢复；后退/转向不受影响（可倒车脱困）。
  //   超声波低频采样(pulseIn 阻塞)只在驾驶循环里做，120ms 一次；超时(-1)不当障碍。
  //   不碰已封板的方向取反/TRIM/急停/失联逻辑，仅在 applyDrive 之前拦截。
#if IR_AVOID_BRAKE
  avoidUsSample();   // 低频采样超声波到 g_avoidUsCm（未到周期立即返回，不阻塞）
  static bool wasBraking = false;                    // 边沿检测：障碍消失/松油门即自动复位
  bool usBlock = (t > 4 && g_avoidUsCm > 0 && g_avoidUsCm <= US_BRAKE_CM);
  if (usBlock && !wasBraking) buzzAlertAvoid();      // 刚遇障短鸣一声，不连响
  wasBraking = usBlock;
  if (usBlock) {
    stopAll();
    driveLight((millis() / 150) % 2 ? C_REV : 0);   // 红灯闪 = 避障刹停
    static uint32_t brakePrintMs = 0;
    if (millis() - brakePrintMs >= 300) {           // 节流打印，便于诊断
      brakePrintMs = millis();
      Serial.printf("[BRAKE] 超声波刹停 US=%.1fcm\n", g_avoidUsCm);
    }
    return;   // 障碍未消失前不驱动；松障碍后下一拍自动恢复
  }
#endif

  // 灯语按「摇杆意图」判断：摇杆前推永远亮绿灯（与输出取反无关）
  if      (t > 4)  driveLight(C_FWD);
  else if (t < -4) driveLight(C_REV);
  else if (s > 4)  driveLight((millis()/250) % 2 ? 0 : C_RIGHT);
  else if (s < -4) driveLight((millis()/250) % 2 ? 0 : C_LEFT);
  else             driveLight(0);

  // 统一输出：cap + 取反 + 差速 + 补偿，与 t26 直行测试共用同一逻辑
  applyDrive(t, s);
}

// ============================================================
// 自动避障模式（testId=42，2026-12-16 新增）
//   巡航前进(PWM 40%) → 超声波≤30cm → 停车 → 后退0.8s → 右转0.8s → 恢复巡航
//   失联 500ms 立即停车（安全底线，与手动模式一致）；SW 切换由接收回调负责。
//   避障只用超声波判断正前方障碍；前红外已拆、TCRT 不参与避障闭环（TCRT 只作防坠安全底线）。
// ============================================================
enum AutoPhase { AP_CRUISE = 0, AP_BRAKE, AP_REVERSE, AP_TURN };
static AutoPhase autoPhase = AP_CRUISE;
static uint32_t  autoPhaseMs = 0;
static int       autoAvoidCnt = 0;             // 累计避障次数，OLED 可显示

void autoPhaseReset() {
  autoPhase = AP_CRUISE;
  autoPhaseMs = millis();
}

void autoDriveTick() {
  uint32_t now = millis();

  // 失联停车：遥控关掉/离场 500ms 无包 → 立即停，复位状态机
  uint32_t age = rcLastMs ? (now - rcLastMs) : 0xFFFFFFFFUL;
  bool rcLost = (age > RC_TIMEOUT_MS);
  buzzAlertLost(rcLost);                           // 失联长鸣/恢复即停（非阻塞，每拍同步）
  if (rcLost) {
    stopAll(); driveLight(0);
    autoPhaseReset();
    return;
  }
  // ★防坠保护：任一路 TCRT 悬空 → 停车+红灯闪+蜂鸣，复位避障状态机
  if (cliffTick()) {
    stopAll();
    driveLight((now / 150) % 2 ? C_REV : 0);      // 红灯闪 = 防坠停车
    autoPhaseReset();
    return;
  }

  avoidUsSample();   // 低频采样超声波（120ms），pulseIn 不阻塞主循环

  // 巡航占空比换算：applyDrive 意图值 100 = RC_PWM_CAP(70%) 占空比。
  // 想要真实 40% 占空比 → 意图 = 40*100/70 ≈ 57
  int cruiseIntent = (AUTO_CRUISE_DUTY * 100) / RC_PWM_CAP;
  int revIntent    = (AUTO_REV_DUTY    * 100) / RC_PWM_CAP;
  int turnIntent   = (AUTO_TURN_DUTY   * 100) / RC_PWM_CAP;

  switch (autoPhase) {
    case AP_CRUISE:
      if (g_avoidUsCm > 0 && g_avoidUsCm <= US_BRAKE_CM) {
        stopAll();
        driveLight((now / 150) % 2 ? C_REV : 0);   // 红灯闪 = 遇障
        autoPhase = AP_BRAKE; autoPhaseMs = now;
        autoAvoidCnt++;
        buzzAlertAvoid();                             // 遇障短鸣一声（状态相位切换天然边沿）
        Serial.printf("[AUTO] 遇障 %.1fcm → 停车\n", g_avoidUsCm);
      } else {
        applyDrive(cruiseIntent, 0);
        driveLight(C_FWD);                          // 巡航绿灯
      }
      break;

    case AP_BRAKE:
      // 停车 200ms 让电机停稳，再开始后退
      if (now - autoPhaseMs >= 200) {
        autoPhase = AP_REVERSE; autoPhaseMs = now;
        Serial.println("[AUTO] → 后退");
      }
      break;

    case AP_REVERSE:
      applyDrive(-revIntent, 0);                    // 后退（意图取负）
      driveLight(C_REV);
      if (now - autoPhaseMs >= AUTO_REVERSE_MS) {
        autoPhase = AP_TURN; autoPhaseMs = now;
        stopAll();
        Serial.println("[AUTO] → 右转");
      }
      break;

    case AP_TURN:
      applyDrive(0, turnIntent);                    // 原地右转（s>0=右转）
      driveLight((now / 250) % 2 ? 0 : C_RIGHT);    // 青灯闪
      if (now - autoPhaseMs >= AUTO_TURN_MS) {
        stopAll();
        autoPhase = AP_CRUISE; autoPhaseMs = now;
        Serial.println("[AUTO] → 恢复巡航");
      }
      break;
  }
}

#ifndef ROLE_REMOTE
// ============================================================
// 车端常驻状态页 OLED（2026-12-15 固化）
//   上电进 40 手动 / 42 自动 驾驶模式后每 400ms 刷一屏：
//   手动：模式 / 链路 / 油门T+棒条 / 转向S+棒条 / 超声波 / TCRT
//   自动：模式 / 链路 / 状态机相位 / 距离条 / 避障次数 / 超声波 / TCRT
//   推杆量以「中心向外棒条」显示，正推向右、负推向左，一眼可见。
//   电压暂不显示（需另加分压电路 + 空闲 ADC 脚）。
//   仅在驾驶模式刷新，避免与 03 等单点测试页抢屏。
// ============================================================
bool carOledReady = false;

void carOledInit() {
  carOledReady = oled.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  if (!carOledReady) carOledReady = oled.begin(SSD1306_SWITCHCAPVCC, 0x3D);
  if (carOledReady) {
    oled.setTextColor(SSD1306_WHITE);
    oled.setTextSize(1);
    oled.clearDisplay();
    oled.setCursor(0, 0);
    oled.println("CAR STATUS");
    oled.println("wait link...");
    oled.display();
    Serial.println("[OLED] 车端状态页就绪 I2C SDA=14 SCL=15");
  } else {
    Serial.println("[OLED] 未检测到屏，驾驶不受影响");
  }
}

// 中心向外棒条：val∈[-100,100]，中位在屏正中；正推向右填、负推向左填
void drawCenterBar(uint8_t y, int val) {
  val = constrain(val, -100, 100);
  oled.drawRect(0, y, 128, 7, SSD1306_WHITE);      // 外框
  oled.drawPixel(64, y + 2, SSD1306_WHITE);        // 中位刻度（上下两点）
  oled.drawPixel(64, y + 5, SSD1306_WHITE);
  int w = (abs(val) * 61) / 100;
  if (w <= 0) return;
  if (val >= 0) oled.fillRect(65, y + 1, w, 5, SSD1306_WHITE);
  else          oled.fillRect(64 - w, y + 1, w, 5, SSD1306_WHITE);
}

void carOledDraw() {
  if (!carOledReady) return;

  // 超声波读避障共用缓存（由驾驶循环里的 avoidUsSample 统一采样，120ms 一次）
  // 不再单独调 readUS，避免与避障采样互相触发 pulseIn。
  float usCm = g_avoidUsCm;
  uint32_t now = millis();
  uint32_t age = rcLastMs ? (now - rcLastMs) : 0xFFFFFFFFUL;
  bool online = (age <= RC_TIMEOUT_MS);
  int t = constrain((int)rcThrottle, -100, 100);
  int s = constrain((int)rcSteer, -100, 100);

  oled.clearDisplay();
#if BLE_CONTROL
  const char* mode = (testId == 42) ? "AUTO-AVOID" : (testId == 41) ? "BLE" : (testId == 40) ? "RC-MANUAL" : (testId == 0) ? "IDLE" : "TEST";
#else
  const char* mode = (testId == 42) ? "AUTO-AVOID" : (testId == 40) ? "RC-MANUAL" : (testId == 0) ? "IDLE" : "TEST";
#endif
  oled.setCursor(0, 0);
  oled.printf("MODE %s", mode);
  oled.setCursor(0, 8);
  if (online)  oled.printf("LINK ONLINE RX%u", (unsigned)rcRxCnt);
  else         oled.printf("LINK LOST  RX%u", (unsigned)rcRxCnt);

  if (testId == 42) {
    // 自动模式：显示状态机相位 + 超声波距离条 + 累计避障次数
    const char* ph = (autoPhase == AP_CRUISE)  ? "CRUISE"  :
                     (autoPhase == AP_BRAKE)   ? "BRAKE"   :
                     (autoPhase == AP_REVERSE) ? "REVERSE" : "TURN-R";
    oled.setCursor(0, 16);
    oled.printf("PHASE %s  AVOID=%d", ph, autoAvoidCnt);
    // 距离条：0cm 满格、50cm 空，逼近障碍时条变长，直观
    int distBar = 0;
    if (usCm > 0 && usCm < 50) distBar = (int)((50 - usCm) * 126 / 50);
    oled.drawRect(0, 26, 128, 7, SSD1306_WHITE);
    if (distBar > 0) oled.fillRect(1, 27, distBar, 5, SSD1306_WHITE);
    oled.setCursor(0, 36);
    oled.printf("SW=press->manual");
  } else {
    // 手动模式：油门 / 转向：数值一行 + 中心向外棒条一行
    oled.setCursor(0, 16);
    oled.printf("THR %+4d", t);
    drawCenterBar(24, t);
    oled.setCursor(0, 32);
    oled.printf("STR %+4d", s);
    drawCenterBar(40, s);
  }

  char usBuf[10];
  if (usCm < 0) snprintf(usBuf, sizeof(usBuf), "---");
  else          snprintf(usBuf, sizeof(usBuf), "%5.1f", usCm);
  oled.setCursor(0, 48);
  oled.printf("US  %s cm", usBuf);
  oled.setCursor(0, 56);
  oled.printf("TCRT %d%d%d%d",
              digitalRead(PIN_TCRT_FL), digitalRead(PIN_TCRT_FR),
              digitalRead(PIN_TCRT_RL), digitalRead(PIN_TCRT_RR));
  oled.display();
}
#endif

void t30_gears() {                       // 前进三挡
  static const int g[3] = {30, 55, 80};
  uint32_t t = millis() - tPhase;
  if (phase == 0)             { phase = 1; tPhase = millis(); Serial.println("1 挡 30%"); }
  else if (phase <= 3 && t < 2000) { setSide(0, g[phase-1]); setSide(1, g[phase-1]); driveLight(C_FWD); }
  else if (phase < 3)         { phase++; tPhase = millis(); Serial.printf("%d 挡 %d%%\n", phase, g[phase-1]); }
  else                        { stopAll(); driveLight(0); Serial.println("三挡前进结束：三挡递增是否明显？转向是否跑偏？"); testId = 0; }
}

void t31_gearsR() {                      // 倒车三挡
  static const int g[3] = {30, 55, 80};
  uint32_t t = millis() - tPhase;
  if (phase == 0)             { phase = 1; tPhase = millis(); Serial.println("倒 1 挡 30%"); }
  else if (phase <= 3 && t < 2000) { setSide(0, -g[phase-1]); setSide(1, -g[phase-1]); driveLight(C_REV); }
  else if (phase < 3)         { phase++; tPhase = millis(); Serial.printf("倒 %d 挡 %d%%\n", phase, g[phase-1]); }
  else                        { stopAll(); driveLight(0); Serial.println("三挡倒车结束：确认红灯亮、方向为倒"); testId = 0; }
}

void t32_spinL() {                       // 原地左转
  uint32_t t = millis() - tPhase;
  if (phase == 0)             { phase = 1; tPhase = millis(); Serial.println("原地左转 2s ×2"); }
  else if (phase <= 2 && t < 2000) { setSide(0, -40); setSide(1, 40); driveLight((t / 300) % 2 ? 0 : C_LEFT); }
  else if (phase < 2)         { phase++; tPhase = millis(); Serial.println("第 2 次"); }
  else                        { stopAll(); driveLight(0); Serial.println("左转结束：应为原地逆时针旋转、黄灯闪烁"); testId = 0; }
}

void t33_spinR() {                       // 原地右转
  uint32_t t = millis() - tPhase;
  if (phase == 0)             { phase = 1; tPhase = millis(); Serial.println("原地右转 2s ×2"); }
  else if (phase <= 2 && t < 2000) { setSide(0, 40); setSide(1, -40); driveLight((t / 300) % 2 ? 0 : C_RIGHT); }
  else if (phase < 2)         { phase++; tPhase = millis(); Serial.println("第 2 次"); }
  else                        { stopAll(); driveLight(0); Serial.println("右转结束：应为原地顺时针旋转、青灯闪烁"); testId = 0; }
}

void t34_arcs() {                        // 弧线转向
  uint32_t t = millis() - tPhase;
  switch (phase) {
    case 0: phase = 1; tPhase = millis(); Serial.println("左弧线 2s（30/55）"); break;
    case 1: if (t < 2000) { setSide(0, 30); setSide(1, 55); driveLight(C_LEFT); }
            else { phase = 2; tPhase = millis(); Serial.println("回直 1s"); } break;
    case 2: if (t < 1000) { setSide(0, 40); setSide(1, 40); driveLight(C_FWD); }
            else { phase = 3; tPhase = millis(); Serial.println("右弧线 2s（55/30）"); } break;
    case 3: if (t < 2000) { setSide(0, 55); setSide(1, 30); driveLight(C_RIGHT); }
            else { phase = 4; tPhase = millis(); Serial.println("回直 1s"); } break;
    case 4: if (t < 1000) { setSide(0, 40); setSide(1, 40); driveLight(C_FWD); }
            else { stopAll(); driveLight(0); Serial.println("弧线结束：左右弧是否对称？"); testId = 0; } break;
  }
}

void t35_demo() {                        // 综合演示循环
  static const uint32_t d[6] = {2000, 1000, 2000, 1000, 2000, 1000};
  uint32_t t = millis() - tPhase;
  if (phase == 0) { phase = 1; tPhase = millis(); Serial.println("综合驾驶演示循环（输入 99 停止）"); }
  if (t < d[phase-1]) {
    switch (phase) {
      case 1: setSide(0, 55); setSide(1, 55); driveLight(C_FWD); break;                                  // 前进
      case 2: setSide(0, -40); setSide(1, 40); driveLight((t / 250) % 2 ? 0 : C_LEFT); break;            // 左转
      case 3: setSide(0, 80); setSide(1, 80); driveLight(C_FWD); break;                                  // 高速前进
      case 4: setSide(0, 40); setSide(1, -40); driveLight((t / 250) % 2 ? 0 : C_RIGHT); break;           // 右转
      case 5: setSide(0, -40); setSide(1, -40); driveLight(C_REV); break;                                // 倒车
      case 6: stopAll(); driveLight(0); break;                                                           // 停
    }
  } else {
    phase = phase % 6 + 1; tPhase = millis();
  }
}
#endif

// ============================================================
// 命令解析
// ============================================================
void startTest(int id) {
#ifndef ROLE_REMOTE
  stopAll();
  buzzResetAll();   // 离开驾驶模式/切换测试项：停蜂鸣并复位报警状态机
  buzzTone(0);
  cliffActive = false; cliffOnPkts = 0; cliffOffPkts = 0;   // 复位防坠状态，避免残留锁定
  // ECHO 与 BIN2 同脚时，只有超声波测试才把该脚切成输入；其余测试恢复成 BIN2 输出
  if (ECHO_BIN2_CONFLICT) {
    if (id == 12 || id == 13) pinMode(PIN_ECHO, INPUT);
    else                      pinMode(PIN_BIN2, OUTPUT);
  }
#endif
  testId = id; tStart = millis(); tPhase = millis();
  // 扫描类/阶梯类从 -1 起，保证第一档也会打印
  phase = (id == 10 || id == 11 || id == 17 || id == 18 || id == 22) ? -1 : 0;
  switch (id) {
    case 0:  printMenu(); break;
    case 1:
      Serial.println("T01 电源检查（断电操作，先量再上电）");
      Serial.println("  1) 电池盒输出 应 7.2~8.4V");
      Serial.println("  2) TB6612 VM 与电池差 <0.1V");
      Serial.println("  3) ZX-052 空载输出调至 5.00V（输出端悬空！）");
      Serial.println("  4) 反接测试：红黑对调，全部应为 0V");
      break;
    case 2: break;
    case 3: Serial.println("T02 OLED 测试页（文字 + 底部方框）"); break;
    case 4: Serial.println("T03 正转 1s → 停 1s → 反转 1s（车必须架空）"); break;
    case 5: manualPwm = 0; manualSide = 0; Serial.println("T03 手动：+ 加 5%   - 减 5%   o 归零并换侧"); break;
    case 6: Serial.println("T04 左侧点动 1s"); break;
    case 7: Serial.println("T04 右侧点动 1s"); break;
    case 8: Serial.println("T04 四轮前进 2s → 停 1s → 后退 2s"); break;
    case 9: Serial.println("T04 直行 3s，地面做记号量偏移"); break;
    case 10: Serial.println("T05 阶梯扫描 10%→100%，每档 300ms"); break;
    case 11: Serial.println("T05 四档 25/50/75/100，每档 3s"); break;
    case 12: Serial.println("T06 超声波连续读数（200ms 一帧）"); break;
    case 13: Serial.println("T06 连续 20 次统计"); break;
    case 14: Serial.println("T07 MPU6050 WHO_AM_I"); break;
    case 15: break;
    case 16: break;
    case 17: Serial.println("T08 蜂鸣器 200/500/1000/2000Hz"); break;
    case 18: Serial.println("T08 板载灯 红/绿/蓝/白/灭"); break;
    case 19: Serial.println("T08 灯循环，回车以外的输入可停"); break;
    case 20: Serial.println("T09/T10 红外三路（0=触发）"); break;
    case 21: Serial.println("T11 TCRT 四路（括号内为连续悬空计数）"); break;
    case 22: Serial.println("T12 外接灯 8 颗"); break;
    case 23: Serial.println("T13 摇杆 ADC"); break;
    case 24: Serial.println("T13 诊断：5 个 ADC 脚同时扫描，推杆时哪个变就接在哪"); break;
    case 25: Serial.println("T14 外接灯长循环：2s/色，无限，发 99 停"); break;
    case 26: Serial.println("T15 直线长测 6s @PWM50，起点记号，量 e"); break;
    case 27: Serial.println("T16 逐路极性：左+/左-/右+/右- 各 2s"); break;
#ifdef ROLE_REMOTE
    case 90: Serial.println("★真遥控发送：20Hz 广播 T/S/SW，SW 按下切换手动/自动；发 99 停"); break;
#endif
#ifndef ROLE_REMOTE
    case 40: Serial.println("★真遥控驾驶(ESP-NOW)：接收 T/S 差速，SW 按下/失联 500ms 自动停车；发 99 停"); break;
#if BLE_CONTROL
    case 41: Serial.println("★手机BLE驾驶：收 BLE 包 T/S 差速，失联 500ms 自动停车；发 99 停"); break;
#endif
    case 30: Serial.println("前进三挡 30/55/80%，各 2s（车架空！）"); break;
    case 31: Serial.println("倒车三挡 30/55/80%，各 2s（车架空！）"); break;
    case 32: Serial.println("原地左转 2s×2，差速 -40/+40"); break;
    case 33: Serial.println("原地右转 2s×2，差速 +40/-40"); break;
    case 34: Serial.println("左右弧线 25/55 差速，各 2s"); break;
    case 35: Serial.println("综合演示循环：前进→左转→高速→右转→倒车（99 停止）"); break;
#endif
    case 99: testId = 0; stopAll();
#ifndef ROLE_REMOTE
             driveLight(0);
#endif
             Serial.println("已停止"); break;
    default: testId = 0; Serial.println("无效编号"); printMenu(); break;
  }
}

void pollSerial() {
  while (Serial.available()) {
    char c = Serial.read();

    // T03 手动模式：单字符直接控制，不进食令缓冲
    if (testId == 5 && (c == '+' || c == '-' || c == 'o' || c == 'O')) {
      if (c == '+') manualPwm = min(100, manualPwm + 5);
      if (c == '-') manualPwm = max(0, manualPwm - 5);
      if (c == 'o' || c == 'O') { manualPwm = 0; manualSide ^= 1; }
      Serial.printf("PWM=%d%%  侧=%s\n", manualPwm, manualSide ? "右" : "左");
      continue;
    }

    if (c == '\n' || c == '\r') {
      cmdBuf.trim();
      if (cmdBuf.length()) {
        int id = cmdBuf.toInt();
        cmdBuf = "";
        startTest(id);
      }
    } else if (c != ' ' && cmdBuf.length() < 4) {
      cmdBuf += c;
    }
  }
}

// ============================================================
// setup / loop
// ============================================================
void setup() {
  Serial.begin(115200);
  delay(300);

#ifdef ROLE_REMOTE
  Serial.println("\n### 遥控端固件（ROLE_REMOTE）###");
  Wire.begin(PIN_SDA, PIN_SCL);      // 遥控端 I2C = SDA21/SCL22（OLED 状态屏）
  remoteOledInit();                  // OLED 本地状态屏（无屏也能正常发送）
  pinMode(PIN_SW, INPUT_PULLUP);
  analogReadResolution(12);
  rcEspnowInit();                    // 上电即开 ESP-NOW 发送
#else
  Serial.println("\n### 车身端测试固件 ###");

  Wire.begin(PIN_SDA, PIN_SCL);
  motorInit();
  buzzInit();
  carOledInit();                       // 车端常驻状态页（无屏自动跳过）
#if BLE_CONTROL
  rcBleInit();                       // 手机 BLE 模式：开 BLE 服务，取代 ESP-NOW 接收
#else
  rcEspnowInit();                    // 上电即开 ESP-NOW 接收
#endif

  pinMode(PIN_TRIG, OUTPUT); digitalWrite(PIN_TRIG, LOW);
  if (!ECHO_BIN2_CONFLICT) pinMode(PIN_ECHO, INPUT);

  // 红外模块经 10k+15k 分压后进 GPIO，必须用 INPUT（浮空），不能用 INPUT_PULLUP：
  // 内部上拉约 45k 会与 R2 15k 并联 → 等效 11.25k，分压比从 0.600 掉到 0.530，
  // 5V 只剩 2.65V，距门槛 2.475V 仅余 0.18V，温漂或批次差异下会误判。
  pinMode(PIN_IR_L, INPUT);
  pinMode(PIN_IR_R, INPUT);
  pinMode(PIN_IR_B, INPUT);

  pinMode(PIN_TCRT_FL, INPUT);
  pinMode(PIN_TCRT_FR, INPUT);
  pinMode(PIN_TCRT_RL, INPUT);
  pinMode(PIN_TCRT_RR, INPUT);

  strip.begin();
  strip.setBrightness(64);          // 25% 亮度
  strip.clear(); strip.show();

  if (ECHO_BIN2_CONFLICT)
    Serial.printf("\n[警告] PIN_ECHO 与 PIN_BIN2 同为 GPIO%d\n"
                  "  本固件在 T06(12/13) 时会临时把该脚切成输入，此时右侧电机不可动。\n"
                  "  T06 确认 ECHO 真实引脚后，把 PIN_BIN2 改到 38 或 PIN_ECHO 改成实测值。\n", PIN_ECHO);
#endif

  printMenu();

  // 上电自动进入遥控模式：脱离 USB、电池合闸即可工作（电池供电时无串口命令可用）
  // 插着串口调试时，发 99 可退回菜单
#ifdef ROLE_REMOTE
  testId = 90;
  Serial.println("[AUTO] 已自动进入 90 遥控发送（20Hz 广播，发 99 退出）");
#else
#if AUTO_TEST_ID
  // 脱机自测：蓝灯 5 秒 = 摆车时间，灯灭即发车
  Serial.printf("[AUTO] 脱机测试 %d：蓝灯 5 秒后自动执行\n", AUTO_TEST_ID);
  for (int i = 0; i < NUM_LEDS; i++) strip.setPixelColor(i, 0x000040);
  strip.show();
  delay(5000);
  strip.clear(); strip.show();
  startTest(AUTO_TEST_ID);
#else
#if BLE_CONTROL
  testId = 41;
  Serial.println("[AUTO] 已自动进入 41 手机BLE驾驶（收 BLE 包差速，失联 500ms 停车，发 99 退出）");
#else
  testId = 40;
  Serial.println("[AUTO] 已自动进入 40 遥控驾驶（收包差速，失联 500ms 停车，发 99 退出）");
#endif
#endif
#endif
}

void loop() {
  pollSerial();

#ifndef ROLE_REMOTE
  buzzTick();   // 蜂鸣报警节奏推进（非阻塞；遇障短鸣/失联长鸣均由状态机驱动）
  // 常驻状态页：驾驶模式（40 手动 / 42 自动 / 41 BLE）下每 400ms 刷新一次 OLED
  static uint32_t lastStatusOled = 0;
  if ((testId == 40 || testId == 42
#if BLE_CONTROL
       || testId == 41
#endif
      ) && millis() - lastStatusOled >= 400) {
    lastStatusOled = millis();
    carOledDraw();
  }
#endif

  switch (testId) {
    case 0:  break;
    case 2:  t02_i2cScan(); break;
#ifndef ROLE_REMOTE
    case 3:  t03_oled(); break;
#endif
    case 4:  t03_motor(); break;
    case 5:  t05_manual(); break;
    case 6:  t04_left(); break;
    case 7:  t04_right(); break;
    case 8:  t04_fwd(); break;
    case 9:  t04_straight(); break;
    case 10: t05_sweep(); break;
    case 11: t05_steps(); break;
    case 12: t06_stream(); break;
    case 13: t06_stats(); break;
    case 14: t07_whoami(); break;
    case 15: t07_calib(); break;
    case 16: t07_attitude(); break;
    case 17: t08_buzz(); break;
#ifndef ROLE_REMOTE
    case 18: t08_led(); break;
    case 19: t08_ledCycle(); break;
#endif
    case 20: t20_ir(); break;
    case 21: t21_tcrt(); break;
#ifndef ROLE_REMOTE
    case 22: t22_extLed(); break;
    case 23: t23_joy(); break;
    case 25: t25_ledLoop(); break;
    case 26: t26_longStraight(); break;
    case 27: t27_sidePolarity(); break;
    case 30: t30_gears(); break;
    case 31: t31_gearsR(); break;
    case 32: t32_spinL(); break;
    case 33: t33_spinR(); break;
    case 34: t34_arcs(); break;
    case 35: t35_demo(); break;
    case 40: rcDriveTick(); break;     // ★手动遥控驾驶（ESP-NOW）
    case 42: autoDriveTick(); break;   // ★自动避障驾驶（超声波，SW 切换）
#if BLE_CONTROL
    case 41: rcDriveTick(); break;     // ★手机 BLE 驾驶（复用同一套安全/驾驶逻辑）
#endif
#endif
#ifdef ROLE_REMOTE
    case 23: {
      static uint32_t last = 0;
      if (millis() - last >= 200) {
        last = millis();
        int t, s;
        readJoystick(t, s);
        Serial.printf("VRx=%4d  VRy=%4d  SW=%d   T=%+4d S=%+4d\n",
                      analogRead(PIN_VRX), analogRead(PIN_VRY), digitalRead(PIN_SW), t, s);
      }
      break;
    }
    case 90: {
      rcSendTick();                    // 20Hz 发包
      static uint32_t lastOled = 0;
      if (millis() - lastOled >= 200) { // 5Hz 刷屏，省 I2C 开销
        lastOled = millis();
        remoteOledDraw();
      }
      break;
    }
    // T13 诊断：一次扫全部 ADC1 可用脚，推杆时哪个值变，摇杆就接在哪
    case 24: {
      static uint32_t lastScan = 0;
      if (millis() - lastScan >= 300) {
        lastScan = millis();
        Serial.printf("P33=%4d P34=%4d P35=%4d P36=%4d P39=%4d  SW32=%d\n",
                      analogRead(33), analogRead(34), analogRead(35),
                      analogRead(36), analogRead(39), digitalRead(PIN_SW));
      }
      break;
    }
#endif
    default: break;
  }
}
