/***************************************************************
 * 组培室智能环境控制系统 - 纯循环器功能版
 * 修复内容：
 * 1. 修复温度控制逻辑，防止加热器意外关闭
 * 2. 优化继电器状态一致性检查
 * 3. 增强调试输出，便于问题诊断
 * 版本：V6.9.3（修复版）
 ***************************************************************/

#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_SHT4x.h>
#include <ArduinoJson.h>
#include <Preferences.h>
#include <NTPClient.h>
#include <WiFiUdp.h>

// ==================== OLED配置 ====================
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1
Adafruit_SSD1306 oled(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

// ==================== 传感器对象 ====================
Adafruit_SHT4x sht4 = Adafruit_SHT4x();

// ==================== BH1750光敏传感器配置 ====================
#define BH1750_ADDRESS 0x23

// BH1750测量模式
#define BH1750_CONTINUOUS_HIGH_RES_MODE  0x10

// ==================== NTP时间配置 ====================
WiFiUDP ntpUDP;
NTPClient timeClient(ntpUDP, "ntp.aliyun.com", 8 * 3600, 60000);

// ==================== 系统配置 ====================
const char* WIFI_SSID = "316";
const char* WIFI_PASSWORD = "123456789";

// ==================== 引脚定义 ====================
#define SHT40_SDA 21
#define SHT40_SCL 22
#define MQ2_PIN 32
#define BUZZER_PIN 33
#define ALARM_LED_PIN 15

const int RELAY_PINS[] = {23, 19, 18, 5, 13, 12, 14, 25, 26, 27};
const int RELAY_COUNT = 10;
const String RELAY_NAMES[] = {
  "加热器", "制冷器", "加湿器", "循环器",  // 索引3改为循环器
  "补光灯1", "补光灯2", "UV灯",
  "进气扇", "排气扇", "内循环扇"
};

// ==================== 全局变量 ====================
WebServer server(80);
Preferences preferences;

// 传感器数据
float currentTemp = 25.0;
float currentHumi = 60.0;
float currentLux = 5000.0;
float smokeValue = 0;
float targetTemp = 25.0;
float targetHumi = 60.0;
float targetLux = 10000.0;

// 温湿度阈值
float tempThreshold = 0.5;
float humiThreshold = 3.0;

// 火灾报警阈值
float tempAlarmThreshold = 45.0;
float tempChangeAlarmThreshold = 2.0;
float smokeAlarmThreshold = 500;

// 历史数据用于检测温度变化
float tempHistory[10];
int tempHistoryIndex = 0;
float maxTempChange = 0;
unsigned long lastTempCheck = 0;

// 火灾报警参数
bool fireAlarm = false;
String alarmMessage = "";
unsigned long alarmStartTime = 0;
int alarmLevel = 0;

// 光照控制结构体
struct LightControl {
  bool manualMode = false;
  bool enabled = true;
  int startHour = 6;
  int startMinute = 0;
  int endHour = 22;
  int endMinute = 0;
};

// 循环器控制结构体（简化版，只有定时循环功能）
struct CycleControl {
  int onTimeMinutes = 5;          // 开启时间（分钟）
  int offTimeMinutes = 10;        // 关闭时间（分钟）
  unsigned long cycleStartTime = 0;
  bool inOnPhase = true;
};

// 周一到周日的控制
LightControl lightControls[7];
CycleControl cycleControl;        // 循环器控制

// 控制变量
bool manualControl[10] = {false};
bool manualDeviceState[10] = {false};
bool relayStates[10] = {false};
bool emergencyStopActive = false;

// 状态变量
bool sht40Connected = false;
bool oledAvailable = false;
bool bh1750Connected = false;
uint8_t bh1750Address = 0x23;
String currentTime = "--:--:--";
String currentDate = "--/--/--";

// I2C可用标志
bool i2cAvailable = false;

// ==================== 函数声明 ====================
void scanI2CDevices();
void initLightControls();

void checkRelayConsistency(); 
void saveLightControlsToFlash();
void loadLightControlsFromFlash();
bool shouldLightBeOn(int weekdayIndex);
String getWeekdayName(int weekdayIndex);
void updateLightControl();
void initOLED();
void initSensors();
void readAllSensors();
void readMQ2Sensor();
float readBH1750Sensor();
bool initBH1750();
void checkFireAlarm();
void emergencyFireProcedure();
void controlSystem();
void setRelay(int index, bool state, bool force = false);
bool getRelayState(int index);
void connectWiFi();
void sendWebPage();
void setupWebServer();
String formatUptime(unsigned long seconds);
void updateOLEDDisplay();
int customConstrain(int value, int minVal, int maxVal);
void updateTime();
String getFormattedTime();
String getFormattedDate();
String getWeekday();
void soundAlarm(bool enable);
void updateAlarmStatus();
void emergencyStopAllDevices();
void restoreNormalControl();
void loadAlarmThresholds();
void saveAlarmThresholds();
void controlCycleDevice();           // 循环器控制函数
void saveCycleControlToFlash();      // 保存循环控制设置
void loadCycleControlFromFlash();    // 加载循环控制设置

// 新增调试函数
void debugHeaterStatus();
void debugTemperatureControl();

// ==================== 辅助函数 ====================
int customConstrain(int value, int minVal, int maxVal) {
  if (value < minVal) return minVal;
  if (value > maxVal) return maxVal;
  return value;
}

// ==================== I2C设备扫描函数（带超时保护） ====================
void scanI2CDevices() {
  Serial.println("\n🔍 I2C总线诊断开始（带超时保护）");
  Serial.println("=================================");
  
  Wire.begin(SHT40_SDA, SHT40_SCL);
  pinMode(SHT40_SDA, INPUT_PULLUP);
  pinMode(SHT40_SCL, INPUT_PULLUP);
  Wire.setClock(100000);
  delay(100);
  
  byte error, address;
  int nDevices = 0;
  
  Serial.println("扫描I2C地址范围: 0x03 - 0x77");
  Serial.println("正在扫描，最多等待10秒...");
  
  unsigned long startTime = millis();
  const unsigned long timeout = 10000; // 10秒超时
  
  for(address = 1; address < 127; address++) {
    // 检查是否超时
    if (millis() - startTime > timeout) {
      Serial.printf("\n⚠️ I2C扫描超时（%d秒），跳过继续启动...\n", timeout / 1000);
      Serial.printf("已找到设备: %d 个\n", nDevices);
      break;
    }
    
    Wire.beginTransmission(address);
    error = Wire.endTransmission();
    
    if (error == 0) {
      Serial.print("✅ 发现设备地址: 0x");
      if (address < 16) Serial.print("0");
      Serial.print(address, HEX);
      
      if (address == 0x3C || address == 0x3D) {
        Serial.print(" (OLED显示屏)");
      } else if (address == 0x44) {
        Serial.print(" (SHT40温湿度传感器)");
      } else if (address == 0x23) {
        Serial.print(" (BH1750光敏传感器-ADDR低)");
      } else if (address == 0x5C) {
        Serial.print(" (BH1750光敏传感器-ADDR高)");
      }
      
      Serial.println();
      nDevices++;
      
      // 短暂延迟，避免总线过载
      delay(5);
    }
  }
  
  // 如果扫描完成且未超时
  if (millis() - startTime <= timeout && nDevices > 0) {
    Serial.println("\n📋 重点设备检查:");
  }
  
  // 快速检查关键设备
  Serial.println("\n📋 关键设备快速检查:");
  uint8_t targetAddresses[] = {0x3C, 0x3D, 0x44, 0x23, 0x5C};
  String targetNames[] = {
    "OLED (0x3C)", 
    "OLED (0x3D)", 
    "SHT40 (0x44)", 
    "BH1750 ADDR低 (0x23)", 
    "BH1750 ADDR高 (0x5C)"
  };
  
  bool foundTarget = false;
  for (int i = 0; i < 5; i++) {
    Wire.beginTransmission(targetAddresses[i]);
    error = Wire.endTransmission();
    
    if (error == 0) {
      Serial.printf("   ✅ %s: 在线\n", targetNames[i].c_str());
      foundTarget = true;
    } else {
      Serial.printf("   ❌ %s: 离线 (错误码: %d)\n", targetNames[i].c_str(), error);
    }
  }
  
  if (nDevices == 0) {
    Serial.println("\n⚠️ 严重警告: 未发现任何I2C设备！");
    Serial.println("⚠️ 系统将以有限功能模式运行");
    i2cAvailable = false;
  } else if (!foundTarget) {
    Serial.println("\n⚠️ 警告: 发现I2C设备，但不是我们需要的设备");
    Serial.println("⚠️ 系统将以有限功能模式运行");
    i2cAvailable = false;
  } else {
    Serial.printf("\n✅ 扫描完成: 发现 %d 个I2C设备\n", nDevices);
    i2cAvailable = true;
  }
  
  Serial.println("=================================");
  Serial.printf("扫描用时: %.1f秒\n", (millis() - startTime) / 1000.0);
  
  delay(1000); // 给用户时间查看结果
}

// ==================== 初始化光照控制 ====================
void initLightControls() {
  for (int i = 0; i < 7; i++) {
    lightControls[i].manualMode = false;
    lightControls[i].enabled = true;
    lightControls[i].startHour = 6;
    lightControls[i].startMinute = 0;
    lightControls[i].endHour = 22;
    lightControls[i].endMinute = 0;
  }
}

// ==================== 保存/加载循环控制设置 ====================
void saveCycleControlToFlash() {
  preferences.begin("cycle-control", false);
  preferences.putInt("onTimeMinutes", cycleControl.onTimeMinutes);
  preferences.putInt("offTimeMinutes", cycleControl.offTimeMinutes);
  preferences.end();
  Serial.println("✅ 循环控制设置已保存到闪存");
}

void loadCycleControlFromFlash() {
  preferences.begin("cycle-control", true);
  cycleControl.onTimeMinutes = preferences.getInt("onTimeMinutes", 5);
  cycleControl.offTimeMinutes = preferences.getInt("offTimeMinutes", 10);
  preferences.end();
  Serial.println("✅ 循环控制设置已从闪存加载");
}

// ==================== 保存/加载光照控制 ====================
void saveLightControlsToFlash() {
  preferences.begin("light-control", false);
  
  for (int day = 0; day < 7; day++) {
    String prefix = "day" + String(day);
    preferences.putBool((prefix + "_manual").c_str(), lightControls[day].manualMode);
    preferences.putBool((prefix + "_enabled").c_str(), lightControls[day].enabled);
    preferences.putInt((prefix + "_startH").c_str(), lightControls[day].startHour);
    preferences.putInt((prefix + "_startM").c_str(), lightControls[day].startMinute);
    preferences.putInt((prefix + "_endH").c_str(), lightControls[day].endHour);
    preferences.putInt((prefix + "_endM").c_str(), lightControls[day].endMinute);
  }
  
  preferences.putFloat("targetLux", targetLux);
  preferences.end();
  Serial.println("✅ 光照控制设置已保存到闪存");
}

void loadLightControlsFromFlash() {
  preferences.begin("light-control", true);
  
  for (int day = 0; day < 7; day++) {
    String prefix = "day" + String(day);
    lightControls[day].manualMode = preferences.getBool((prefix + "_manual").c_str(), false);
    lightControls[day].enabled = preferences.getBool((prefix + "_enabled").c_str(), true);
    lightControls[day].startHour = preferences.getInt((prefix + "_startH").c_str(), 6);
    lightControls[day].startMinute = preferences.getInt((prefix + "_startM").c_str(), 0);
    lightControls[day].endHour = preferences.getInt((prefix + "_endH").c_str(), 22);
    lightControls[day].endMinute = preferences.getInt((prefix + "_endM").c_str(), 0);
  }
  
  targetLux = preferences.getFloat("targetLux", 10000.0);
  preferences.end();
  Serial.println("✅ 光照控制设置已从闪存加载");
}

// ==================== 加载报警阈值 ====================
void loadAlarmThresholds() {
  preferences.begin("alarm-threshold", true);
  
  tempAlarmThreshold = preferences.getFloat("tempAlarm", 45.0);
  tempChangeAlarmThreshold = preferences.getFloat("tempChange", 2.0);
  smokeAlarmThreshold = preferences.getFloat("smokeAlarm", 500.0);
  
  preferences.end();
  Serial.println("✅ 报警阈值已从闪存加载");
}

// ==================== 保存报警阈值 ====================
void saveAlarmThresholds() {
  preferences.begin("alarm-threshold", false);
  
  preferences.putFloat("tempAlarm", tempAlarmThreshold);
  preferences.putFloat("tempChange", tempChangeAlarmThreshold);
  preferences.putFloat("smokeAlarm", smokeAlarmThreshold);
  
  preferences.end();
  Serial.println("✅ 报警阈值已保存到闪存");
}

// ==================== 判断光照是否应该开启 ====================
bool shouldLightBeOn(int weekdayIndex) {
  if (weekdayIndex < 0 || weekdayIndex > 6) return false;
  
  LightControl control = lightControls[weekdayIndex];
  
  if (!control.enabled) return false;
  
  timeClient.update();
  int currentHour = timeClient.getHours();
  int currentMinute = timeClient.getMinutes();
  int currentTimeMinutes = currentHour * 60 + currentMinute;
  int startTimeMinutes = control.startHour * 60 + control.startMinute;
  int endTimeMinutes = control.endHour * 60 + control.endMinute;
  
  if (endTimeMinutes < startTimeMinutes) {
    return (currentTimeMinutes >= startTimeMinutes) || (currentTimeMinutes < endTimeMinutes);
  } else {
    return (currentTimeMinutes >= startTimeMinutes) && (currentTimeMinutes < endTimeMinutes);
  }
}

// ==================== 获取星期几名称 ====================
String getWeekdayName(int weekdayIndex) {
  const char* names[] = {"周日", "周一", "周二", "周三", "周四", "周五", "周六"};
  if (weekdayIndex >= 0 && weekdayIndex <= 6) {
    return String(names[weekdayIndex]);
  }
  return "未知";
}

// ==================== 判断是否在时间段内 ====================
bool isInTimePeriod(int startHour, int startMinute, int endHour, int endMinute) {
  timeClient.update();
  int currentHour = timeClient.getHours();
  int currentMinute = timeClient.getMinutes();
  int currentTimeMinutes = currentHour * 60 + currentMinute;
  int startTimeMinutes = startHour * 60 + startMinute;
  int endTimeMinutes = endHour * 60 + endMinute;
  
  // 处理跨越午夜的情况
  if (endTimeMinutes < startTimeMinutes) {
    return (currentTimeMinutes >= startTimeMinutes) || (currentTimeMinutes < endTimeMinutes);
  } else {
    return (currentTimeMinutes >= startTimeMinutes) && (currentTimeMinutes < endTimeMinutes);
  }
}

// ==================== 循环器控制函数（纯定时循环版） ====================
void controlCycleDevice() {
  // 如果处于紧急停止或火灾状态，直接返回
  if (emergencyStopActive || fireAlarm) return;
  
  // 如果设备是手动模式，由用户直接控制
  if (manualControl[3]) {
    // 手动模式：重置循环计时器
    if (cycleControl.cycleStartTime == 0) {
      cycleControl.cycleStartTime = millis();
      cycleControl.inOnPhase = true;
    }
    // 手动模式下，直接应用手动状态
    setRelay(3, manualDeviceState[3]);
    return;
  }
  
  // 自动模式：按时间循环
  unsigned long now = millis();
  
  if (cycleControl.cycleStartTime == 0) {
    // 第一次运行，初始化循环
    cycleControl.cycleStartTime = now;
    cycleControl.inOnPhase = true;
    setRelay(3, true);
    Serial.println("🔄 循环器：开始定时循环模式");
  }
  
  // 计算当前阶段的持续时间（毫秒）
  unsigned long currentDuration = now - cycleControl.cycleStartTime;
  unsigned long targetDuration;
  
  if (cycleControl.inOnPhase) {
    // 开启阶段
    targetDuration = cycleControl.onTimeMinutes * 60000UL;
    
    if (currentDuration >= targetDuration) {
      // 切换到关闭阶段
      cycleControl.inOnPhase = false;
      cycleControl.cycleStartTime = now;
      setRelay(3, false);
      Serial.printf("🔄 循环器：开启%02d分钟结束，切换到关闭阶段\n", cycleControl.onTimeMinutes);
    }
  } else {
    // 关闭阶段
    targetDuration = cycleControl.offTimeMinutes * 60000UL;
    
    if (currentDuration >= targetDuration) {
      // 切换到开启阶段
      cycleControl.inOnPhase = true;
      cycleControl.cycleStartTime = now;
      setRelay(3, true);
      Serial.printf("🔄 循环器：关闭%02d分钟结束，切换到开启阶段\n", cycleControl.offTimeMinutes);
    }
  }
  
  // 每5分钟打印一次状态
  static unsigned long lastStatusPrint = 0;
  if (now - lastStatusPrint > 300000) {
    Serial.printf("📊 循环器状态: 阶段=%s, 时间设置=开%02d分/关%02d分\n",
                 cycleControl.inOnPhase ? "开启" : "关闭",
                 cycleControl.onTimeMinutes, cycleControl.offTimeMinutes);
    
    unsigned long remaining;
    if (cycleControl.inOnPhase) {
      remaining = cycleControl.onTimeMinutes * 60000UL - currentDuration;
    } else {
      remaining = cycleControl.offTimeMinutes * 60000UL - currentDuration;
    }
    
    int remainingMinutes = remaining / 60000;
    int remainingSeconds = (remaining % 60000) / 1000;
    Serial.printf("   剩余时间: %02d分%02d秒\n", remainingMinutes, remainingSeconds);
    
    lastStatusPrint = now;
  }
}

// ==================== 更新光照控制 ====================
void updateLightControl() {
  // 如果处于紧急停止状态，直接返回
  if (emergencyStopActive) return;
  
  // 获取当前星期几
  timeClient.update();
  time_t rawTime = timeClient.getEpochTime();
  struct tm *timeInfo = localtime(&rawTime);
  int weekdayIndex = timeInfo->tm_wday;
  
  // 获取当前天的光照控制设置
  LightControl control = lightControls[weekdayIndex];
  
  // 判断当前是否在时间段内
  bool inTimePeriod = isInTimePeriod(
    control.startHour, control.startMinute, 
    control.endHour, control.endMinute
  );
  
  // 分别控制两个补光灯
  for (int i = 4; i <= 5; i++) {  // 控制补光灯1和补光灯2
    bool shouldBeOn = false;
    
    // 首先检查设备是否为手动模式
    if (manualControl[i]) {
      // 手动模式：直接使用manualDeviceState
      shouldBeOn = manualDeviceState[i];
    } else {
      // 自动模式：根据星期几的时间段控制
      if (control.manualMode) {
        // 手动模式（绿色或蓝色按钮）
        if (control.enabled) {
          // 模式1：手动开启模式（绿色按钮）
          shouldBeOn = inTimePeriod;
        } else {
          // 模式2：手动关闭模式（蓝色按钮）
          shouldBeOn = false;
        }
      } else {
        // 模式3：自动模式（灰色按钮）
        shouldBeOn = inTimePeriod && (currentLux < targetLux);
      }
    }
    
    // 执行控制（考虑火灾保护）
    bool finalState = shouldBeOn && !fireAlarm;
    setRelay(i, finalState);
  }
  
  // 每5分钟输出详细摘要
  static unsigned long lastSummaryTime = 0;
  if (millis() - lastSummaryTime > 300000) {
    Serial.println("\n📊 ======= 光照控制摘要 =======");
    Serial.printf("   星期：%s\n", getWeekdayName(weekdayIndex).c_str());
    
    // 显示当前模式
    String currentMode = "";
    if (control.manualMode) {
      currentMode = control.enabled ? "手动开启(绿色按钮)" : "手动关闭(蓝色按钮)";
    } else {
      currentMode = "自动(灰色按钮)";
    }
    Serial.printf("   控制模式：%s\n", currentMode.c_str());
    
    // 显示时间段
    Serial.printf("   时间段：%02d:%02d - %02d:%02d\n", 
                  control.startHour, control.startMinute,
                  control.endHour, control.endMinute);
    Serial.printf("   当前在时间段内：%s\n", inTimePeriod ? "是" : "否");
    
    // 显示光照信息
    Serial.printf("   当前光照：%.0f lux\n", currentLux);
    if (!control.manualMode || (control.manualMode && !control.enabled)) {
      Serial.printf("   目标光照：%.0f lux\n", targetLux);
    }
    
    Serial.println("=================================\n");
    lastSummaryTime = millis();
  }
}

// ==================== OLED初始化 ====================
void initOLED() {
  Serial.println("初始化OLED...");
  
  bool oledFound = false;
  
  Wire.beginTransmission(0x3C);
  if (Wire.endTransmission() == 0) {
    Serial.println("✅ 发现OLED地址: 0x3C");
    oledFound = true;
  }
  
  Wire.beginTransmission(0x3D);
  if (Wire.endTransmission() == 0) {
    Serial.println("✅ 发现OLED地址: 0x3D");
    oledFound = true;
  }
  
  if (oledFound) {
    if (oled.begin(SSD1306_SWITCHCAPVCC, 0x3C) || 
        oled.begin(SSD1306_SWITCHCAPVCC, 0x3D)) {
      oledAvailable = true;
      oled.clearDisplay();
      oled.setTextSize(1);
      oled.setTextColor(SSD1306_WHITE);
      oled.setCursor(0, 0);
      oled.println("组培室控制系统");
      oled.println("纯循环器版");
      oled.display();
      delay(1000);
      Serial.println("✅ OLED初始化成功!");
    } else {
      Serial.println("❌ OLED初始化失败");
    }
  } else {
    Serial.println("⚠️ 未检测到OLED，跳过初始化");
  }
}

// ==================== 初始化BH1750传感器 ====================
bool initBH1750() {
  Serial.print("初始化BH1750... ");
  
  Wire.beginTransmission(BH1750_ADDRESS);
  Wire.write(0x01);
  byte error = Wire.endTransmission();
  
  if (error != 0) {
    Serial.printf("❌ BH1750通信失败，错误码: %d\n", error);
    return false;
  }
  
  delay(10);
  
  Wire.beginTransmission(BH1750_ADDRESS);
  Wire.write(BH1750_CONTINUOUS_HIGH_RES_MODE);
  error = Wire.endTransmission();
  
  if (error != 0) {
    Serial.printf("❌ BH1750设置模式失败，错误码: %d\n", error);
    return false;
  }
  
  delay(10);
  
  Serial.println("✅ BH1750初始化成功");
  return true;
}

// ==================== 传感器初始化 ====================
void initSensors() {
  Serial.println("初始化传感器...");
  
  Wire.begin(SHT40_SDA, SHT40_SCL);
  Wire.setClock(40000);
  delay(500);
  
  Serial.print("初始化SHT40... ");
  
  for (int attempt = 0; attempt < 3; attempt++) {
    if (sht4.begin()) {
      sht40Connected = true;
      sht4.setPrecision(SHT4X_HIGH_PRECISION);
      Serial.println("✅ 成功");
      
      sensors_event_t humidity, temp;
      if (sht4.getEvent(&humidity, &temp)) {
        Serial.printf("测试读数: 温度=%.1f°C, 湿度=%.1f%%\n", 
                      temp.temperature, humidity.relative_humidity);
      }
      break;
    }
    delay(200);
    Serial.print("重试... ");
  }
  
  if (!sht40Connected) {
    Serial.println("❌ 失败，使用模拟数据");
  }
  
  Serial.println("\n🔍 BH1750检测和初始化");
  
  bh1750Connected = false;
  
  Serial.print("  检查地址0x23... ");
  Wire.beginTransmission(0x23);
  byte error = Wire.endTransmission();
  
  if (error == 0) {
    bh1750Address = 0x23;
    bh1750Connected = true;
    Serial.println("✅ 发现 (ADDR接地)");
  } else {
    Serial.println("❌ 未找到");
  }
  
  if (!bh1750Connected) {
    Serial.print("  检查地址0x5C... ");
    Wire.beginTransmission(0x5C);
    error = Wire.endTransmission();
    
    if (error == 0) {
      bh1750Address = 0x5C;
      bh1750Connected = true;
      Serial.println("✅ 发现 (ADDR接VCC)");
    } else {
      Serial.println("❌ 未找到");
    }
  }
  
  if (bh1750Connected) {
    Serial.print("  初始化BH1750... ");
    
    Wire.beginTransmission(bh1750Address);
    Wire.write(0x01);
    error = Wire.endTransmission();
    
    if (error == 0) {
      delay(10);
      
      Wire.beginTransmission(bh1750Address);
      Wire.write(0x07);
      error = Wire.endTransmission();
      
      if (error == 0) {
        delay(10);
        
        Wire.beginTransmission(bh1750Address);
        Wire.write(0x10);
        error = Wire.endTransmission();
        
        if (error == 0) {
          delay(180);
          Serial.println("✅ 成功");
          
          float testLux = readBH1750Sensor();
          if (testLux > 0) {
            Serial.printf("✅ 成功: %.0flux\n", testLux);
            currentLux = testLux;
          } else {
            Serial.println("❌ 失败");
            bh1750Connected = false;
          }
        } else {
          Serial.println("❌ 设置模式失败");
          bh1750Connected = false;
        }
      } else {
        Serial.println("❌ 重置失败");
        bh1750Connected = false;
      }
    } else {
      Serial.println("❌ 电源上电失败");
      bh1750Connected = false;
    }
  }
  
  if (!bh1750Connected) {
    Serial.println("⚠️ BH1750未连接，使用模拟光照数据");
  }
  
  pinMode(MQ2_PIN, INPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(ALARM_LED_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);
  digitalWrite(ALARM_LED_PIN, LOW);
  
  for (int i = 0; i < 10; i++) {
    tempHistory[i] = 25.0;
  }
  
  Serial.println("✅ 所有传感器和报警装置初始化完成");
}

float readBH1750Sensor() {
  if (!bh1750Connected) {
    return 0.0;
  }
  
  Wire.requestFrom((uint8_t)bh1750Address, (uint8_t)2);
  
  unsigned long startTime = millis();
  while (Wire.available() < 2) {
    if (millis() - startTime > 100) {
      Serial.println("⚠️ BH1750读取超时");
      return 0.0;
    }
    delay(1);
  }
  
  if (Wire.available() >= 2) {
    uint16_t rawValue = Wire.read() << 8;
    rawValue |= Wire.read();
    
    float luxValue = rawValue / 1.2;
    
    static int luxPrintCount = 0;
    if (luxPrintCount++ % 30 == 0) {
      Serial.printf("🌞 BH1750传感器: 地址=0x%02X, 原始值=%d, 光照强度=%.0flux\n", 
                    bh1750Address, rawValue, luxValue);
    }
    
    if (luxValue < 0 || luxValue > 65535) {
      return 0.0;
    }
    
    return luxValue;
  } else {
    int availableBytes = Wire.available();
    Serial.printf("❌ BH1750数据不完整 (只有%d字节)\n", availableBytes);
    return 0.0;
  }
}

// ==================== 读取所有传感器数据 ====================
void readAllSensors() {
  if (sht40Connected) {
    sensors_event_t humidity, temp;
    if (sht4.getEvent(&humidity, &temp)) {
      currentTemp = temp.temperature;
      currentHumi = humidity.relative_humidity;
      
      tempHistory[tempHistoryIndex] = currentTemp;
      tempHistoryIndex = (tempHistoryIndex + 1) % 10;
    }
  } else {
    currentTemp = 24.5 + (random(-50, 51) * 0.01);
    currentHumi = 55.0 + (random(-100, 101) * 0.01);
  }
  
  readMQ2Sensor();
  
  if (bh1750Connected) {
    float lux = readBH1750Sensor();
    if (lux > 0) {
      currentLux = lux;
      static int failCount = 0;
      failCount = 0;
    } else {
      static int failCount = 0;
      static unsigned long lastRetryTime = 0;
      unsigned long now = millis();
      
      if (failCount < 3 && (now - lastRetryTime > 5000)) {
        Serial.println("⚠️ BH1750读取失败，尝试重新初始化");
        bh1750Connected = initBH1750();
        lastRetryTime = now;
        failCount++;
      } else if (failCount >= 3) {
        bh1750Connected = false;
        Serial.println("❌ BH1750多次读取失败，切换到模拟数据");
        failCount = 0;
      }
    }
  }
  
  if (!bh1750Connected) {
    static unsigned long lastSimUpdate = 0;
    if (millis() - lastSimUpdate > 10000) {
      timeClient.update();
      int hour = timeClient.getHours();
      
      if (hour >= 6 && hour < 18) {
        currentLux = 5000 + random(0, 15001);
      } else if (hour >= 18 && hour < 22) {
        currentLux = 1000 + random(0, 4001);
      } else {
        currentLux = random(0, 501);
      }
      
      Serial.printf("📊 模拟光照数据: %.0flux (时间: %02d:00)\n", currentLux, hour);
      lastSimUpdate = millis();
    }
  }
  
  static int readCount = 0;
  if (readCount++ % 10 == 0) {
    Serial.printf("📊 传感器数据: 温度=%.1f°C, 湿度=%.1f%%, 光照=%.0flux, 烟雾=%.0f\n", 
                  currentTemp, currentHumi, currentLux, smokeValue);
  }
}

// ==================== 读取MQ2传感器 ====================
void readMQ2Sensor() {
  int rawValue = analogRead(MQ2_PIN);
  smokeValue = rawValue;
  
  static int smokePrintCount = 0;
  if (smokePrintCount++ % 30 == 0) {
    Serial.printf("🔥 MQ2传感器: 原始值=%d, 烟雾浓度=%.0f\n", rawValue, smokeValue);
  }
}

// ==================== 检查火灾报警 ====================
void checkFireAlarm() {
  static unsigned long lastAlarmCheck = 0;
  unsigned long now = millis();
  
  if (now - lastAlarmCheck < 2000) return;
  lastAlarmCheck = now;
  
  float tempSum = 0;
  float tempSumSq = 0;
  for (int i = 0; i < 10; i++) {
    tempSum += tempHistory[i];
    tempSumSq += tempHistory[i] * tempHistory[i];
  }
  
  float avgTemp = tempSum / 10;
  float tempStdDev = sqrt((tempSumSq / 10) - (avgTemp * avgTemp));
  float tempChangeRate = tempStdDev * 6;
  
  if (tempChangeRate > maxTempChange) {
    maxTempChange = tempChangeRate;
  }
  
  int newAlarmLevel = 0;
  String newAlarmMessage = "";
  
  bool highTemp = currentTemp > tempAlarmThreshold;
  bool rapidTempChange = tempChangeRate > tempChangeAlarmThreshold;
  bool highSmoke = smokeValue > smokeAlarmThreshold;
  
  if (highTemp && rapidTempChange && highSmoke) {
    newAlarmLevel = 3;
    newAlarmMessage = "🚨 检测到火灾！温度:" + String(currentTemp, 1) + 
                      "°C, 变化率:" + String(tempChangeRate, 1) + 
                      "°C/分钟, 烟雾:" + String(smokeValue, 0);
  } else if (highTemp && highSmoke) {
    newAlarmLevel = 2;
    newAlarmMessage = "⚠️ 高温+烟雾警报！温度:" + String(currentTemp, 1) + 
                      "°C, 烟雾:" + String(smokeValue, 0);
  } else if (highTemp && rapidTempChange) {
    newAlarmLevel = 2;
    newAlarmMessage = "⚠️ 快速升温警报！温度:" + String(currentTemp, 1) + 
                      "°C, 变化率:" + String(tempChangeRate, 1) + "°C/分钟";
  } else if (highTemp) {
    newAlarmLevel = 1;
    newAlarmMessage = "⚠️ 高温警报！温度:" + String(currentTemp, 1) + "°C";
  } else if (highSmoke) {
    newAlarmLevel = 1;
    newAlarmMessage = "⚠️ 烟雾警报！烟雾浓度:" + String(smokeValue, 0);
  } else if (rapidTempChange) {
    newAlarmLevel = 1;
    newAlarmMessage = "⚠️ 温度快速变化！变化率:" + String(tempChangeRate, 1) + "°C/分钟";
  }
  
  if (newAlarmLevel != alarmLevel) {
    alarmLevel = newAlarmLevel;
    alarmMessage = newAlarmMessage;
    
    if (alarmLevel > 0) {
      // 只有3级报警才触发火灾模式
      fireAlarm = (alarmLevel == 3);
      alarmStartTime = now;
      
      Serial.println("\n" + alarmMessage);
      
      if (alarmLevel == 3) {
        soundAlarm(true);
        emergencyFireProcedure();
      } else if (alarmLevel == 2) {
        soundAlarm(true);
        delay(2000);
        soundAlarm(false);
      } else if (alarmLevel == 1) {
        soundAlarm(true);
        delay(500);
        soundAlarm(false);
      }
    } else {
      fireAlarm = false;
      alarmMessage = "";
      soundAlarm(false);
      Serial.println("✅ 报警解除，系统恢复正常");
    }
  }
  
  if (fireAlarm) {
    if (now - alarmStartTime > 30000) {
      if (!(highTemp && rapidTempChange && highSmoke)) {
        fireAlarm = false;
        alarmLevel = 0;
        alarmMessage = "";
        soundAlarm(false);
        Serial.println("✅ 火灾报警解除");
      } else {
        soundAlarm((now / 1000) % 2 == 0);
      }
    }
  }
  
  static unsigned long lastStatusPrint = 0;
  if (now - lastStatusPrint > 30000) {
    if (alarmLevel > 0) {
      Serial.printf("🚨 当前报警等级: %d, 温度变化率: %.2f°C/分钟, 最大变化率: %.2f°C/分钟\n",
                    alarmLevel, tempChangeRate, maxTempChange);
    }
    lastStatusPrint = now;
  }
}

// ==================== 火灾应急处理程序 ====================
void emergencyFireProcedure() {
  Serial.println("🚨 执行火灾应急处理程序...");
  
  setRelay(0, false);  // 关闭加热器
  setRelay(1, false);  // 关闭制冷器
  setRelay(4, false);  // 关闭补光灯1
  setRelay(5, false);  // 关闭补光灯2
  setRelay(6, false);  // 关闭UV灯
  setRelay(7, true);   // 开启进气扇
  setRelay(8, true);   // 开启排气扇
  setRelay(9, true);   // 开启内循环扇
  setRelay(2, false);  // 关闭加湿器
  setRelay(3, false);  // 关闭循环器
  
  Serial.println("✅ 火灾应急处理程序执行完成");
}

// ==================== 控制系统逻辑 ====================
void controlSystem() {
  // 调试温度控制
  debugTemperatureControl();
  
  if (emergencyStopActive) {
    static unsigned long lastEmergencyLog = 0;
    if (millis() - lastEmergencyLog > 10000) {
      Serial.println("⚠️ 紧急停止模式激活，所有设备控制被禁用");
      lastEmergencyLog = millis();
    }
    return;
  }
  
  if (fireAlarm) {
    static unsigned long lastFireLog = 0;
    if (millis() - lastFireLog > 10000) {
      Serial.println("🔥 火灾报警激活，执行火灾应急程序");
      lastFireLog = millis();
    }
    return;
  }
  
  // ============ 温度控制 ============
  // 加热器控制（索引0）
  if (!manualControl[0]) {
    // 计算温度差
    float tempDiff = targetTemp - currentTemp;
    
    // 如果温度低于下限，开启加热器
    if (tempDiff > tempThreshold) {
      setRelay(0, true);
      Serial.printf("🔥 加热器: 开启 (温度差: +%.2f°C)\n", tempDiff);
    } 
    // 如果温度达到或超过目标温度，关闭加热器
    else if (tempDiff <= 0) {
      setRelay(0, false);
      Serial.printf("🔥 加热器: 关闭 (温度差: %.2f°C)\n", tempDiff);
    }
    // 在阈值范围内保持当前状态
  }
  
  // 制冷器控制（索引1）
  if (!manualControl[1]) {
    // 计算温度差
    float tempDiff = currentTemp - targetTemp;
    
    // 如果温度高于上限，开启制冷器
    if (tempDiff > tempThreshold) {
      setRelay(1, true);
      Serial.printf("❄️ 制冷器: 开启 (温度差: +%.2f°C)\n", tempDiff);
    } 
    // 如果温度达到或低于目标温度，关闭制冷器
    else if (tempDiff <= 0) {
      setRelay(1, false);
      Serial.printf("❄️ 制冷器: 关闭 (温度差: %.2f°C)\n", tempDiff);
    }
    // 在阈值范围内保持当前状态
  }

  // ============ 湿度控制 ============
  // 加湿器部分 - 设备索引2
  if (!manualControl[2]) {  // 加湿器自动模式
    if (currentHumi < targetHumi - humiThreshold) {
      // 湿度过低：开启加湿器
      setRelay(2, true);
    } else if (currentHumi > targetHumi + humiThreshold) {
      // 湿度过高：关闭加湿器
      setRelay(2, false);
    }
  }

  // 通风系统湿度控制（进气扇7，排气扇8）
  for (int i = 7; i <= 8; i++) {
    if (!manualControl[i]) {  // 自动模式
      float humiDiff = currentHumi - targetHumi;
      
      if (humiDiff > humiThreshold * 1.5) {
        // 湿度过高：开启通风（强力排湿）
        setRelay(i, true);
      } else if (humiDiff < -humiThreshold * 1.5) {
        // 湿度过低：关闭通风（保持湿度）
        setRelay(i, false);
      } else if (humiDiff > humiThreshold) {
        // 湿度略高：间歇通风（温和排湿）
        bool shouldVentilate = (millis() / 1000) % 60 < 20;
        setRelay(i, shouldVentilate);
      } else if (humiDiff < -humiThreshold) {
        // 湿度略低：保持通风关闭
        setRelay(i, false);
      }
    }
  }
  
  // 内循环扇控制
  if (!manualControl[9]) {
    float humiDiff = currentHumi - targetHumi;
    
    if (fabs(humiDiff) > humiThreshold) {
      // 湿度偏离较大：开启内循环帮助均匀分布
      setRelay(9, true);
    } else {
      // 湿度稳定：间歇运行节省能源
      bool shouldCirculate = (millis() / 1000) % 300 < 60;
      setRelay(9, shouldCirculate);
    }
  }
  
  // 循环器控制（纯定时循环）
  controlCycleDevice();
  
  // 光照控制
  updateLightControl();
  
  // UV灯控制
  if (!manualControl[6]) {
    setRelay(6, false);
  }
  
  // 处理手动控制的设备
  for (int i = 0; i < RELAY_COUNT; i++) {
    if (manualControl[i]) {
      setRelay(i, manualDeviceState[i]);
    }
  }
}

// ==================== 设置继电器状态 ====================
void setRelay(int index, bool state, bool force) {
  if (index >= 0 && index < RELAY_COUNT) {
    // 获取当前实际状态
    bool currentState = digitalRead(RELAY_PINS[index]) == HIGH;
    
    // 只有在状态确实改变时才操作（除非强制）
    if (force || currentState != state) {
      digitalWrite(RELAY_PINS[index], state ? HIGH : LOW);
      relayStates[index] = state;
      
      // 如果是手动模式，确保manualDeviceState同步
      if (manualControl[index]) {
        manualDeviceState[index] = state;
      }
      
      static unsigned long lastPrintTime[RELAY_COUNT] = {0};
      unsigned long now = millis();
      
      if (now - lastPrintTime[index] > 3000) { // 每3秒输出一次
        Serial.printf("🔌 继电器%d[%s]: %s → %s (模式: %s)\n", 
                      index, 
                      RELAY_NAMES[index].c_str(),
                      currentState ? "ON" : "OFF",
                      state ? "ON" : "OFF",
                      manualControl[index] ? "手动" : "自动");
        lastPrintTime[index] = now;
      }
    }
  }
}

bool getRelayState(int index) {
  if (index >= 0 && index < RELAY_COUNT) {
    return digitalRead(RELAY_PINS[index]) == HIGH;
  }
  return false;
}

// ==================== 紧急停止所有设备 ====================
void emergencyStopAllDevices() {
  Serial.println("🚨 紧急停止所有设备！");
  emergencyStopActive = true;
  
  for (int i = 0; i < RELAY_COUNT; i++) {
    setRelay(i, false, true);  // 强制关闭所有设备
  }
  
  soundAlarm(false);
  
  Serial.println("✅ 所有设备已停止，紧急停止模式已激活");
}

// ==================== 恢复正常控制 ====================
void restoreNormalControl() {
  Serial.println("✅ 恢复正常控制模式");
  emergencyStopActive = false;
}

// ==================== 报警声音控制 ====================
void soundAlarm(bool enable) {
  if (enable) {
    digitalWrite(BUZZER_PIN, LOW);
    digitalWrite(ALARM_LED_PIN, HIGH);
  } else {
    digitalWrite(BUZZER_PIN, HIGH);
    digitalWrite(ALARM_LED_PIN, LOW);
  }
}

// ==================== 更新报警状态 ====================
void updateAlarmStatus() {
  static unsigned long lastUpdate = 0;
  unsigned long now = millis();
  
  if (now - lastUpdate > 10000) {
    if (alarmLevel > 0) {
      Serial.printf("🚨 当前报警: %s (等级: %d)\n", alarmMessage.c_str(), alarmLevel);
    }
    lastUpdate = now;
  }
}

// ==================== WiFi连接 ====================
void connectWiFi() {
  Serial.println("连接WiFi...");
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  
  Serial.print("连接中");
  int attempts = 0;
  while (WiFi.status() != WL_CONNECTED && attempts < 30) {
    delay(500);
    Serial.print(".");
    attempts++;
  }
  Serial.println();
  
  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("\n✅ WiFi连接成功!");
    Serial.print("IP地址: ");
    Serial.println(WiFi.localIP());
    
    Serial.println("🕒 初始化NTP时间同步...");
    timeClient.begin();
    timeClient.forceUpdate();
    Serial.println("✅ NTP时间同步初始化完成");
  } else {
    Serial.println("\n❌ WiFi连接失败!");
    Serial.print("状态码: ");
    Serial.println(WiFi.status());
    
    Serial.println("启动AP热点模式...");
    WiFi.softAP("ESP32_LabControl", "12345678");
    Serial.print("AP热点IP: ");
    Serial.println(WiFi.softAPIP());
  }
}

// ==================== OLED显示更新 ====================
void updateOLEDDisplay() {
  if (!oledAvailable) return;
  
  oled.clearDisplay();
  
  oled.setTextSize(1);
  oled.setCursor(0, 0);
  oled.print(currentTime);
  
  if (alarmLevel > 0) {
    oled.setCursor(90, 0);
    if (alarmLevel == 3) {
      oled.print("🔥");
    } else if (alarmLevel == 2) {
      oled.print("⚠️");
    } else {
      oled.print("⚠");
    }
  }
  
  oled.setTextSize(2);
  oled.setCursor(0, 10);
  oled.print("T:");
  oled.print(currentTemp, 1);
  oled.print("C");
  
  oled.setCursor(0, 30);
  oled.print("H:");
  oled.print(currentHumi, 0);
  oled.print("%");
  
  oled.setTextSize(1);
  oled.setCursor(0, 50);
  oled.print("L:");
  oled.print((int)currentLux);
  oled.print("lx");
  
  oled.setCursor(64, 50);
  oled.print("S:");
  oled.print((int)smokeValue);
  
  oled.setCursor(100, 50);
  String weekday = getWeekday();
  oled.print(weekday);
  
  oled.display();
}

// ==================== 精美网页界面（调整布局版） ====================
void sendWebPage() {
  String html = R"HTML(
<!DOCTYPE html>
<html lang="zh-CN">
<head>
    <meta charset="UTF-8">
    <meta name="viewport" content="width=device-width, initial-scale=1.0">
    <title>🌿 组培室智能控制系统</title>
    <link rel="stylesheet" href="https://cdnjs.cloudflare.com/ajax/libs/font-awesome/6.4.0/css/all.min.css">
    <style>
        :root { 
          --primary: #2ecc71; 
          --secondary: #3498db; 
          --danger: #e74c3c; 
          --warning: #f39c12;
          --alarm-critical: #e74c3c;
          --alarm-high: #e67e22;
          --alarm-medium: #f1c40f;
          --alarm-low: #3498db;
          --dark: #2c3e50; 
          --light: #ecf0f1; 
          --light-on: #2ecc71;
          --light-off: #3498db;
          --cycle-color: #9b59b6;
        }
        * { margin: 0; padding: 0; box-sizing: border-box; }
        body { font-family: 'Microsoft YaHei', sans-serif; background: #f5f5f5; min-height: 100vh; padding: 20px; }
        .container { max-width: 1200px; margin: 0 auto; }
        .header { background: white; border-radius: 15px; padding: 25px; margin-bottom: 20px; text-align: center; box-shadow: 0 5px 15px rgba(0,0,0,0.08); }
        .header h1 { color: var(--primary); font-size: 2.2rem; margin-bottom: 10px; }
        .status-bar { display: flex; gap: 10px; margin-top: 15px; flex-wrap: wrap; justify-content: center; }
        .status-item { background: var(--light); padding: 8px 16px; border-radius: 20px; font-size: 0.85rem; display: flex; align-items: center; gap: 6px; }
        
        .time-display { 
            font-family: 'Courier New', monospace;
            font-size: 1.1rem;
            font-weight: bold;
            color: #2c3e50;
            padding: 8px 15px;
            background: linear-gradient(135deg, #667eea 0%, #764ba2 100%);
            color: white;
            border-radius: 10px;
            display: inline-flex;
            align-items: center;
            gap: 8px;
            margin-top: 10px;
        }
        
        .emergency-status {
            background: linear-gradient(135deg, #ff6b6b 0%, #ee5a24 100%);
            color: white;
            padding: 8px 15px;
            border-radius: 10px;
            font-weight: bold;
            display: inline-flex;
            align-items: center;
            gap: 8px;
            margin-top: 10px;
            animation: pulse 1s infinite;
        }
        
        .alarm-status {
            margin-top: 10px;
            padding: 10px 15px;
            border-radius: 10px;
            font-weight: bold;
            display: inline-flex;
            align-items: center;
            gap: 10px;
            animation: pulse 2s infinite;
        }
        .alarm-critical {
            background-color: #e74c3c;
            color: white;
            border: 3px solid #c0392b;
        }
        .alarm-high {
            background-color: #e67e22;
            color: white;
            border: 3px solid #d35400;
        }
        .alarm-medium {
            background-color: #f1c40f;
            color: #2c3e50;
            border: 3px solid #f39c12;
        }
        .alarm-low {
            background-color: #3498db;
            color: white;
            border: 3px solid #2980b9;
        }
        @keyframes pulse {
            0% { opacity: 1; }
            50% { opacity: 0.7; }
            100% { opacity: 1; }
        }
        
        .monitor-grid { 
            display: grid; 
            grid-template-columns: repeat(auto-fit, minmax(280px, 1fr)); 
            gap: 20px; 
            margin-bottom: 25px; 
        }
        .card { 
            background: white; 
            border-radius: 15px; 
            padding: 20px; 
            box-shadow: 0 5px 15px rgba(0,0,0,0.05); 
            transition: all 0.3s ease; 
        }
        .card:hover { transform: translateY(-3px); box-shadow: 0 8px 20px rgba(0,0,0,0.1); }
        .card-header { 
            display: flex; 
            justify-content: space-between; 
            align-items: center; 
            margin-bottom: 15px; 
            padding-bottom: 10px; 
            border-bottom: 1px solid #eee; 
        }
        .card-title { 
            font-size: 1.2rem; 
            font-weight: 600; 
            color: var(--dark); 
        }
        .card-icon { 
            font-size: 1.5rem; 
            color: var(--primary); 
        }
        .data-value { 
            font-size: 2.5rem; 
            font-weight: 700; 
            color: var(--dark); 
            line-height: 1; 
            margin: 8px 0; 
        }
        .data-unit { 
            font-size: 1rem; 
            color: #95a5a6; 
            margin-left: 3px; 
        }
        .progress-bar { 
            height: 8px; 
            background: #e0e0e0; 
            border-radius: 4px; 
            overflow: hidden; 
            margin: 12px 0; 
        }
        .progress-fill { 
            height: 100%; 
            background: var(--primary); 
            border-radius: 4px; 
            transition: width 0.5s ease; 
        }
        
        .control-panel { grid-column: 1 / -1; }
        .relay-grid { 
            display: grid; 
            grid-template-columns: repeat(auto-fill, minmax(220px, 1fr)); 
            gap: 15px; 
            margin-top: 15px; 
        }
        .relay-card { 
            background: var(--light); 
            border-radius: 10px; 
            padding: 15px; 
            text-align: center; 
            transition: all 0.3s ease; 
            border: 2px solid transparent; 
        }
        .relay-card:hover { border-color: var(--primary); }
        .relay-card.active { background: var(--primary); color: white; }
        .relay-card.cycle-active { background: var(--cycle-color); color: white; }
        .relay-icon { font-size: 1.8rem; margin-bottom: 8px; }
        .button-group { display: flex; gap: 10px; margin-top: 12px; flex-wrap: wrap; }
        button { 
            background: var(--primary); 
            color: white; 
            border: none; 
            padding: 12px 20px; 
            border-radius: 8px; 
            font-size: 0.95rem; 
            cursor: pointer; 
            transition: all 0.3s ease; 
            display: flex; 
            align-items: center; 
            gap: 8px; 
            justify-content: center; 
        }
        button:hover { opacity: 0.9; transform: translateY(-2px); }
        .button-secondary { background: var(--secondary); }
        .button-danger { background: var(--danger); }
        .button-warning { background: var(--warning); }
        .button-cycle { background: var(--cycle-color); }
        .control-mode-buttons { display: flex; gap: 5px; margin-top: 10px; }
        .mode-btn { padding: 6px 12px; font-size: 0.85rem; border-radius: 5px; }
        .auto-btn.active { background: var(--primary); }
        .manual-btn.active { background: var(--secondary); }
        .settings-grid { 
            display: grid; 
            grid-template-columns: repeat(auto-fit, minmax(250px, 1fr)); 
            gap: 15px; 
            margin-top: 15px; 
        }
        .setting-item { display: flex; flex-direction: column; }
        .setting-item label { font-size: 0.9rem; margin-bottom: 5px; color: var(--dark); }
        .setting-item input, .setting-item select { 
            padding: 8px; 
            border: 1px solid #ddd; 
            border-radius: 5px; 
            font-size: 0.9rem; 
        }
        
        .cycle-control-section {
            background: linear-gradient(135deg, #f5e6ff 0%, #e0d1f0 100%);
            border-radius: 10px;
            padding: 20px;
            margin-top: 20px;
            border-left: 4px solid var(--cycle-color);
        }
        .cycle-control-section h3 {
            color: var(--cycle-color);
            margin-bottom: 15px;
            display: flex;
            align-items: center;
            gap: 10px;
        }
        .cycle-status-display {
            background: white;
            border-radius: 10px;
            padding: 15px;
            margin: 15px 0;
            text-align: center;
            border: 2px solid #e0d1f0;
        }
        .cycle-time-settings {
            display: grid;
            grid-template-columns: repeat(auto-fit, minmax(200px, 1fr));
            gap: 15px;
            margin-top: 15px;
        }
        
        .threshold-controls {
            background: #f8f9fa;
            border-radius: 10px;
            padding: 20px;
            margin-top: 20px;
            border-left: 4px solid #2ecc71;
        }
        .threshold-controls h3 {
            margin-bottom: 15px;
            color: var(--dark);
            display: flex;
            align-items: center;
            gap: 10px;
        }
        
        .alarm-monitor {
            background: #f8f9fa;
            border-radius: 10px;
            padding: 20px;
            margin-top: 15px;
            border-left: 4px solid var(--danger);
        }
        .alarm-indicators {
            display: grid;
            grid-template-columns: repeat(auto-fit, minmax(150px, 1fr));
            gap: 15px;
            margin-top: 15px;
        }
        .alarm-indicator {
            text-align: center;
            padding: 15px;
            border-radius: 10px;
            background: white;
            box-shadow: 0 3px 10px rgba(0,0,0,0.05);
        }
        .alarm-indicator.critical { border: 2px solid var(--alarm-critical); }
        .alarm-indicator.high { border: 2px solid var(--alarm-high); }
        .alarm-indicator.medium { border: 2px solid var(--alarm-medium); }
        .alarm-indicator.low { border: 2px solid var(--alarm-low); }
        .alarm-value {
            font-size: 2rem;
            font-weight: bold;
            margin: 10px 0;
        }
        
        .light-control-section {
            background: #f8f9fa;
            border-radius: 10px;
            padding: 20px;
            margin-top: 15px;
            border-left: 4px solid #3498db;
        }
        .weekday-buttons {
            display: grid;
            grid-template-columns: repeat(7, 1fr);
            gap: 10px;
            margin-bottom: 20px;
        }
        .weekday-btn {
            padding: 15px 5px;
            border: none;
            border-radius: 10px;
            cursor: pointer;
            transition: all 0.3s ease;
            text-align: center;
            font-weight: bold;
            display: flex;
            flex-direction: column;
            align-items: center;
            gap: 5px;
        }
        .weekday-btn:hover {
            transform: translateY(-3px);
            box-shadow: 0 5px 15px rgba(0,0,0,0.1);
        }
        .weekday-btn.on {
            background-color: var(--light-on);
            color: white;
        }
        .weekday-btn.off {
            background-color: var(--light-off);
            color: white;
        }
        .weekday-btn.auto {
            background-color: #ecf0f1;
            color: var(--dark);
        }
        .weekday-btn.current-day {
            border: 3px solid #f39c12;
        }
        
        .light-control-guide {
            display: flex;
            justify-content: center;
            gap: 20px;
            margin: 15px 0;
            padding: 15px;
            background: white;
            border-radius: 10px;
            flex-wrap: wrap;
        }
        .guide-item {
            display: flex;
            align-items: center;
            gap: 8px;
            font-size: 0.9rem;
            color: #666;
        }
        .color-box {
            width: 20px;
            height: 20px;
            border-radius: 4px;
            border: 1px solid #ddd;
        }
        .color-green {
            background-color: #2ecc71;
            border-color: #27ae60;
        }
        .color-blue {
            background-color: #3498db;
            border-color: #2980b9;
        }
        .color-purple {
            background-color: #9b59b6;
            border-color: #8e44ad;
        }
        .color-gray {
            background-color: #ecf0f1;
        }
        
        .light-time-settings {
            display: grid;
            grid-template-columns: repeat(auto-fit, minmax(150px, 1fr));
            gap: 15px;
            margin-top: 15px;
        }
        .time-input-group {
            display: flex;
            align-items: center;
            gap: 5px;
        }
        .time-input {
            width: 60px;
            text-align: center;
            padding: 8px;
            border: 1px solid #ddd;
            border-radius: 5px;
        }
        
        .threshold-settings {
            background: #f8f9fa;
            border-radius: 10px;
            padding: 20px;
            margin-top: 20px;
            border-left: 4px solid #e74c3c;
        }
        
        .footer-buttons {
            display: grid;
            grid-template-columns: 1fr 1fr;
            gap: 15px;
            margin-top: 20px;
        }
        
        .input-modified {
            border: 2px solid #f39c12 !important;
            background-color: #fef9e7 !important;
        }
        
        @media (max-width: 768px) { 
            .monitor-grid, .relay-grid, .settings-grid { grid-template-columns: 1fr; } 
            .time-display { font-size: 0.9rem; padding: 6px 10px; }
            .weekday-buttons {
                grid-template-columns: repeat(4, 1fr);
            }
            .light-time-settings {
                grid-template-columns: 1fr;
            }
            .alarm-indicators {
                grid-template-columns: repeat(2, 1fr);
            }
            .light-control-guide {
                flex-direction: column;
                align-items: center;
                gap: 10px;
            }
            .footer-buttons {
                grid-template-columns: 1fr;
            }
            .cycle-time-settings {
                grid-template-columns: 1fr;
            }
        }
        @media (max-width: 480px) {
            .weekday-buttons {
                grid-template-columns: repeat(2, 1fr);
            }
            .alarm-indicators {
                grid-template-columns: 1fr;
            }
        }
    </style>
</head>
<body>
    <div class="container">
        <div class="header">
            <h1><i class="fas fa-seedling"></i> 组培室智能控制系统</h1>
            <p>实时监控 | 智能控制 | 循环器功能</p>
            
            <div class="time-display">
                <i class="fas fa-clock"></i>
                <span id="current-date">2024/01/01</span>
                <span id="current-time">00:00:00</span>
            </div>
            
            <div id="emergency-display" style="margin-top: 15px;"></div>
            
            <div id="alarm-display" style="margin-top: 15px;"></div>
            
            <div class="status-bar">
                <div class="status-item"><i class="fas fa-wifi" id="wifi-icon"></i><span id="wifi-status">连接中</span></div>
                <div class="status-item"><i class="fas fa-microchip"></i><span id="system-status">正常</span></div>
                <div class="status-item"><i class="fas fa-clock"></i><span id="uptime">0h 0m</span></div>
                <div class="status-item"><i class="fas fa-shield-alt"></i><span id="alarm-status">正常</span></div>
            </div>
        </div>
        
        <div class="monitor-grid">
            <div class="card">
                <div class="card-header">
                    <div class="card-title">温度监控</div>
                    <div class="card-icon"><i class="fas fa-thermometer-half"></i></div>
                </div>
                <div class="data-value" id="temp-value">--<span class="data-unit">°C</span></div>
                <div class="progress-bar">
                    <div class="progress-fill" id="temp-progress" style="width: 50%"></div>
                </div>
                <div>
                    <small>目标: <span id="temp-target">25.0°C</span> | 阈值: <span id="temp-threshold-value">0.5°C</span></small>
                </div>
                <div style="margin-top: 10px; font-size: 0.9rem; color: #666;">
                    <i class="fas fa-chart-line"></i> 变化率: <span id="temp-change-rate">0.0</span> °C/分钟
                </div>
            </div>
            
            <div class="card">
                <div class="card-header">
                    <div class="card-title">湿度监控</div>
                    <div class="card-icon"><i class="fas fa-tint"></i></div>
                </div>
                <div class="data-value" id="humi-value">--<span class="data-unit">%RH</span></div>
                <div class="progress-bar">
                    <div class="progress-fill" id="humi-progress" style="width: 50%"></div>
                </div>
                <div>
                    <small>目标: <span id="humi-target">60.0%</span> | 阈值: <span id="humi-threshold-value">3.0%</span></small>
                </div>
            </div>
            
            <div class="card">
                <div class="card-header">
                    <div class="card-title">光照控制状态</div>
                    <div class="card-icon"><i class="fas fa-lightbulb"></i></div>
                </div>
                <div style="text-align: center; padding: 15px 0;">
                    <div style="font-size: 2.5rem; margin-bottom: 10px;" id="light-icon">
                        <i class="fas fa-lightbulb"></i>
                    </div>
                    <div style="font-size: 1.2rem; font-weight: bold; margin-bottom: 10px;" id="light-state-text">
                        自动模式
                    </div>
                    <div style="color: #7f8c8d; font-size: 0.9rem;">
                        光照强度: <span id="light-lux">0</span> lux
                    </div>
                    <div style="color: #95a5a6; font-size: 0.85rem; margin-top: 5px;">
                        目标光照: <span id="target-lux-display">10000</span> lux
                    </div>
                </div>
            </div>
            
            <div class="card">
                <div class="card-header">
                    <div class="card-title">烟雾监控</div>
                    <div class="card-icon"><i class="fas fa-smog"></i></div>
                </div>
                <div class="data-value" id="smoke-value">--<span class="data-unit"></span></div>
                <div class="progress-bar">
                    <div class="progress-fill" id="smoke-progress" style="width: 0%"></div>
                </div>
                <div style="margin-top: 10px;">
                    <small>阈值: <span id="smoke-threshold">500</span> | 状态: <span id="smoke-status">正常</span></small>
                </div>
                <div style="margin-top: 10px; font-size: 0.9rem; color: #666;">
                    <i class="fas fa-fire"></i> 火灾风险: <span id="fire-risk">低</span>
                </div>
            </div>
        </div>
        
        <div class="card control-panel">
            <div class="card-header"><div class="card-title">设备控制</div><div class="card-icon"><i class="fas fa-sliders-h"></i></div></div>
            <div class="relay-grid" id="relay-grid"></div>
        </div>
        
        <div class="card">
            <div class="card-header"><div class="card-title">系统设置</div><div class="card-icon"><i class="fas fa-cog"></i></div></div>
            <div class="settings-grid">
                <div class="setting-item">
                    <label>目标温度 (°C)</label>
                    <input type="number" id="target-temp" value="25.0" step="0.1" min="15" max="35" class="setting-input">
                </div>
                <div class="setting-item">
                    <label>目标湿度 (%RH)</label>
                    <input type="number" id="target-humi" value="60.0" step="1" min="30" max="90" class="setting-input">
                </div>
                <div class="setting-item">
                    <label>光照目标值 (lux)</label>
                    <input type="number" id="target-lux" value="10000" step="100" min="1000" max="50000" class="setting-input">
                </div>
            </div>
            
            <!-- 温湿度阈值设置 -->
            <div class="threshold-controls">
                <h3><i class="fas fa-sliders-h"></i> 温湿度阈值设置</h3>
                <div style="display: grid; grid-template-columns: repeat(auto-fit, minmax(200px, 1fr)); gap: 15px;">
                    <div class="setting-item">
                        <label>温度控制阈值 (±°C)</label>
                        <input type="number" id="temp-threshold" value="0.5" step="0.1" min="0.1" max="5.0" class="setting-input">
                    </div>
                    <div class="setting-item">
                        <label>湿度控制阈值 (±%)</label>
                        <input type="number" id="humi-threshold" value="3.0" step="0.5" min="1.0" max="10.0" class="setting-input">
                    </div>
                </div>
                <div style="margin-top: 10px; font-size: 0.9rem; color: #666;">
                    <i class="fas fa-info-circle"></i> 阈值越小控制越精确但设备启停越频繁，阈值越大越稳定但精度降低
                </div>
            </div>
            
            <!-- 循环器定时设置（移到温湿度阈值下方） -->
            <div class="cycle-control-section">
                <h3><i class="fas fa-sync-alt"></i> 循环器定时设置</h3>
                
                <div class="cycle-status-display">
                    <div style="font-size: 1.2rem; font-weight: bold; color: var(--cycle-color); margin-bottom: 10px;">
                        <i class="fas fa-info-circle"></i> 循环器当前状态
                    </div>
                    <div id="cycle-status-text" style="font-size: 1rem; margin-bottom: 8px;">
                        获取状态中...
                    </div>
                    <div id="cycle-timer" style="font-family: 'Courier New', monospace; font-size: 1.1rem; color: #e74c3c; font-weight: bold;">
                        00:00
                    </div>
                </div>
                
                <div style="margin-top: 20px;">
                    <div style="font-weight: bold; margin-bottom: 10px; color: var(--dark);">
                        <i class="fas fa-clock"></i> 定时循环设置
                    </div>
                    <div class="cycle-time-settings">
                        <div class="setting-item">
                            <label>开启时间（分钟）</label>
                            <input type="number" id="cycle-on-time" value="5" min="1" max="60" class="setting-input">
                        </div>
                        <div class="setting-item">
                            <label>关闭时间（分钟）</label>
                            <input type="number" id="cycle-off-time" value="10" min="1" max="60" class="setting-input">
                        </div>
                    </div>
                    <div style="margin-top: 10px; font-size: 0.9rem; color: #666;">
                        <i class="fas fa-info-circle"></i> 循环器按照设定的时间间隔工作：开启N分钟，关闭M分钟，如此循环
                    </div>
                </div>
            </div>
            
            <!-- 光照时间段设置 -->
            <div style="grid-column: 1 / -1; margin-top: 25px; padding-top: 20px; border-top: 2px solid #eee;">
                <div class="light-control-section">
                    <h3 style="margin-bottom: 15px; color: var(--dark);">
                        <i class="fas fa-clock"></i> 光照时间段设置
                    </h3>
                    
                    <div style="text-align: center; margin-bottom: 15px;">
                        <div id="today-status-indicator" style="display: inline-flex; align-items: center; gap: 10px; padding: 8px 16px; background: #d1ecf1; border-radius: 20px; font-weight: bold; color: #0c5460;">
                            <i class="fas fa-info-circle"></i>
                            <span id="today-status-text">正在获取状态...</span>
                        </div>
                    </div>
                    
                    <div class="weekday-buttons" id="weekday-buttons"></div>
                    
                    <div class="light-control-guide">
                        <div class="guide-item">
                            <div class="color-box color-green"></div>
                            <span>绿色：手动开启模式（光照开启）</span>
                        </div>
                        <div class="guide-item">
                            <div class="color-box color-blue"></div>
                            <span>蓝色：手动关闭模式（光照关闭）</span>
                        </div>
                        <div class="guide-item">
                            <div class="color-box color-gray"></div>
                            <span>灰色：自动模式</span>
                        </div>
                        <div class="guide-item">
                            <i class="fas fa-mouse-pointer"></i>
                            <span>点击按钮切换手动/自动模式</span>
                        </div>
                    </div>
                    
                    <div style="margin-top: 20px;">
                        <div style="font-weight: bold; margin-bottom: 10px; color: var(--dark);">
                            <i class="fas fa-clock"></i> 设置光照时间段
                        </div>
                        <div class="light-time-settings">
                            <div class="setting-item">
                                <label>开始时间 (时)</label>
                                <input type="number" id="light-start-hour" value="6" min="0" max="23" class="setting-input">
                            </div>
                            <div class="setting-item">
                                <label>开始时间 (分)</label>
                                <input type="number" id="light-start-minute" value="0" min="0" max="59" class="setting-input">
                            </div>
                            <div class="setting-item">
                                <label>结束时间 (时)</label>
                                <input type="number" id="light-end-hour" value="22" min="0" max="23" class="setting-input">
                            </div>
                            <div class="setting-item">
                                <label>结束时间 (分)</label>
                                <input type="number" id="light-end-minute" value="0" min="0" max="59" class="setting-input">
                            </div>
                        </div>
                    </div>
                </div>
            </div>
            
            <!-- 火灾报警监控面板 -->
            <div style="grid-column: 1 / -1; margin-top: 25px; padding-top: 20px; border-top: 2px solid #eee;">
                <div class="alarm-monitor">
                    <div style="display: flex; justify-content: space-between; align-items: center; margin-bottom: 15px;">
                        <h3 style="color: var(--dark); margin: 0;">
                            <i class="fas fa-fire-extinguisher"></i> 火灾报警监控
                        </h3>
                        <button onclick="testAlarm()" class="button-warning" style="padding: 8px 16px;">
                            <i class="fas fa-bell"></i> 测试报警
                        </button>
                    </div>
                    
                    <div style="text-align: center; margin-bottom: 20px;">
                        <div id="alarm-message" style="font-size: 1.1rem; font-weight: bold; color: #2c3e50;">
                            系统运行正常
                        </div>
                        <div style="font-size: 0.9rem; color: #666; margin-top: 5px;">
                            最后检查: <span id="last-check-time">--:--:--</span>
                        </div>
                    </div>
                    
                    <div class="alarm-indicators">
                        <div class="alarm-indicator" id="temp-alarm-indicator">
                            <i class="fas fa-thermometer-full" style="font-size: 1.5rem; color: #e74c3c;"></i>
                            <div style="font-weight: bold; margin: 5px 0;">温度</div>
                            <div class="alarm-value" id="temp-indicator-value">--°C</div>
                            <div style="font-size: 0.8rem;" id="temp-indicator-status">正常</div>
                        </div>
                        
                        <div class="alarm-indicator" id="smoke-alarm-indicator">
                            <i class="fas fa-smog" style="font-size: 1.5rem; color: #95a5a6;"></i>
                            <div style="font-weight: bold; margin: 5px 0;">烟雾</div>
                            <div class="alarm-value" id="smoke-indicator-value">--</div>
                            <div style="font-size: 0.8rem;" id="smoke-indicator-status">正常</div>
                        </div>
                        
                        <div class="alarm-indicator" id="change-alarm-indicator">
                            <i class="fas fa-chart-line" style="font-size: 1.5rem; color: #3498db;"></i>
                            <div style="font-weight: bold; margin: 5px 0;">变化率</div>
                            <div class="alarm-value" id="change-indicator-value">--°C/分钟</div>
                            <div style="font-size: 0.8rem;" id="change-indicator-status">正常</div>
                        </div>
                        
                        <div class="alarm-indicator" id="risk-alarm-indicator">
                            <i class="fas fa-shield-alt" style="font-size: 1.5rem; color: #2ecc71;"></i>
                            <div style="font-weight: bold; margin: 5px 0;">综合风险</div>
                            <div class="alarm-value" id="risk-indicator-value">低</div>
                            <div style="font-size: 0.8rem;" id="risk-indicator-status">正常</div>
                        </div>
                    </div>
                </div>
            </div>
            
            <!-- 火灾报警阈值设置 -->
            <div style="grid-column: 1 / -1; margin-top: 25px; padding-top: 20px; border-top: 2px solid #eee;">
                <div class="threshold-settings">
                    <h3 style="margin-bottom: 15px; color: var(--dark);">
                        <i class="fas fa-exclamation-triangle"></i> 火灾报警阈值设置
                    </h3>
                    <div style="display: grid; grid-template-columns: repeat(auto-fit, minmax(200px, 1fr)); gap: 15px;">
                        <div class="setting-item">
                            <label>温度报警阈值 (°C)</label>
                            <input type="number" id="temp-alarm-threshold" value="45.0" step="0.1" min="30" max="60" class="setting-input">
                        </div>
                        <div class="setting-item">
                            <label>温度变化率阈值 (°C/分钟)</label>
                            <input type="number" id="temp-change-threshold" value="2.0" step="0.1" min="0.5" max="5.0" class="setting-input">
                        </div>
                        <div class="setting-item">
                            <label>烟雾浓度阈值</label>
                            <input type="number" id="smoke-alarm-threshold" value="500" step="10" min="100" max="1000" class="setting-input">
                        </div>
                    </div>
                    <div style="margin-top: 10px; font-size: 0.9rem; color: #666;">
                        <i class="fas fa-info-circle"></i> 当同时满足温度高、变化快、烟雾大时触发火灾警报
                    </div>
                </div>
            </div>
        </div>
        
        <div class="footer-buttons">
            <button onclick="saveAllSettings()"><i class="fas fa-save"></i> 保存所有设置</button>
            <button id="emergency-btn" class="button-danger" onclick="toggleEmergencyStop()"><i class="fas fa-stop-circle"></i> 紧急停止所有设备</button>
        </div>
    </div>
    
    <script>
        let lightControls = [];
        let currentDay = new Date().getDay();
        let pageInitialized = false;
        let emergencyStopMode = false;
        
        document.addEventListener('DOMContentLoaded', function() {
            updateData();
            setInterval(updateData, 1000);
        });
        
        function initLightControlsUI(data) {
            if (!pageInitialized) {
                lightControls = data.lightControls || [];
                currentDay = data.currentWeekday || currentDay;
                
                updateWeekdayButtons();
                updateTodayStatus();
                
                if (data.lightStartHour !== undefined) {
                    document.getElementById('light-start-hour').value = data.lightStartHour;
                }
                if (data.lightStartMinute !== undefined) {
                    document.getElementById('light-start-minute').value = data.lightStartMinute;
                }
                if (data.lightEndHour !== undefined) {
                    document.getElementById('light-end-hour').value = data.lightEndHour;
                }
                if (data.lightEndMinute !== undefined) {
                    document.getElementById('light-end-minute').value = data.lightEndMinute;
                }
                
                if (data.targetTemp !== undefined) {
                    document.getElementById('target-temp').value = data.targetTemp.toFixed(1);
                }
                if (data.targetHumi !== undefined) {
                    document.getElementById('target-humi').value = data.targetHumi.toFixed(1);
                }
                if (data.targetLux !== undefined) {
                    document.getElementById('target-lux').value = data.targetLux.toFixed(0);
                }
                if (data.tempThreshold !== undefined) {
                    document.getElementById('temp-threshold').value = data.tempThreshold.toFixed(1);
                }
                if (data.humiThreshold !== undefined) {
                    document.getElementById('humi-threshold').value = data.humiThreshold.toFixed(1);
                }
                
                if (data.tempAlarmThreshold !== undefined) {
                    document.getElementById('temp-alarm-threshold').value = data.tempAlarmThreshold.toFixed(1);
                }
                if (data.tempChangeAlarmThreshold !== undefined) {
                    document.getElementById('temp-change-threshold').value = data.tempChangeAlarmThreshold.toFixed(1);
                }
                if (data.smokeAlarmThreshold !== undefined) {
                    document.getElementById('smoke-alarm-threshold').value = data.smokeAlarmThreshold.toFixed(0);
                }
                
                if (data.cycleOnTime !== undefined) {
                    document.getElementById('cycle-on-time').value = data.cycleOnTime;
                }
                if (data.cycleOffTime !== undefined) {
                    document.getElementById('cycle-off-time').value = data.cycleOffTime;
                }
                
                pageInitialized = true;
            } else {
                lightControls = data.lightControls || [];
                currentDay = data.currentWeekday || currentDay;
                updateWeekdayButtons();
                updateTodayStatus();
            }
            
            updateAlarmDisplay(data);
            updateEmergencyStopDisplay(data);
        }
        
        function updateCycleStatus(data) {
            const statusText = document.getElementById('cycle-status-text');
            const timerElement = document.getElementById('cycle-timer');
            
            let status = '';
            let timerText = '';
            let timerColor = '#e74c3c';
            
            if (data.relays && data.relays[3]) {
                const relay = data.relays[3];
                
                if (relay.manual) {
                    status = '手动模式 - ' + (relay.manualState ? '开启' : '关闭');
                    timerText = relay.manualState ? '手动开启' : '手动关闭';
                    timerColor = '#3498db';
                } else {
                    status = '定时循环模式 - ' + (data.cycleInOnPhase ? '开启阶段' : '关闭阶段');
                    
                    if (data.cycleRemainingTime !== undefined) {
                        const remainingMinutes = Math.floor(data.cycleRemainingTime / 60);
                        const remainingSeconds = Math.floor(data.cycleRemainingTime % 60);
                        timerText = `${remainingMinutes.toString().padStart(2, '0')}:${remainingSeconds.toString().padStart(2, '0')}`;
                    } else if (data.cycleCurrentDuration !== undefined) {
                        const currentMinutes = Math.floor(data.cycleCurrentDuration / 60);
                        const currentSeconds = Math.floor(data.cycleCurrentDuration % 60);
                        timerText = `${currentMinutes.toString().padStart(2, '0')}:${currentSeconds.toString().padStart(2, '0')}`;
                    } else {
                        timerText = relay.state ? '运行中' : '停止';
                    }
                    
                    timerColor = data.cycleInOnPhase ? '#2ecc71' : '#e74c3c';
                }
            } else {
                status = '获取状态中...';
                timerText = '00:00';
            }
            
            statusText.textContent = status;
            timerElement.textContent = timerText;
            timerElement.style.color = timerColor;
        }
        
        function updateWeekdayButtons() {
            const container = document.getElementById('weekday-buttons');
            container.innerHTML = '';
            
            const weekdayNames = ['周日', '周一', '周二', '周三', '周四', '周五', '周六'];
            const weekdayIcons = ['sun', 'moon', 'cloud-sun', 'cloud', 'cloud-rain', 'cloud-moon', 'star'];
            
            for (let i = 0; i < 7; i++) {
                const control = lightControls[i] || { manualMode: false, enabled: true };
                
                const button = document.createElement('button');
                button.className = 'weekday-btn ' + (control.manualMode ? (control.enabled ? 'on' : 'off') : 'auto') + ' ' + (i === currentDay ? 'current-day' : '');
                button.innerHTML = `
                    <div class="weekday-icon">
                        <i class="fas fa-${weekdayIcons[i]}"></i>
                    </div>
                    <div>${weekdayNames[i]}</div>
                    <div style="font-size: 0.8rem; opacity: 0.9;">
                        ${control.manualMode ? (control.enabled ? '手动开启' : '手动关闭') : '自动'}
                    </div>
                `;
                
                button.onclick = function() { toggleLightControl(i); };
                container.appendChild(button);
            }
        }
        
        function toggleLightControl(dayIndex) {
            if (!lightControls[dayIndex]) {
                lightControls[dayIndex] = { manualMode: false, enabled: true };
            }
            
            if (!lightControls[dayIndex].manualMode) {
                lightControls[dayIndex].manualMode = true;
                lightControls[dayIndex].enabled = true;
            } else if (lightControls[dayIndex].enabled) {
                lightControls[dayIndex].enabled = false;
            } else {
                lightControls[dayIndex].manualMode = false;
                lightControls[dayIndex].enabled = true;
            }
            
            updateWeekdayButtons();
            updateTodayStatus();
            saveLightControls();
        }
        
        function updateTodayStatus() {
            const todayControl = lightControls[currentDay] || { manualMode: false, enabled: true };
            const statusIndicator = document.getElementById('today-status-indicator');
            const statusText = document.getElementById('today-status-text');
            
            if (todayControl.manualMode) {
                if (todayControl.enabled) {
                    statusIndicator.style.background = '#d4edda';
                    statusIndicator.style.color = '#155724';
                    statusText.textContent = '今天（' + getWeekdayName(currentDay) + '）为手动开启模式（光照开启）';
                } else {
                    statusIndicator.style.background = '#f8d7da';
                    statusIndicator.style.color = '#721c24';
                    statusText.textContent = '今天（' + getWeekdayName(currentDay) + '）为手动关闭模式（光照关闭）';
                }
            } else {
                statusIndicator.style.background = '#d1ecf1';
                statusIndicator.style.color = '#0c5460';
                statusText.textContent = '今天（' + getWeekdayName(currentDay) + '）为自动模式';
            }
        }
        
        function saveLightControls() {
            const startHour = parseInt(document.getElementById('light-start-hour').value);
            const startMinute = parseInt(document.getElementById('light-start-minute').value);
            const endHour = parseInt(document.getElementById('light-end-hour').value);
            const endMinute = parseInt(document.getElementById('light-end-minute').value);
            
            for (let i = 0; i < 7; i++) {
                if (!lightControls[i]) {
                    lightControls[i] = { manualMode: false, enabled: true };
                }
                lightControls[i].startHour = startHour;
                lightControls[i].startMinute = startMinute;
                lightControls[i].endHour = endHour;
                lightControls[i].endMinute = endMinute;
            }
            
            const data = {
                lightControls: lightControls
            };
            
            fetch('/api/light-controls', {
                method: 'POST',
                headers: {
                    'Content-Type': 'application/json'
                },
                body: JSON.stringify(data)
            })
            .then(response => response.json())
            .then(result => {
                if (result.success) {
                    console.log('光照控制设置保存成功');
                }
            })
            .catch(error => {
                console.error('保存失败:', error);
            });
        }
        
        function saveAllSettings() {
            const settings = {
                temp: parseFloat(document.getElementById('target-temp').value),
                humi: parseFloat(document.getElementById('target-humi').value),
                lux: parseFloat(document.getElementById('target-lux').value),
                
                tempThreshold: parseFloat(document.getElementById('temp-threshold').value),
                humiThreshold: parseFloat(document.getElementById('humi-threshold').value),
                
                lightStartHour: parseInt(document.getElementById('light-start-hour').value),
                lightStartMinute: parseInt(document.getElementById('light-start-minute').value),
                lightEndHour: parseInt(document.getElementById('light-end-hour').value),
                lightEndMinute: parseInt(document.getElementById('light-end-minute').value),
                
                lightControls: lightControls,
                
                tempAlarmThreshold: parseFloat(document.getElementById('temp-alarm-threshold').value),
                tempChangeAlarmThreshold: parseFloat(document.getElementById('temp-change-threshold').value),
                smokeAlarmThreshold: parseFloat(document.getElementById('smoke-alarm-threshold').value),
                
                cycleOnTime: parseInt(document.getElementById('cycle-on-time').value),
                cycleOffTime: parseInt(document.getElementById('cycle-off-time').value)
            };
            
            console.log('正在保存设置:', settings);
            
            fetch('/api/settings', {
                method: 'POST',
                headers: {
                    'Content-Type': 'application/json'
                },
                body: JSON.stringify(settings)
            })
            .then(response => response.json())
            .then(result => {
                if (result.success) {
                    alert('所有设置已保存成功！');
                    updateData();
                } else {
                    alert('保存失败：' + result.error);
                }
            })
            .catch(error => {
                console.error('保存失败:', error);
                alert('保存失败，请检查网络连接');
            });
        }
        
        function toggleEmergencyStop() {
            fetch('/api/emergency-toggle')
                .then(function(r) { return r.json(); })
                .then(function(data) {
                    if (data.success) {
                        updateData();
                    }
                })
                .catch(error => {
                    console.error('紧急停止切换失败:', error);
                    alert('操作失败，请检查网络连接');
                });
        }
        
        function updateEmergencyStopDisplay(data) {
            const emergencyDisplay = document.getElementById('emergency-display');
            const emergencyBtn = document.getElementById('emergency-btn');
            
            emergencyStopMode = data.emergencyStopActive || false;
            
            if (emergencyStopMode) {
                emergencyDisplay.innerHTML = `
                    <div class="emergency-status">
                        <i class="fas fa-exclamation-triangle"></i>
                        <span>紧急停止模式已激活！所有设备已关闭</span>
                    </div>
                `;
                emergencyBtn.innerHTML = '<i class="fas fa-play-circle"></i> 恢复正常控制';
                emergencyBtn.className = 'button-secondary';
            } else {
                emergencyDisplay.innerHTML = '';
                emergencyBtn.innerHTML = '<i class="fas fa-stop-circle"></i> 紧急停止所有设备';
                emergencyBtn.className = 'button-danger';
            }
        }
        
        function testAlarm() {
            if (confirm('确定要测试报警系统吗？这将触发测试警报。')) {
                fetch('/api/test-alarm')
                    .then(response => response.json())
                    .then(result => {
                        if (result.success) {
                            alert('报警系统测试完成：' + result.message);
                            updateData();
                        }
                    })
                    .catch(error => {
                        alert('测试失败：' + error);
                    });
            }
        }
        
        function updateAlarmDisplay(data) {
            const alarmDisplay = document.getElementById('alarm-display');
            const alarmStatus = document.getElementById('alarm-status');
            
            if (data.alarmLevel > 0) {
                let alarmClass = 'alarm-low';
                let levelText = '警告';
                
                if (data.alarmLevel === 3) {
                    alarmClass = 'alarm-critical';
                    levelText = '火灾';
                } else if (data.alarmLevel === 2) {
                    alarmClass = 'alarm-high';
                    levelText = '严重';
                } else if (data.alarmLevel === 1) {
                    alarmClass = 'alarm-medium';
                    levelText = '注意';
                }
                
                alarmDisplay.innerHTML = `
                    <div class="alarm-status ${alarmClass}">
                        <i class="fas fa-exclamation-triangle"></i>
                        <span>${data.alarmMessage || '系统报警'}</span>
                        <span style="font-size: 0.9rem; opacity: 0.9;">(${levelText})</span>
                    </div>
                `;
                alarmStatus.textContent = levelText;
            } else {
                alarmDisplay.innerHTML = '';
                alarmStatus.textContent = '正常';
            }
            
            updateAlarmIndicators(data);
        }
        
        function updateAlarmIndicators(data) {
            const tempIndicator = document.getElementById('temp-alarm-indicator');
            const tempValue = document.getElementById('temp-indicator-value');
            const tempStatus = document.getElementById('temp-indicator-status');
            
            tempValue.textContent = data.temp.toFixed(1) + '°C';
            
            if (data.temp > (document.getElementById('temp-alarm-threshold').value || 45.0)) {
                tempIndicator.className = 'alarm-indicator critical';
                tempStatus.textContent = '过高';
                tempStatus.style.color = '#e74c3c';
            } else {
                tempIndicator.className = 'alarm-indicator';
                tempStatus.textContent = '正常';
                tempStatus.style.color = '#2ecc71';
            }
            
            const smokeIndicator = document.getElementById('smoke-alarm-indicator');
            const smokeValue = document.getElementById('smoke-indicator-value');
            const smokeStatus = document.getElementById('smoke-indicator-status');
            
            smokeValue.textContent = data.smokeValue.toFixed(0);
            
            if (data.smokeValue > (document.getElementById('smoke-alarm-threshold').value || 500)) {
                smokeIndicator.className = 'alarm-indicator critical';
                smokeStatus.textContent = '过高';
                smokeStatus.style.color = '#e74c3c';
            } else {
                smokeIndicator.className = 'alarm-indicator';
                smokeStatus.textContent = '正常';
                smokeStatus.style.color = '#2ecc71';
            }
            
            const changeIndicator = document.getElementById('change-alarm-indicator');
            const changeValue = document.getElementById('change-indicator-value');
            const changeStatus = document.getElementById('change-indicator-status');
            
            const tempChangeRate = data.tempChangeRate || 0;
            changeValue.textContent = tempChangeRate.toFixed(2) + '°C/分钟';
            
            if (tempChangeRate > (document.getElementById('temp-change-threshold').value || 2.0)) {
                changeIndicator.className = 'alarm-indicator high';
                changeStatus.textContent = '过快';
                changeStatus.style.color = '#e67e22';
            } else {
                changeIndicator.className = 'alarm-indicator';
                changeStatus.textContent = '正常';
                changeStatus.style.color = '#2ecc71';
            }
            
            const riskIndicator = document.getElementById('risk-alarm-indicator');
            const riskValue = document.getElementById('risk-indicator-value');
            const riskStatus = document.getElementById('risk-indicator-status');
            
            let riskLevel = 0;
            let riskText = '低';
            
            if (data.alarmLevel === 3) {
                riskLevel = 3;
                riskText = '火灾';
            } else if (data.alarmLevel === 2) {
                riskLevel = 2;
                riskText = '高';
            } else if (data.alarmLevel === 1) {
                riskLevel = 1;
                riskText = '中';
            } else {
                riskLevel = 0;
                riskText = '低';
            }
            
            riskValue.textContent = riskText;
            
            if (riskLevel === 3) {
                riskIndicator.className = 'alarm-indicator critical';
                riskStatus.textContent = '立即处理';
                riskStatus.style.color = '#e74c3c';
            } else if (riskLevel === 2) {
                riskIndicator.className = 'alarm-indicator high';
                riskStatus.textContent = '密切关注';
                riskStatus.style.color = '#e67e22';
            } else if (riskLevel === 1) {
                riskIndicator.className = 'alarm-indicator medium';
                riskStatus.textContent = '注意观察';
                riskStatus.style.color = '#f1c40f';
            } else {
                riskIndicator.className = 'alarm-indicator low';
                riskStatus.textContent = '正常';
                riskStatus.style.color = '#2ecc71';
            }
        }
        
        function getWeekdayName(index) {
            const names = ["周日", "周一", "周二", "周三", "周四", "周五", "周六"];
            return names[index];
        }
        
        function updateData() {
            fetch('/api/data')
                .then(function(r) { return r.json(); })
                .then(function(data) {
                    document.getElementById('current-time').textContent = data.currentTime || '--:--:--';
                    document.getElementById('current-date').textContent = data.currentDate || '--/--/--';
                    document.getElementById('last-check-time').textContent = new Date().toLocaleTimeString();
                    
                    document.getElementById('temp-value').innerHTML = data.temp.toFixed(1) + '<span class="data-unit">°C</span>';
                    document.getElementById('humi-value').innerHTML = data.humi.toFixed(1) + '<span class="data-unit">%RH</span>';
                    document.getElementById('smoke-value').innerHTML = data.smokeValue.toFixed(0) + '<span class="data-unit"></span>';
                    
                    document.getElementById('temp-progress').style.width = Math.min((data.temp/50)*100, 100) + '%';
                    document.getElementById('humi-progress').style.width = Math.min(data.humi, 100) + '%';
                    document.getElementById('smoke-progress').style.width = Math.min((data.smokeValue/1000)*100, 100) + '%';
                    
                    document.getElementById('temp-target').textContent = data.targetTemp.toFixed(1) + '°C';
                    document.getElementById('humi-target').textContent = data.targetHumi.toFixed(1) + '%';
                    document.getElementById('temp-threshold-value').textContent = data.tempThreshold.toFixed(1) + '°C';
                    document.getElementById('humi-threshold-value').textContent = data.humiThreshold.toFixed(1) + '%';
                    document.getElementById('smoke-threshold').textContent = data.smokeAlarmThreshold || 500;
                    document.getElementById('target-lux-display').textContent = data.targetLux || 10000;
                    
                    document.getElementById('temp-change-rate').textContent = (data.tempChangeRate || 0).toFixed(2);
                    document.getElementById('fire-risk').textContent = data.fireRisk || '低';
                    
                    const lightIcon = document.getElementById('light-icon');
                    const lightStateText = document.getElementById('light-state-text');
                    
                    if (data.lighting) {
                        lightIcon.innerHTML = '<i class="fas fa-lightbulb" style="color: #f39c12;"></i>';
                        lightStateText.textContent = '光照开启';
                        lightStateText.style.color = '#f39c12';
                    } else {
                        lightIcon.innerHTML = '<i class="fas fa-lightbulb" style="color: #95a5a6;"></i>';
                        lightStateText.textContent = '光照关闭';
                        lightStateText.style.color = '#95a5a6';
                    }
                    
                    document.getElementById('smoke-status').textContent = data.smokeStatus || '正常';
                    document.getElementById('wifi-status').textContent = data.wifiStatus || '未知';
                    document.getElementById('system-status').textContent = data.systemStatus || '正常';
                    document.getElementById('uptime').textContent = data.uptime || '0h 0m';
                    document.getElementById('wifi-icon').className = data.wifiConnected ? 'fas fa-wifi' : 'fas fa-wifi-slash';
                    
                    updateAlarmDisplay(data);
                    updateRelayButtons(data.relays);
                    initLightControlsUI(data);
                    document.getElementById('light-lux').textContent = data.lux.toFixed(0);
                    
                    updateCycleStatus(data);
                })
                .catch(function(e) {
                    console.error('更新失败:', e);
                    document.getElementById('wifi-status').textContent = '断开';
                    document.getElementById('wifi-icon').className = 'fas fa-wifi-slash';
                });
        }
        
        function updateRelayButtons(relays) {
            const grid = document.getElementById('relay-grid');
            grid.innerHTML = '';
            const icons = [
                'fas fa-fire', 'fas fa-snowflake', 'fas fa-tint', 'fas fa-sync-alt',
                'fas fa-lightbulb', 'fas fa-lightbulb', 'fas fa-biohazard',
                'fas fa-fan', 'fas fa-fan', 'fas fa-sync-alt'
            ];
            
            relays.forEach(function(relay, index) {
                const card = document.createElement('div');
                card.className = 'relay-card ' + (relay.state ? (index === 3 ? 'cycle-active' : 'active') : '');
                card.innerHTML = `
                    <div class="relay-icon"><i class="${icons[index]}"></i></div>
                    <div class="relay-name">${relay.name}</div>
                    <div class="relay-status">${relay.state ? '运行中' : '已关闭'}</div>
                    <div class="control-mode-buttons">
                        <button class="mode-btn auto-btn ${!relay.manual ? 'active' : ''}" onclick="setDeviceMode(${index}, 'auto')">
                            <i class="fas fa-robot"></i> 自动
                        </button>
                        <button class="mode-btn manual-btn ${relay.manual ? 'active' : ''}" onclick="setDeviceMode(${index}, 'manual')">
                            <i class="fas fa-hand-paper"></i> 手动
                        </button>
                    </div>
                    ${relay.manual ? `
                    <div class="button-group" style="margin-top: 5px;">
                        <button style="padding: 6px 12px;" onclick="toggleDeviceState(${index})">
                            <i class="fas fa-power-off"></i> ${relay.manualState ? '关闭' : '开启'}
                        </button>
                    </div>
                    ` : ''}
                `;
                grid.appendChild(card);
            });
        }
        
        function setDeviceMode(index, mode) {
            fetch('/api/device?index=' + index + '&mode=' + mode)
                .then(function(r) { return r.json(); })
                .then(function(data) {
                    if (data.success) {
                        updateData();
                    }
                });
        }
        
        function toggleDeviceState(index) {
            fetch('/api/device?index=' + index + '&toggle=1')
                .then(function(r) { return r.json(); })
                .then(function(data) {
                    if (data.success) {
                        updateData();
                    }
                });
        }
    </script>
</body>
</html>
)HTML";
  
  server.send(200, "text/html", html);
}

// ==================== Web服务器设置 ====================
void setupWebServer() {
  server.on("/", HTTP_GET, sendWebPage);
  
  server.on("/api/data", HTTP_GET, []() {
    DynamicJsonDocument doc(4096);
    
    timeClient.update();
    doc["currentTime"] = getFormattedTime();
    doc["currentDate"] = getFormattedDate();
    
    doc["temp"] = currentTemp;
    doc["humi"] = currentHumi;
    doc["lux"] = currentLux;
    doc["smokeValue"] = smokeValue;
    
    doc["targetTemp"] = targetTemp;
    doc["targetHumi"] = targetHumi;
    doc["targetLux"] = targetLux;
    
    doc["tempThreshold"] = tempThreshold;
    doc["humiThreshold"] = humiThreshold;
    
    doc["tempAlarmThreshold"] = tempAlarmThreshold;
    doc["tempChangeAlarmThreshold"] = tempChangeAlarmThreshold;
    doc["smokeAlarmThreshold"] = smokeAlarmThreshold;
    
    doc["emergencyStopActive"] = emergencyStopActive;
    
    float tempSum = 0;
    float tempSumSq = 0;
    for (int i = 0; i < 10; i++) {
      tempSum += tempHistory[i];
      tempSumSq += tempHistory[i] * tempHistory[i];
    }
    float avgTemp = tempSum / 10;
    float tempStdDev = sqrt((tempSumSq / 10) - (avgTemp * avgTemp));
    float tempChangeRate = tempStdDev * 6;
    
    doc["tempChangeRate"] = tempChangeRate;
    
    String fireRisk = "低";
    if (fireAlarm) {
      fireRisk = "火灾";
    } else if (currentTemp > tempAlarmThreshold * 0.9 && smokeValue > smokeAlarmThreshold * 0.8) {
      fireRisk = "高";
    } else if (currentTemp > tempAlarmThreshold * 0.7 || smokeValue > smokeAlarmThreshold * 0.6) {
      fireRisk = "中";
    }
    doc["fireRisk"] = fireRisk;
    
    doc["smokeStatus"] = smokeValue > smokeAlarmThreshold ? "过高" : "正常";
    
    time_t rawTime = timeClient.getEpochTime();
    struct tm *timeInfo;
    timeInfo = localtime(&rawTime);
    int weekdayIndex = timeInfo->tm_wday;
    doc["currentWeekday"] = weekdayIndex;
    
    JsonArray lightControlsArr = doc.createNestedArray("lightControls");
    for (int i = 0; i < 7; i++) {
      JsonObject control = lightControlsArr.createNestedObject();
      control["manualMode"] = lightControls[i].manualMode;
      control["enabled"] = lightControls[i].enabled;
      control["startHour"] = lightControls[i].startHour;
      control["startMinute"] = lightControls[i].startMinute;
      control["endHour"] = lightControls[i].endHour;
      control["endMinute"] = lightControls[i].endMinute;
    }
    
    doc["lightStartHour"] = lightControls[0].startHour;
    doc["lightStartMinute"] = lightControls[0].startMinute;
    doc["lightEndHour"] = lightControls[0].endHour;
    doc["lightEndMinute"] = lightControls[0].endMinute;
    
    doc["alarmLevel"] = alarmLevel;
    doc["alarmMessage"] = alarmMessage;
    doc["fireAlarm"] = fireAlarm;
    
    doc["lighting"] = (getRelayState(4) || getRelayState(5));
    
    doc["wifiStatus"] = WiFi.status() == WL_CONNECTED ? "已连接" : "断开";
    doc["wifiConnected"] = WiFi.status() == WL_CONNECTED;
    String systemStatus = "";
    if (!sht40Connected) systemStatus += "SHT40模拟 ";
    if (!bh1750Connected) systemStatus += "BH1750模拟 ";
    if (systemStatus == "") systemStatus = "正常";
    doc["systemStatus"] = systemStatus;
    doc["bh1750Connected"] = bh1750Connected;
    doc["uptime"] = formatUptime(millis() / 1000);
    
    // 循环器状态信息
    doc["cycleOnTime"] = cycleControl.onTimeMinutes;
    doc["cycleOffTime"] = cycleControl.offTimeMinutes;
    doc["cycleInOnPhase"] = cycleControl.inOnPhase;
    
    if (cycleControl.cycleStartTime > 0) {
      unsigned long now = millis();
      unsigned long currentDuration = (now - cycleControl.cycleStartTime) / 1000;
      doc["cycleCurrentDuration"] = currentDuration;
      
      unsigned long targetDuration;
      if (cycleControl.inOnPhase) {
        targetDuration = cycleControl.onTimeMinutes * 60;
      } else {
        targetDuration = cycleControl.offTimeMinutes * 60;
      }
      
      if (currentDuration < targetDuration) {
        doc["cycleRemainingTime"] = targetDuration - currentDuration;
      } else {
        doc["cycleRemainingTime"] = 0;
      }
    }
    
    JsonArray relays = doc.createNestedArray("relays");
    for (int i = 0; i < RELAY_COUNT; i++) {
      JsonObject relay = relays.createNestedObject();
      relay["name"] = RELAY_NAMES[i];
      relay["state"] = getRelayState(i);
      relay["manual"] = manualControl[i];
      relay["manualState"] = manualDeviceState[i];
    }
    
    String response;
    serializeJson(doc, response);
    server.send(200, "application/json", response);
  });
  
  // 保存所有设置接口
  server.on("/api/settings", HTTP_POST, []() {
    Serial.println("📝 收到设置保存请求");
    
    if (server.hasArg("plain")) {
      String body = server.arg("plain");
      Serial.printf("📦 收到JSON数据长度: %d\n", body.length());
      
      DynamicJsonDocument doc(4096);
      DeserializationError error = deserializeJson(doc, body);
      
      if (error) {
        Serial.printf("❌ JSON解析错误: %s\n", error.c_str());
        server.send(400, "application/json", "{\"success\":false, \"error\":\"JSON解析失败\"}");
        return;
      }
      
      Serial.println("✅ JSON解析成功");
      bool changed = false;
      
      // 基本设置
      if (doc.containsKey("temp")) {
        targetTemp = doc["temp"].as<float>();
        Serial.printf("  目标温度: %.1f°C\n", targetTemp);
        changed = true;
      }
      
      if (doc.containsKey("humi")) {
        targetHumi = doc["humi"].as<float>();
        Serial.printf("  目标湿度: %.1f%%\n", targetHumi);
        changed = true;
      }
      
      if (doc.containsKey("lux")) {
        targetLux = doc["lux"].as<float>();
        Serial.printf("  目标光照: %.0flux\n", targetLux);
        changed = true;
      }
      
      // 温湿度阈值设置
      if (doc.containsKey("tempThreshold")) {
        tempThreshold = doc["tempThreshold"].as<float>();
        tempThreshold = constrain(tempThreshold, 0.1, 5.0);
        Serial.printf("  温度阈值: ±%.1f°C\n", tempThreshold);
        changed = true;
      }
      
      if (doc.containsKey("humiThreshold")) {
        humiThreshold = doc["humiThreshold"].as<float>();
        humiThreshold = constrain(humiThreshold, 1.0, 10.0);
        Serial.printf("  湿度阈值: ±%.1f%%\n", humiThreshold);
        changed = true;
      }
      
      // 火灾报警阈值设置
      if (doc.containsKey("tempAlarmThreshold")) {
        tempAlarmThreshold = doc["tempAlarmThreshold"].as<float>();
        tempAlarmThreshold = constrain(tempAlarmThreshold, 30.0, 60.0);
        Serial.printf("  温度报警阈值: %.1f°C\n", tempAlarmThreshold);
        changed = true;
      }
      
      if (doc.containsKey("tempChangeAlarmThreshold")) {
        tempChangeAlarmThreshold = doc["tempChangeAlarmThreshold"].as<float>();
        tempChangeAlarmThreshold = constrain(tempChangeAlarmThreshold, 0.5, 5.0);
        Serial.printf("  温度变化率阈值: %.1f°C/分钟\n", tempChangeAlarmThreshold);
        changed = true;
      }
      
      if (doc.containsKey("smokeAlarmThreshold")) {
        smokeAlarmThreshold = doc["smokeAlarmThreshold"].as<float>();
        smokeAlarmThreshold = constrain(smokeAlarmThreshold, 100.0, 1000.0);
        Serial.printf("  烟雾浓度阈值: %.0f\n", smokeAlarmThreshold);
        changed = true;
      }
      
      // 循环器设置
      if (doc.containsKey("cycleOnTime")) {
        cycleControl.onTimeMinutes = doc["cycleOnTime"].as<int>();
        cycleControl.onTimeMinutes = constrain(cycleControl.onTimeMinutes, 1, 60);
        Serial.printf("  循环器开启时间: %d分钟\n", cycleControl.onTimeMinutes);
        changed = true;
      }
      
      if (doc.containsKey("cycleOffTime")) {
        cycleControl.offTimeMinutes = doc["cycleOffTime"].as<int>();
        cycleControl.offTimeMinutes = constrain(cycleControl.offTimeMinutes, 1, 60);
        Serial.printf("  循环器关闭时间: %d分钟\n", cycleControl.offTimeMinutes);
        changed = true;
      }
      
      // 光照时间段设置
      if (doc.containsKey("lightStartHour") && doc.containsKey("lightStartMinute") && 
          doc.containsKey("lightEndHour") && doc.containsKey("lightEndMinute")) {
        int startHour = doc["lightStartHour"].as<int>();
        int startMinute = doc["lightStartMinute"].as<int>();
        int endHour = doc["lightEndHour"].as<int>();
        int endMinute = doc["lightEndMinute"].as<int>();
        
        for (int i = 0; i < 7; i++) {
          lightControls[i].startHour = startHour;
          lightControls[i].startMinute = startMinute;
          lightControls[i].endHour = endHour;
          lightControls[i].endMinute = endMinute;
        }
        
        Serial.printf("  光照时间段: %02d:%02d - %02d:%02d\n", 
                     startHour, startMinute, endHour, endMinute);
        changed = true;
      }
      
      // 光照控制状态
      if (doc.containsKey("lightControls")) {
        JsonArray controls = doc["lightControls"];
        for (int i = 0; i < 7 && i < controls.size(); i++) {
          JsonObject control = controls[i];
          if (control.containsKey("manualMode")) {
            lightControls[i].manualMode = control["manualMode"].as<bool>();
          }
          if (control.containsKey("enabled")) {
            lightControls[i].enabled = control["enabled"].as<bool>();
          }
        }
        Serial.println("  光照控制状态已更新");
        changed = true;
      }
      
      if (changed) {
        preferences.begin("lab-control", false);
        preferences.putFloat("targetTemp", targetTemp);
        preferences.putFloat("targetHumi", targetHumi);
        preferences.putFloat("targetLux", targetLux);
        preferences.putFloat("tempThreshold", tempThreshold);
        preferences.putFloat("humiThreshold", humiThreshold);
        preferences.end();
        
        saveAlarmThresholds();
        saveLightControlsToFlash();
        saveCycleControlToFlash();
        
        Serial.println("✅ 所有设置已保存到闪存");
        
        DynamicJsonDocument responseDoc(128);
        responseDoc["success"] = true;
        responseDoc["message"] = "设置保存成功";
        
        String response;
        serializeJson(responseDoc, response);
        server.send(200, "application/json", response);
      } else {
        Serial.println("⚠️ 没有数据更新");
        server.send(400, "application/json", "{\"success\":false, \"error\":\"没有数据更新\"}");
      }
    } else {
      Serial.println("❌ 请求中没有数据");
      server.send(400, "application/json", "{\"success\":false, \"error\":\"请求中没有数据\"}");
    }
  });
  
  // 光照控制接口
  server.on("/api/light-controls", HTTP_POST, []() {
    Serial.println("💡 收到光照控制保存请求");
    
    if (server.hasArg("plain")) {
      String body = server.arg("plain");
      DynamicJsonDocument doc(2048);
      deserializeJson(doc, body);
      
      if (doc.containsKey("lightControls")) {
        JsonArray controls = doc["lightControls"];
        for (int i = 0; i < 7 && i < controls.size(); i++) {
          JsonObject control = controls[i];
          if (control.containsKey("manualMode")) {
            lightControls[i].manualMode = control["manualMode"].as<bool>();
          }
          if (control.containsKey("enabled")) {
            lightControls[i].enabled = control["enabled"].as<bool>();
          }
        }
        
        saveLightControlsToFlash();
        
        Serial.println("✅ 光照控制设置已保存");
        
        server.send(200, "application/json", "{\"success\":true}");
      } else {
        server.send(400, "application/json", "{\"success\":false, \"error\":\"数据格式错误\"}");
      }
    }
  });
  
  // 测试报警接口
  server.on("/api/test-alarm", HTTP_GET, []() {
    Serial.println("🔔 手动触发报警测试");
    
    alarmLevel = 2;
    alarmMessage = "测试报警：系统功能正常";
    fireAlarm = false;
    
    soundAlarm(true);
    delay(1000);
    soundAlarm(false);
    
    alarmStartTime = millis();
    
    DynamicJsonDocument doc(128);
    doc["success"] = true;
    doc["message"] = "报警系统测试完成";
    
    String response;
    serializeJson(doc, response);
    server.send(200, "application/json", response);
  });
  
 server.on("/api/device", HTTP_GET, []() {
  bool success = false;
  String responseMessage = "";
  
  // ============ 处理模式切换请求 ============
  if (server.hasArg("index") && server.hasArg("mode")) {
    int index = server.arg("index").toInt();
    if (index >= 0 && index < RELAY_COUNT) {
      String mode = server.arg("mode");
      bool newManual = (mode == "manual");
      bool wasManual = manualControl[index];  // 保存之前的模式
      
      // 获取当前的继电器实际状态
      bool currentRelayState = digitalRead(RELAY_PINS[index]) == HIGH;
      
      // 调试信息
      Serial.println("\n🔄 ===== 设备模式切换开始 =====");
      Serial.printf("设备%d[%s] 模式切换请求:\n", index, RELAY_NAMES[index].c_str());
      Serial.printf("  当前模式: %s\n", wasManual ? "手动" : "自动");
      Serial.printf("  目标模式: %s\n", newManual ? "手动" : "自动");
      Serial.printf("  当前继电器状态: %s\n", currentRelayState ? "开启" : "关闭");
      Serial.printf("  当前手动状态记录: %s\n", manualDeviceState[index] ? "开启" : "关闭");
      
      // 更新模式标志
      manualControl[index] = newManual;
      
      if (newManual) {
        // 切换到手动模式
        // 重要：使用当前继电器的实际状态作为手动状态
        manualDeviceState[index] = currentRelayState;
        responseMessage = "切换到手动模式，状态: " + String(manualDeviceState[index] ? "开启" : "关闭");
        
        Serial.printf("  ✅ 切换到手动模式\n");
        Serial.printf("    设置手动状态为继电器当前状态: %s\n", manualDeviceState[index] ? "开启" : "关闭");
      } else {
        // 切换到自动模式
        // 重要：记录当前状态，但不控制继电器（由自动控制逻辑接管）
        manualDeviceState[index] = currentRelayState;
        responseMessage = "切换到自动模式，记录当前状态: " + String(manualDeviceState[index] ? "开启" : "关闭");
        
        Serial.printf("  ✅ 切换到自动模式\n");
        Serial.printf("    记录当前状态: %s（自动控制将接管）\n", manualDeviceState[index] ? "开启" : "关闭");
      }
      
      // 立即应用手动状态（如果是手动模式）
      if (newManual) {
        digitalWrite(RELAY_PINS[index], manualDeviceState[index] ? HIGH : LOW);
        relayStates[index] = manualDeviceState[index];
        Serial.printf("  🔌 立即设置继电器: %s\n", manualDeviceState[index] ? "开启" : "关闭");
      }
      
      // 保存到闪存
      preferences.begin("lab-control", false);
      preferences.putBool(("manualCtrl" + String(index)).c_str(), manualControl[index]);
      preferences.putBool(("manualState" + String(index)).c_str(), manualDeviceState[index]);
      preferences.end();
      
      Serial.printf("  💾 保存到闪存: manualCtrl=%d, manualState=%d\n", 
                    manualControl[index], manualDeviceState[index]);
      Serial.println("✅ ===== 设备模式切换完成 =====\n");
      
      success = true;
    }
  }
  
  // ============ 处理开关切换请求 ============
  if (server.hasArg("index") && server.hasArg("toggle")) {
    int index = server.arg("index").toInt();
    if (index >= 0 && index < RELAY_COUNT) {
      if (manualControl[index]) {
        // 记录切换前的状态
        bool oldState = manualDeviceState[index];
        
        // 切换手动状态
        manualDeviceState[index] = !manualDeviceState[index];
        
        // 立即更新继电器
        digitalWrite(RELAY_PINS[index], manualDeviceState[index] ? HIGH : LOW);
        relayStates[index] = manualDeviceState[index];
        
        responseMessage = "手动开关: " + String(oldState ? "开启" : "关闭") + 
                         " → " + String(manualDeviceState[index] ? "开启" : "关闭");
        
        Serial.printf("🔘 设备%d[%s] 手动开关切换: %s → %s\n", 
                      index, 
                      RELAY_NAMES[index].c_str(),
                      oldState ? "开启" : "关闭",
                      manualDeviceState[index] ? "开启" : "关闭");
        
        // 保存到闪存
        preferences.begin("lab-control", false);
        preferences.putBool(("manualState" + String(index)).c_str(), manualDeviceState[index]);
        preferences.end();
        
        success = true;
      } else {
        responseMessage = "错误：设备不在手动模式";
        Serial.printf("❌ 设备%d[%s] 不在手动模式，无法手动切换\n", 
                      index, 
                      RELAY_NAMES[index].c_str());
      }
    }
  }
  
  // ============ 发送响应 ============
  if (success) {
    DynamicJsonDocument responseDoc(256);
    responseDoc["success"] = true;
    responseDoc["message"] = responseMessage;
    responseDoc["index"] = server.hasArg("index") ? server.arg("index").toInt() : -1;
    responseDoc["manual"] = server.hasArg("index") ? manualControl[server.arg("index").toInt()] : false;
    responseDoc["state"] = server.hasArg("index") ? manualDeviceState[server.arg("index").toInt()] : false;
    
    String response;
    serializeJson(responseDoc, response);
    server.send(200, "application/json", response);
  } else {
    server.send(400, "application/json", "{\"success\":false, \"error\":\"操作失败\"}");
  }
});
  // 紧急停止切换接口
  server.on("/api/emergency-toggle", HTTP_GET, []() {
    if (!emergencyStopActive) {
      emergencyStopAllDevices();
    } else {
      restoreNormalControl();
    }
    
    DynamicJsonDocument responseDoc(128);
    responseDoc["success"] = true;
    responseDoc["message"] = emergencyStopActive ? "紧急停止已激活" : "恢复正常控制";
    responseDoc["emergencyStopActive"] = emergencyStopActive;
    
    String response;
    serializeJson(responseDoc, response);
    server.send(200, "application/json", response);
  });
  
  // 旧版紧急停止接口
  server.on("/api/emergency", HTTP_GET, []() {
    emergencyStopAllDevices();
    
    DynamicJsonDocument responseDoc(128);
    responseDoc["success"] = true;
    responseDoc["message"] = "所有设备已停止";
    
    String response;
    serializeJson(responseDoc, response);
    server.send(200, "application/json", response);
  });
  
  server.begin();
}

// ==================== 辅助函数 ====================
String formatUptime(unsigned long seconds) {
  unsigned long hours = seconds / 3600;
  unsigned long minutes = (seconds % 3600) / 60;
  return String(hours) + "h " + String(minutes) + "m";
}

// ==================== 继电器状态调试函数 ====================
void checkRelayConsistency() {
  static unsigned long lastCheck = 0;
  unsigned long now = millis();
  
  if (now - lastCheck > 30000) { // 改为每30秒检查一次，减少干扰
    Serial.println("\n🔍 ===== 继电器状态一致性检查 =====");
    
    for (int i = 0; i < RELAY_COUNT; i++) {
      bool actual = digitalRead(RELAY_PINS[i]) == HIGH;
      bool recorded = relayStates[i];
      bool manualState = manualDeviceState[i];
      bool isManual = manualControl[i];
      
      Serial.printf("设备%d[%s]: ", i, RELAY_NAMES[i].c_str());
      Serial.printf("实际=%s, ", actual ? "ON" : "OFF");
      Serial.printf("记录=%s, ", recorded ? "ON" : "OFF");
      Serial.printf("模式=%s, ", isManual ? "手动" : "自动");
      Serial.printf("手动状态=%s", manualState ? "ON" : "OFF");
      
      // 只检查手动模式下的状态
      if (isManual && actual != manualState) {
        Serial.print(" ⚠️ 手动状态不匹配!");
        // 同步手动状态
        manualDeviceState[i] = actual;
        Serial.print(" (已同步手动状态)");
      }
      
      // 更新记录状态为实际状态
      if (actual != recorded) {
        relayStates[i] = actual;
        Serial.print(" (更新记录状态)");
      }
      
      Serial.println();
    }
    
    Serial.println("=====================================\n");
    lastCheck = now;
  }
}

String getFormattedTime() {
    time_t rawTime = timeClient.getEpochTime();
    struct tm *timeInfo;
    timeInfo = localtime(&rawTime);
    
    char timeStr[9];
    strftime(timeStr, sizeof(timeStr), "%H:%M:%S", timeInfo);
    return String(timeStr);
}

String getFormattedDate() {
    time_t rawTime = timeClient.getEpochTime();
    struct tm *timeInfo;
    timeInfo = localtime(&rawTime);
    
    char dateStr[11];
    strftime(dateStr, sizeof(dateStr), "%Y/%m/%d", timeInfo);
    return String(dateStr);
}

String getWeekday() {
    time_t rawTime = timeClient.getEpochTime();
    struct tm *timeInfo;
    timeInfo = localtime(&rawTime);
    
    char weekdayStr[4];
    strftime(weekdayStr, sizeof(weekdayStr), "%a", timeInfo);
    
    String weekStr = String(weekdayStr);
  if (weekStr == "Mon") return "一";
  else if (weekStr == "Tue") return "二";
  else if (weekStr == "Wed") return "三";
  else if (weekStr == "Thu") return "四";
  else if (weekStr == "Fri") return "五";
  else if (weekStr == "Sat") return "六";
  else if (weekStr == "Sun") return "日";
  return weekStr;
}

// ==================== 更新时间 ====================
void updateTime() {
    static unsigned long lastSync = 0;
    unsigned long now = millis();
    
    if (now - lastSync > 60000) {
        timeClient.forceUpdate();
        lastSync = now;
    } else {
        timeClient.update();
    }
    
    currentTime = getFormattedTime();
    currentDate = getFormattedDate();
}

// ==================== 加热器状态调试函数 ====================
void debugHeaterStatus() {
  static unsigned long lastDebug = 0;
  unsigned long now = millis();
  
  if (now - lastDebug > 5000) { // 每5秒输出一次
    Serial.println("\n🔥 ===== 加热器状态调试 =====");
    Serial.printf("温度: 当前=%.2f°C, 目标=%.2f°C, 阈值=%.2f°C\n", 
                  currentTemp, targetTemp, tempThreshold);
    Serial.printf("温差: %.2f°C (目标-当前)\n", targetTemp - currentTemp);
    Serial.printf("加热器状态: 手动模式=%s, 手动状态=%s, 实际状态=%s\n",
                  manualControl[0] ? "是" : "否",
                  manualDeviceState[0] ? "ON" : "OFF",
                  digitalRead(RELAY_PINS[0]) ? "ON" : "OFF");
    Serial.printf("系统状态: 紧急停止=%s, 火灾报警=%s, 报警等级=%d\n",
                  emergencyStopActive ? "是" : "否",
                  fireAlarm ? "是" : "否",
                  alarmLevel);
    Serial.println("==============================\n");
    lastDebug = now;
  }
}

// ==================== 温度控制调试函数 ====================
void debugTemperatureControl() {
  static unsigned long lastDebug = 0;
  unsigned long now = millis();
  
  if (now - lastDebug > 3000) { // 每3秒输出一次
    // 计算温差
    float tempDiff = targetTemp - currentTemp;
    
    // 加热器逻辑
    if (!manualControl[0] && !emergencyStopActive && !fireAlarm) {
      bool shouldHeat = (tempDiff > tempThreshold);
      bool isHeating = digitalRead(RELAY_PINS[0]) == HIGH;
      
      if (shouldHeat != isHeating) {
        Serial.printf("🔥 加热器逻辑: 温差=%.2f°C, 应该%s, 实际%s\n",
                      tempDiff,
                      shouldHeat ? "加热" : "停止",
                      isHeating ? "加热" : "停止");
      }
    }
    
    // 制冷器逻辑
    if (!manualControl[1] && !emergencyStopActive && !fireAlarm) {
      float tempDiffCool = currentTemp - targetTemp;
      bool shouldCool = (tempDiffCool > tempThreshold);
      bool isCooling = digitalRead(RELAY_PINS[1]) == HIGH;
      
      if (shouldCool != isCooling) {
        Serial.printf("❄️ 制冷器逻辑: 温差=%.2f°C, 应该%s, 实际%s\n",
                      tempDiffCool,
                      shouldCool ? "制冷" : "停止",
                      isCooling ? "制冷" : "停止");
      }
    }
    
    lastDebug = now;
  }
}

// ==================== 主程序 ====================
void setup() {
  Serial.begin(115200);
  delay(3000);
  
  Serial.println("\n\n========================================");
  Serial.println("🌿 组培室智能控制系统 V6.9.3（修复版）");
  Serial.println("========================================\n");
  
  // I2C总线诊断（带超时保护）
  scanI2CDevices();
  
  // 从闪存加载设置
  Serial.println("[1/5] 从闪存加载设置...");
  preferences.begin("lab-control", true);
  targetTemp = preferences.getFloat("targetTemp", 25.0);
  targetHumi = preferences.getFloat("targetHumi", 60.0);
  targetLux = preferences.getFloat("targetLux", 10000.0);
  tempThreshold = preferences.getFloat("tempThreshold", 0.5);
  humiThreshold = preferences.getFloat("humiThreshold", 3.0);
  
  for (int i = 0; i < 10; i++) {
    manualControl[i] = preferences.getBool(("manualCtrl" + String(i)).c_str(), false);
    manualDeviceState[i] = preferences.getBool(("manualState" + String(i)).c_str(), false);
  }
  preferences.end();
  
  // 加载报警阈值
  Serial.println("[2/5] 加载报警阈值...");
  loadAlarmThresholds();
  
  // 初始化光照控制
  Serial.println("[3/5] 初始化光照控制...");
  initLightControls();
  loadLightControlsFromFlash();
  
  // 初始化循环控制
  Serial.println("[4/5] 初始化循环控制...");
  loadCycleControlFromFlash();
  
  // 初始化继电器和报警装置
  Serial.println("[5/5] 初始化继电器和报警装置...");
  for (int i = 0; i < RELAY_COUNT; i++) {
    pinMode(RELAY_PINS[i], OUTPUT);
    digitalWrite(RELAY_PINS[i], LOW);
    relayStates[i] = false; // 确保初始状态正确
    Serial.printf("继电器%d[%s] 初始化完成\n", i, RELAY_NAMES[i].c_str());
  }
  
  // 根据I2C可用性决定是否初始化OLED和传感器
  if (i2cAvailable) {
    Serial.println("[6/5] 初始化显示和传感器...");
    initOLED();
    initSensors();
  } else {
    Serial.println("⚠️ I2C总线不可用，跳过OLED和传感器初始化");
    Serial.println("⚠️ 系统将以有限功能模式运行");
    
    // 设置模拟数据标志
    sht40Connected = false;
    bh1750Connected = false;
    oledAvailable = false;
  }
  
  // 连接WiFi
  Serial.println("[7/5] 连接WiFi...");
  connectWiFi();
  
  // 启动Web服务器
  Serial.println("启动Web服务器...");
  setupWebServer();
  
  Serial.println("\n✅ 系统启动完成！");
  Serial.println("🔥 加热器控制已修复，现在应该可以正常工作");
  Serial.println("📊 温度控制逻辑：当温度低于（目标温度-阈值）时开启加热器");
}

// ==================== 主循环 ====================
void loop() {
  server.handleClient();
  
  static unsigned long lastSensorUpdate = 0;
  static unsigned long lastTimeUpdate = 0;
  
  if (millis() - lastSensorUpdate > 2000) {
    readAllSensors();
    checkFireAlarm();
    controlSystem();
    updateOLEDDisplay();
    updateAlarmStatus();
    lastSensorUpdate = millis();
  }
  
  if (millis() - lastTimeUpdate > 1000) {
    if (WiFi.status() == WL_CONNECTED) {
      updateTime();
    }
    lastTimeUpdate = millis();
  }
  
  // 添加加热器状态调试
  debugHeaterStatus();
  
  // 继电器状态一致性检查（频率降低）
  checkRelayConsistency();
  
  static unsigned long lastWiFiCheck = 0;
  if (millis() - lastWiFiCheck > 30000) {
    if (WiFi.status() != WL_CONNECTED) {
      Serial.println("WiFi连接断开，尝试重连...");
      connectWiFi();
    }
    lastWiFiCheck = millis();
  }
  
  // 添加继电器状态调试
  static unsigned long lastRelayDebug = 0;
  if (millis() - lastRelayDebug > 10000) { // 每10秒输出一次
    Serial.println("\n🔍 继电器状态调试:");
    Serial.printf("加热器[0] - 模式: %s, 手动状态: %s, 实际状态: %s\n",
                 manualControl[0] ? "手动" : "自动",
                 manualDeviceState[0] ? "ON" : "OFF",
                 digitalRead(RELAY_PINS[0]) ? "ON" : "OFF");
    Serial.printf("当前温度: %.1f°C, 目标: %.1f°C, 阈值: ±%.1f°C\n",
                 currentTemp, targetTemp, tempThreshold);
    lastRelayDebug = millis();
  }
  
  // 原有的代码
  static unsigned long lastResetMaxChange = 0;
  if (millis() - lastResetMaxChange > 300000) {
    maxTempChange = 0;
    lastResetMaxChange = millis();
  }
}