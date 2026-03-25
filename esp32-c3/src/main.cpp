#include <Arduino.h>
#include <WiFi.h>
#include <WiFiClient.h>

// ====================== 固定IP配置（核心！）======================
// ESP32-C3 AP的固定IP（网关）
IPAddress apIP(192, 168, 4, 1);
IPAddress gateway(192, 168, 4, 1);
IPAddress subnet(255, 255, 255, 0);

// ====================== WiFi AP配置 ======================
#define AP_SSID "ESP32-C3-Data"    // 必须和CAM代码中的sta_ssid一致
#define AP_PSW  "12345678"         // 必须和CAM代码中的sta_password一致
#define AP_PORT 8080               // 固定TCP端口，电脑端监听192.168.4.1:8080

// ====================== 传感器引脚 ======================
#define LDR_PIN 3                  // 光敏传感器AO (GPIO3 = ADC1_CH3)
#define SOIL_MOISTURE_PIN 2        // YL-69 AO (GPIO2 = ADC1_CH2)

// ====================== 校准参数 ======================
#define SOIL_DRY_ADC 4095
#define SOIL_WET_ADC 1024
#define LDR_DARK_ADC 4095
#define LDR_BRIGHT_ADC 100

// ====================== 全局变量 ======================
WiFiServer server(AP_PORT);       // TCP服务器（固定端口8080）
WiFiClient client;                // 客户端连接对象
unsigned long lastSendTime = 0;   // 用于非阻塞定时发送

// ====================== 传感器采集函数 ======================
void readSensors(int &ldrAdc, int &lightPercent, int &soilAdc, int &soilMoisture) {
  // 读取光敏数据
  ldrAdc = analogRead(LDR_PIN);
  lightPercent = map(ldrAdc, LDR_DARK_ADC, LDR_BRIGHT_ADC, 0, 100);
  lightPercent = constrain(lightPercent, 0, 100);

  // 读取土壤湿度数据
  soilAdc = analogRead(SOIL_MOISTURE_PIN);
  soilMoisture = map(soilAdc, SOIL_DRY_ADC, SOIL_WET_ADC, 0, 100);
  soilMoisture = constrain(soilMoisture, 0, 100);
}

void setup() {
  // 初始化串口
  Serial.begin(115200);
  delay(1000);

  // 初始化ADC (ESP32-C3 默认是12位分辨率 0-4095)
  analogReadResolution(12);

  // ====================== 1. 配置并启动固定IP的WiFi AP ======================
  Serial.println("\n正在搭建固定IP的WiFi AP...");
  WiFi.mode(WIFI_AP);

  // 步骤1：先断开原有AP（如果存在）
  WiFi.softAPdisconnect(true);
  
  // 步骤2：设置AP参数（固定IP）
  WiFi.softAPConfig(apIP, gateway, subnet);
  
  // 步骤3：启动AP 【修复编译报错的地方】
  // 参数说明：SSID, 密码, 信道(1), 是否隐藏(0), 最大连接数(4)
  // 注意：ESP32 默认就是关闭 AP 隔离的，直接传这 5 个参数即可。
  WiFi.softAP(AP_SSID, AP_PSW, 1, 0, 4); 

  // 打印固定IP信息（一劳永逸）
  Serial.println("✅ ESP32-C3 AP启动成功！");
  Serial.print("AP固定IP（网关）：");
  Serial.println(apIP);
  Serial.print("WiFi名称：");
  Serial.println(AP_SSID);
  Serial.print("传感器数据TCP端口：");
  Serial.println(AP_PORT);
  Serial.println("👉 电脑端/CAM端 接收地址：192.168.4.1:8080");

  // ====================== 2. 启动TCP服务器 ======================
  server.begin();
  server.setNoDelay(true); // 关闭服务端的Nagle算法
  Serial.println("✅ TCP服务器已启动，等待电脑连接...");
}

void loop() {
  // ====================== 1. 处理电脑客户端连接 ======================
  WiFiClient newClient = server.available();
  if (newClient) {
    // 如果有新的连接进来，且旧连接还在，就踢掉旧的（防止 Python 重启后连不上）
    if (client) {
      client.stop();
    }
    client = newClient;
    client.setNoDelay(true); // 【关键优化】关闭客户端的 Nagle 算法，确保数据 0 延迟推送
    Serial.println("✅ 电脑已连接，开始推送传感器数据！");
  }

  // ====================== 2. 非阻塞定时推送数据 ======================
  // 只有当电脑连着，并且距离上次发送超过 1000 毫秒（1秒）时才发送
  if (client.connected()) {
    if (millis() - lastSendTime >= 1000) {
      lastSendTime = millis();

      int ldrAdc, lightPercent, soilAdc, soilMoisture;
      readSensors(ldrAdc, lightPercent, soilAdc, soilMoisture);

      // 构建JSON数据（电脑端易解析）
      String data = "{\"ldr_adc\":" + String(ldrAdc) + 
                    ",\"light_percent\":" + String(lightPercent) + 
                    ",\"soil_adc\":" + String(soilAdc) + 
                    ",\"soil_moisture\":" + String(soilMoisture) + "}\n"; // 必须带\n，Python靠这个分割粘包
      
      client.print(data);
      Serial.print("推送数据: ");
      Serial.print(data);
    }
  } else if (client) {
    // 客户端意外断开时的处理
    client.stop();
    Serial.println("❌ 电脑已断开连接。");
  }
}