#include <Arduino.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include "esp_camera.h"
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"
#include <WebServer.h>

// ===== 要连接的 ESP32-C3 热点信息 =====
const char* sta_ssid = "ESP32-C3-Data";
const char* sta_password = "12345678";

// ===== 固定静态 IP =====
IPAddress local_IP(192, 168, 4, 10);   
IPAddress gateway(192, 168, 4, 1);    
IPAddress subnet(255, 255, 255, 0);   

const uint16_t CMD_PORT = 8888;

// ===== 摄像头引脚定义 =====
#define PWDN_GPIO_NUM     32
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM      0
#define SIOD_GPIO_NUM     26
#define SIOC_GPIO_NUM     27
#define Y9_GPIO_NUM       35
#define Y8_GPIO_NUM       34
#define Y7_GPIO_NUM       39
#define Y6_GPIO_NUM       36
#define Y5_GPIO_NUM       21
#define Y4_GPIO_NUM       19
#define Y3_GPIO_NUM       18
#define Y2_GPIO_NUM        5
#define VSYNC_GPIO_NUM    25
#define HREF_GPIO_NUM     23
#define PCLK_GPIO_NUM     22

// 【新增】ESP32-CAM 背面的小红灯（低电平点亮）
#define RED_LED_PIN       33

WebServer streamServer(80);
WiFiServer cmdServer(CMD_PORT);

// 初始化摄像头
void initCamera() {
  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_sscb_sda = SIOD_GPIO_NUM;
  config.pin_sscb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;

  if(psramFound()){
    config.frame_size = FRAMESIZE_VGA;
    config.jpeg_quality = 15; // 保持 15 防带宽阻塞
    config.fb_count = 2;
  } else {
    config.frame_size = FRAMESIZE_QVGA;
    config.jpeg_quality = 15;
    config.fb_count = 1;
  }

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    ESP.restart(); // 发生错误直接静默重启，不发串口垃圾信息
  }

  sensor_t * s = esp_camera_sensor_get();
  if (s) {
    s->set_brightness(s, 1);
    s->set_contrast(s, 1);
    s->set_saturation(s, 1);
    s->set_ae_level(s, -1);
    s->set_gainceiling(s, GAINCEILING_8X);
    s->set_lenc(s, 1);
    s->set_dcw(s, 1);
    s->set_bpc(s, 1);
    s->set_wpc(s, 1);
    s->set_raw_gma(s, 1);
  }
}

// 视频流推流
void handle_jpg_stream() {
  WiFiClient client = streamServer.client();
  String response = "HTTP/1.1 200 OK\r\n";
  response += "Content-Type: multipart/x-mixed-replace; boundary=frame\r\n\r\n";
  client.print(response);

  char header[128]; 

  while (client.connected()) {
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) continue;

    size_t h_len = snprintf(header, sizeof(header), "--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n", fb->len);
    client.write((uint8_t*)header, h_len);
    client.write(fb->buf, fb->len);
    client.print("\r\n");

    esp_camera_fb_return(fb);
    delay(1); 
  }
}

// TCP指令任务 (纯净透传)
void cmdTask(void *pvParameters) {
  cmdServer.begin();
  cmdServer.setNoDelay(true);

  WiFiClient cmdClient;

  for(;;) {
    // 1. STM32 -> 电脑端
    if (Serial.available()) {
      String stm32_msg = Serial.readStringUntil('\n');
      stm32_msg.trim();
      if (stm32_msg.length() > 0 && cmdClient && cmdClient.connected()) {
        cmdClient.println(stm32_msg);
      }
    }

    // 处理网络连接
    if (!cmdClient || !cmdClient.connected()) {
      cmdClient = cmdServer.available();
      if (cmdClient) {
        cmdClient.setNoDelay(true); 
      }
      vTaskDelay(50 / portTICK_PERIOD_MS);
      continue;
    }

    // 2. 电脑端 -> STM32
    if (cmdClient.available()) {
      String cmd = cmdClient.readStringUntil('\n');
      cmd.trim();
      if (cmd.length() > 0) {
        // 【关键】整个程序唯一允许向串口发送数据的地方！
        Serial.println(cmd);
      }
    }

    vTaskDelay(10 / portTICK_PERIOD_MS);
  }
}

void setup() {
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);

  // 初始化串口给 STM32 通信
  Serial.begin(115200);
  Serial.setTimeout(10);

  // 初始化指示灯
  pinMode(RED_LED_PIN, OUTPUT);
  digitalWrite(RED_LED_PIN, HIGH); // 初始熄灭 (高电平灭)

  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true); 
  WiFi.config(local_IP, gateway, subnet);
  WiFi.begin(sta_ssid, sta_password);
  esp_wifi_set_ps(WIFI_PS_NONE); 

  // ==========================================
  // 静默连接 WiFi，用背面的小红灯闪烁来代替 Print
  // ==========================================
  int cnt = 0;
  bool led_state = false;
  while (WiFi.status() != WL_CONNECTED && cnt < 30) {
    led_state = !led_state;
    digitalWrite(RED_LED_PIN, led_state ? LOW : HIGH); // 闪烁
    delay(500);
    cnt++;
  }

  if (WiFi.status() != WL_CONNECTED) {
    ESP.restart(); // 连不上直接重启，不发串口垃圾信息
  }

  // 连上 WiFi 后，红灯常亮，提示你可以开启电脑端 Python 了
  digitalWrite(RED_LED_PIN, LOW); 

  initCamera();

  xTaskCreatePinnedToCore(cmdTask, "CmdTask", 4096, NULL, 1, NULL, 0);

  streamServer.on("/stream", handle_jpg_stream);
  streamServer.begin();
}

void loop() {
  streamServer.handleClient();
}