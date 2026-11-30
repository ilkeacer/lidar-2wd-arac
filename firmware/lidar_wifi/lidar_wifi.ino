// ESP32-S3 + MX1508 + Delta-2A/LDS08RR.
// LiDAR P1 T -> 3.3 V seviye dusurucu -> GPIO16; LiDAR G -> ortak GND.
// TCP verisi mevcut Wi-Fi aginda ve ESP'nin kendi yedek aginda sunulur.

#include <WiFi.h>
#include <WiFiUdp.h>
#include "wifi_config.h"

constexpr uint8_t MOTOR_IN1 = 4;
constexpr uint8_t MOTOR_IN2 = 5;
constexpr uint8_t LIDAR_RX = 16;
constexpr uint32_t MOTOR_PWM_HZ = 10000;
constexpr uint8_t MOTOR_PWM_BITS = 8;
constexpr uint8_t MOTOR_DUTY = 217;
constexpr uint32_t LIDAR_BAUD = 115200;
constexpr uint16_t DISCOVERY_PORT = 8766;
constexpr char DISCOVERY_MESSAGE[] = "LIDAR_SLAM_ESP_V1";

HardwareSerial lidarSerial(1);
WiFiServer server(WIFI_PORT);
WiFiClient client;
WiFiUDP discovery;
uint32_t lastAnnouncement = 0;
uint32_t lastReconnect = 0;

void setup() {
  Serial.begin(115200);  // Yalnizca tanilama; LiDAR verisi USB'ye gonderilmez.

  WiFi.mode(WIFI_AP_STA);
  WiFi.softAPConfig(IPAddress(192, 168, 4, 1),
                    IPAddress(192, 168, 4, 1),
                    IPAddress(255, 255, 255, 0));
  if (!WiFi.softAP(WIFI_SSID, WIFI_PASSWORD, 6, false, 1)) {
    Serial.println("LiDAR yedek Wi-Fi agi acilamadi.");
  }
  WiFi.begin(STA_SSID, STA_PASSWORD);
  WiFi.setAutoReconnect(true);
  server.begin();
  server.setNoDelay(true);
  discovery.begin(8767);
  Serial.print("LiDAR yedek ag: ");
  Serial.println(WiFi.softAPIP());

  lidarSerial.setRxBufferSize(4096);
  lidarSerial.begin(LIDAR_BAUD, SERIAL_8N1, LIDAR_RX, -1);
  pinMode(MOTOR_IN2, OUTPUT);
  digitalWrite(MOTOR_IN2, LOW);
  if (ledcAttach(MOTOR_IN1, MOTOR_PWM_HZ, MOTOR_PWM_BITS)) {
    ledcWrite(MOTOR_IN1, MOTOR_DUTY);
  } else {
    Serial.println("Motor PWM baslatilamadi.");
  }
}

void loop() {
  uint32_t now = millis();
  if (WiFi.status() == WL_CONNECTED) {
    if (now - lastAnnouncement >= 1000) {
      discovery.beginPacket(WiFi.broadcastIP(), DISCOVERY_PORT);
      discovery.write(reinterpret_cast<const uint8_t *>(DISCOVERY_MESSAGE),
                      sizeof(DISCOVERY_MESSAGE) - 1);
      discovery.endPacket();
      lastAnnouncement = now;
    }
  } else if (now - lastReconnect >= 10000) {
    WiFi.reconnect();
    lastReconnect = now;
  }

  if (!client || !client.connected()) {
    client.stop();
    client = server.accept();
  }

  int waiting = lidarSerial.available();
  if (waiting <= 0) {
    delay(1);
    return;
  }

  uint8_t buffer[256];
  size_t count = static_cast<size_t>(waiting);
  if (count > sizeof(buffer)) count = sizeof(buffer);
  size_t received = lidarSerial.readBytes(buffer, count);
  if (received && client && client.connected()) {
    if (client.write(buffer, received) != received) {
      client.stop();  // Eksik akista PC yeniden baglanarak pakete kilitlenir.
    }
  }
}
