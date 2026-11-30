// ESP32-S3 + MX1508 + Delta-2A/LDS08RR LiDAR.
// Motor acilista baslar. LiDAR P1 T -> SEVIYE DUSURUCU -> GPIO16.
// LiDAR P1 G -> ortak GND. T hattini 4.8 V iken dogrudan baglamayin.
// LiDAR UART ham baytlarini PC'ye aktarir; lidar_map.py goruntuler.

constexpr uint8_t MOTOR_IN1 = 4;
constexpr uint8_t MOTOR_IN2 = 5;
constexpr uint8_t LIDAR_RX = 16;
constexpr uint32_t MOTOR_PWM_HZ = 10000;
constexpr uint8_t MOTOR_PWM_BITS = 8;
constexpr uint8_t MOTOR_DUTY = 217;  // ~%85
constexpr uint32_t LIDAR_BAUD = 115200;
constexpr uint32_t PC_BAUD = 460800;

HardwareSerial lidarSerial(1);

void setup() {
  // COM USB-C portunun UART hizi. Acilistaki ROM satirlari farkli
  // hizda gelebilir; PC ayrıştırıcısı paket basina yeniden kilitlenir.
  Serial.begin(PC_BAUD);
  lidarSerial.setRxBufferSize(4096);
  lidarSerial.begin(LIDAR_BAUD, SERIAL_8N1, LIDAR_RX, -1);

  pinMode(MOTOR_IN2, OUTPUT);
  digitalWrite(MOTOR_IN2, LOW);
  if (ledcAttach(MOTOR_IN1, MOTOR_PWM_HZ, MOTOR_PWM_BITS)) {
    ledcWrite(MOTOR_IN1, MOTOR_DUTY);
  }
}

void loop() {
  uint8_t buffer[256];
  int availableBytes = lidarSerial.available();
  if (availableBytes <= 0) return;
  size_t count = static_cast<size_t>(availableBytes);
  if (count > sizeof(buffer)) count = sizeof(buffer);
  size_t n = lidarSerial.readBytes(buffer, count);
  if (n > 0) Serial.write(buffer, n);
}
