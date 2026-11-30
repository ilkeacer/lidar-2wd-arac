# ESP32-S3 LiDAR yazılımı

[Wi-Fi sürümü](lidar_wifi/lidar_wifi.ino), ESP32-S3 N16R8 ile LiDAR'ın P2 dönüş motoruna PWM verir ve aldığı UART paketlerini TCP **8765** üzerinden iletir. Ev ağında keşif duyuruları UDP **8766** portuna gönderilir. `LiDAR-SLAM-ESP` erişim noktasında varsayılan adres **192.168.4.1**. [Seri USB sürümü](lidar_usb/lidar_usb.ino) ham veriyi 460800 baud ile aktarır.

## Kurulum

1. [wifi_config.example.h](lidar_wifi/wifi_config.example.h) dosyasını `lidar_wifi/wifi_config.h` olarak kopyala. Ağ bilgilerini ve erişim noktası parolasını kendi kopyanda doldur.
2. Arduino IDE'de **ESP32S3 Dev Module** seç. [Kart ayarları](lidar_wifi/sketch.yaml) 16 MB flash ve OPI PSRAM yapılandırmasını gösterir. Programlama için kartın COM USB-C bağlantısını kullan.
3. ESP32 ve bilgisayarı aynı Wi-Fi ağına bağla. Alternatif olarak ESP32'nin erişim noktasına bağlan. TCP akışını [masaüstü SLAM uygulamasıyla](../slam/README.md) aç. ROS 2 kullanırken bunları `sensor_msgs/msg/LaserScan` mesajlarına dönüştüren bir köprü gerekir.

## Kablolama

| LiDAR veya ESP ucu | Bağlantı |
| --- | --- |
| P1 `V` | Kart için doğrulanmış regüle 5 V |
| P1 `G` | ESP GND, motor sürücüleri ve besleme eksi ucu ile ortak |
| P1 `T` | 10 kΩ üst direnç üzerinden ESP `GPIO16` (UART RX). Orta noktadan GND'ye seri 10 kΩ + 10 kΩ. |
| P2 motorun iki teli | P2 fişini LiDAR PCB'sinden çıkar ve motor tarafındaki iki teli LiDAR'a ayrılan MX1508'in MOTOR-A çıkışına bağla |
| ESP `GPIO4` / `GPIO5` | LiDAR MX1508 `IN1` / `IN2` |
| P1 `+` / `−` | Harici sürücü P2 motorunu sürerken boş bırak |

Uçları PCB üzerindeki işaretlerden doğrula. GPIO16'yı bağlamadan önce direnç bölücünün orta noktasındaki UART seviyesini ölç. LiDAR dönüş motoruna doğrulanmış motor beslemesini kullan. Teker motorları ikinci MX1508'in iki çıkışına bağlanır.

Seri iki 18650 hücre kullanıyorsan korumalı paketten, pilin kullanım aralığında 5 V verebilen bir regülatörle P1 V ve ESP'nin 5 V hattına ayrı kollar çek. Regülatörü yük yokken ayarla ve motorlar çalışırken voltajı tekrar ölç. Programlama sırasında ESP'nin harici 5 V kolunu ayır. [ESP32-S3 güç girişi seçenekleri](https://docs.espressif.com/projects/esp-idf/en/v5.3/esp32s3/hw-reference/esp32s3/user-guide-devkitc-1.html#power-supply-options)
