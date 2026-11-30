# 2WD LiDAR aracı

İki TT motor, bir sarhoş teker ve Xiaomi/Viomi LDS08RR için 3D baskı şasi, 70 mm LiDAR yükseltmesi ve ESP32-S3 N16R8 yazılımı.

![70 mm yükseltmenin montajı](2WD/LiDAR_70mm/LiDAR_70mm_Montaj.png)

| Bölüm | İçerik |
| --- | --- |
| [Baskı ve montaj](2WD/README.md) | V2 şasi, LiDAR tablası, yükseltme çerçeveleri ve plastik bağlantılar |
| [Düzenlenebilir şasi](2WD/Fusion_Govde_V2) | Fusion F3D, STEP, STL ve Bambu Studio projesi |
| [Tasarım kodu](2WD/Tasarim_Kodu/README.md) | Fusion şasi betiği, LiDAR tablası, çerçeve ve cıvata geometrileri |
| [ESP32 yazılımı ve kablolama](firmware/README.md) | LiDAR dönüş motorunun PWM kontrolü ve tarama verisinin TCP veya USB üzerinden aktarılması |
| [Masaüstü SLAM uygulaması](slam/README.md) | Canlı 2B doluluk haritası, yerel konum takibi ve PNG çıktısı |

Donanım montajını [baskı ve montaj kılavuzundan](2WD/README.md) başlat. ESP32 yazılımı LiDAR verisini ve tarayıcının dönüş motorunu yönetir. Canlı harita için bilgisayarda [SLAM uygulamasını](slam/README.md) çalıştır.

[ESP32-S3 Tiny Breadboard](https://makerworld.com/en/models/983820-esp32-s3-tiny-breadboard-mian-bao-ban#profileId-958048) isteğe bağlı bir parçadır. Dosyayı tasarımcının MakerWorld sayfasından indir.
