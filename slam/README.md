# Masaüstü LiDAR SLAM

LDS08RR/Delta-2A taramalarından 2B doluluk haritası çıkarır. Ardışık taramaları eşleştirerek sensörün yerel konumunu ve izlediği yolu gösterir. Wi-Fi için [ESP32 LiDAR firmware’ini](../firmware/README.md), seri bağlantı için [USB firmware’ini](../firmware/lidar_usb/lidar_usb.ino) kullan.

## Windows

Depo kökünde PowerShell aç:

```powershell
py -3 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r slam\requirements.txt
.\.venv\Scripts\python.exe slam\lidar_map.py --transport wifi --host auto
```

Otomatik keşif için bilgisayar ve ESP32 aynı ağda olmalı. Elinde ESP32’nin IP adresi varsa `--host` parametresine doğrudan yaz. Bilgisayar `LiDAR-SLAM-ESP` ağına bağlıysa `--host 192.168.4.1` kullanabilirsin. USB sürümü için komutta `--transport serial --port COM5` kullan ve `COM5` yerine Windows’ta görünen portu yaz.

## Linux

```bash
python3 -m venv .venv
.venv/bin/python -m pip install -r slam/requirements.txt
.venv/bin/python slam/lidar_map.py --transport wifi --host auto
```

USB sürümü için `--transport serial --port /dev/ttyACM0` kullan ve gerekirse aygıt yolunu değiştir.

Pencere açıkken **T** haritayı sıfırlar, **M** haritayı `slam/kaydedilen_harita.png` olarak kaydeder. `--map-size` harita kenarını metre olarak ayarlar. Varsayılan kenar 12 metredir.

Uygulama Python ile doğrudan çalışır. Tarama eşleştirmesi yereldir ve uzun rotalarda biriken konum hatasını kapalı döngüyle düzeltmez.
