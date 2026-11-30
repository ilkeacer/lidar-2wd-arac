# Tasarım kodu

Şasiyi düzenlemek için [Fusion arşivini](../Fusion_Govde_V2/2WD_LiDAR_Govde_V2.f3d) aç. Şasiyi yeniden oluşturmak için Autodesk Fusion'daki **Scripts and Add-Ins** penceresine [Fusion_Govde_V2](Fusion_Govde_V2) klasörünü ekleyip betiği çalıştır.

Bu klasörde Python 3.11 ile şu komutlar LiDAR tablasını, 70 mm yan çerçeveleri ve bağlantıları yeniden üretir:

```text
python -m pip install -r requirements.txt
python lidar_robot.py
python lidar_70mm.py
python lidar_70mm.py --split
python lidar_sensor_fasteners.py
```

Çıktılar `2WD/Yeniden_uretilen/` altında oluşturulur. Betikler STL dosyalarını ve dilimleme girdilerini üretir. Bambu Studio profilleri [Baski_Profilleri](Baski_Profilleri) klasöründedir. CAD kontrolleri montaj boşluklarını ve cıvata-somun diş uyumunu sınar.
