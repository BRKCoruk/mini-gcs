# Mini Yer Kontrol İstasyonu (Mini GCS)

> For English documentation, see [README.md](./README.md).

ASEC / TEKNOFEST İHA yazılım hazırlığı kapsamında geliştirilen; sade, modüler ve ileride otonom görev veya görüntü işleme projelerine doğrudan bağlanabilecek mini yer kontrol istasyonu.

## Modül Yapısı

- `src/mini_gcs/core/`: İHA/simülasyon bağlantısı (`MockDroneAdapter` ve `MavlinkDroneAdapter`), ortak telemetri veri modelleri ve CSV uçuş kaydı (`FlightLogger`).
- `src/mini_gcs/vision/`: Canlı kamera/video hattı (`VisionPipeline`), takılabilir hedef tespit arayüzü (`TargetDetector`, `ColorTargetDetector`), normalize eksen verileri ve kare bazlı CSV kaydı (`VisionLogger`).
- `src/mini_gcs/guidance/`: 10 Hz otonom hedef takip motoru (`GuidanceEngine`), görsel güdüm kontrolcüsü (`VisualServoController`), hız/irtifa güvenlik kilitleri ve `logs/guidance_*.csv` kaydı (`GuidanceLogger`).
- `src/mini_gcs/server/`: FastAPI tabanlı REST komut uçları (`set_mode` dahil), `/api/vision/*` MJPEG, `/api/guidance/*`, güvenli `/api/logs*` tekrar uçları ve saniyede 5 Hz WebSocket telemetri yayını.
- `src/mini_gcs/web/`: Kurulum gerektirmeyen QGroundControl tarzı kokpit arayüzü (tam ekran Harita ↔ PiP Kamera geçişi, saf SVG Yapay Ufuk PFD, Uçuş Öncesi Kontrol şeridi, 4 sekmeli kontrol paneli ve CSV uçuş tekrarı).
- `src/mini_gcs/tools/`: Yerel MAVLink v2 UDP test simülatörü (`mavlink_sim.py`) ve örnek hedef videosu üreticisi (`sample_video.py`).

## Kurulum

### Windows (PowerShell)
```powershell
py -3 -m venv .venv
.\.venv\Scripts\python.exe -m pip install --upgrade pip
.\.venv\Scripts\python.exe -m pip install -e ".[dev]"
.\.venv\Scripts\pytest.exe -v
```

### Ubuntu / Linux
```bash
python3 -m venv .venv
.venv/bin/python -m pip install --upgrade pip
.venv/bin/python -m pip install -e ".[dev]"
.venv/bin/pytest -v
```

## Çalıştırma ve Kullanım

Sunucuyu başlatın:

- **Windows:** `.\.venv\Scripts\python.exe -m mini_gcs`
- **Ubuntu / Linux:** `.venv/bin/python -m mini_gcs`

Ardından tarayıcıda `http://127.0.0.1:8000` adresini açın:
- **Mock Simülatör (Kurulumsuz):** Kaynak olarak `Mock Simülatör` (`mock://local`) seçili iken **Bağlan -> ARM -> TAKEOFF -> LAND / RTL** akışını doğrudan deneyebilirsiniz.
- **ArduPilot SITL / Pixhawk:** Kaynak olarak `MAVLink UDP/Serial` seçip adres kutusuna `udp:127.0.0.1:14550` (veya `tcp:127.0.0.1:5760` / seri port) girerek bağlanabilirsiniz.
- **Gerçek ArduPilot SITL (Windows WSL2 `Ubuntu-24.04`):**
  1. Terminal 1 (ArduPilot Copter SITL):
     ```powershell
     wsl -d Ubuntu-24.04 -u root -- bash -lc "cd /opt/ardupilot-sitl && ./arducopter --wipe --model quad --defaults copter.parm --home 40.1281,32.9951,950,0 --serial0 tcp:0"
     ```
  2. Terminal 2 (Mini GCS): `.\.venv\Scripts\python.exe -m mini_gcs` -> Kaynak: `MAVLink UDP/Serial`, Adres: `tcp:127.0.0.1:5760` -> ~25-30 sn EKF/GPS kilidinden sonra **ARM -> TAKEOFF / Rota**.
- **Yerel MAVLink UDP Testi (ArduPilot SITL olmadan):** Gerçek `COMMAND_ACK` ve rota el sıkışmasını iki terminalde test etmek için:
  1. Terminal 1: `.\.venv\Scripts\python.exe -m mini_gcs.tools.mavlink_sim` (Ubuntu: `.venv/bin/python -m mini_gcs.tools.mavlink_sim`)
  2. Terminal 2: `.\.venv\Scripts\python.exe -m mini_gcs` -> Tarayıcıda `MAVLink UDP/Serial` (`udp:127.0.0.1:14550`) seçip **Bağlan** butonuna basın.
- **Uçuş, Görüntü ve Güdüm Kayıtları:** Her aktif bağlantıda telemetri (`logs/flight_*.csv`), aktif kamerada hedef tespiti (`logs/vision_*.csv`), otonom takipte ise üretilen hız/yaw komutları (`logs/guidance_*.csv`) otomatik kaydedilir.
- **Canlı Kamera ve Hedef Tespiti (Faz 2):**
  1. Fiziksel kamera yoksa örnek test videosu üretin: `.\.venv\Scripts\python.exe -m mini_gcs.tools.sample_video` (`samples/demo_targets.avi` oluşturur).
  2. Tarayıcıdaki **Canlı Kamera & Hedef Tespiti** kartından kaynağı (`samples/demo_targets.avi`, kamera indeksi `0` veya RTSP URL) ve hedef rengini (`Kırmızı` / `Mavi` / `Yeşil` / `Sarı`) seçip **Kamerayı Başlat** butonuna basın; merkez sapma `(dx, dy)` (`-1.0 .. +1.0`), FPS ve işlem gecikmesi (`ms`) canlı izlenir.
- **Otonom Hedef Takibi (Faz 3):**
  1. Drone bağlı, `ARM` edilmiş, `GUIDED` modda (`>= 2.0 m` ve `<= 50.0 m` irtifada), pil `%20` üstünde ve kamera akışı aktif iken sağ paneldeki **Otonom Hedef Takibi** kartından kamera yerleşimini (`Öne Bakan` veya `Aşağı Bakan`) seçip **Takibi Başlat** butonuna basın.
  2. Güvenlik kilitleri: Uçuş modu `GUIDED` dışına çıkarsa (pilot müdahalesi), hedef `3.0 sn` kaybolursa, kamera karesi `2.0 sn` donarsa, pil `%20` altına düşerse veya **Takibi Kes (Acil Dur)** butonuna basılırsa sistem anında `(0, 0, 0, 0)` fren gönderip güvenli beklemeye geçer.
- **Kokpit Arayüzü v2 ve Uçuş Tekrarı (Faz 4):**
  - Sağ üstteki **Yapay Ufuk (PFD)** gerçek MAVLink `ATTITUDE` (`roll`, `pitch`) ve `VFR_HUD` (`climb`, `groundspeed`, `heading`) verilerini gösterir; **Harita ↔ Kamera Değiştir** butonuyla kamera ana sahneye alınıp harita köşeye küçültülebilir.
  - **Kayıt** sekmesinden geçmiş uçuş CSV kayıtları (`logs/*.csv`) harita ve PFD üzerinde tekrar oynatılabilir (canlı drone bağlıyken güvenlik nedeniyle devre dışıdır).
