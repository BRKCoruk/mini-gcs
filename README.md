# Mini Yer Kontrol İstasyonu (Mini GCS)

ASEC / TEKNOFEST İHA yazılım hazırlığı kapsamında geliştirilen; sade, modüler ve ileride otonom görev veya görüntü işleme projelerine doğrudan bağlanabilecek mini yer kontrol istasyonu.

## Modül Yapısı

- `src/mini_gcs/core/`: İHA/simülasyon bağlantısı (`MockDroneAdapter` ve `MavlinkDroneAdapter`), ortak telemetri veri modelleri ve CSV uçuş kaydı (`FlightLogger`).
- `src/mini_gcs/vision/`: Canlı kamera/video hattı (`VisionPipeline`), takılabilir hedef tespit arayüzü (`TargetDetector`, `ColorTargetDetector`), normalize eksen verileri ve kare bazlı CSV kaydı (`VisionLogger`).
- `src/mini_gcs/server/`: FastAPI tabanlı REST komut uçları, `/api/vision/*` MJPEG akış uçları ve saniyede 5 Hz WebSocket telemetri yayını.
- `src/mini_gcs/web/`: Kurulum gerektirmeyen tarayıcı arayüzü (Leaflet harita, 4 pervaneli drone simgesi, haritadan rota planlama, canlı kamera ve hedef kilitleme paneli, telemetri kartları, uçuş komut butonları, olay günlüğü).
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
- **Uçuş ve Görüntü Kayıtları:** Her aktif bağlantıda telemetri (`logs/flight_*.csv`), aktif kamerada ise hedef tespit ve gecikme metrikleri (`logs/vision_*.csv`) otomatik kaydedilir.
- **Canlı Kamera ve Hedef Tespiti (Faz 2):**
  1. Fiziksel kamera yoksa örnek test videosu üretin: `.\.venv\Scripts\python.exe -m mini_gcs.tools.sample_video` (`samples/demo_targets.avi` oluşturur).
  2. Tarayıcıdaki **Canlı Kamera & Hedef Tespiti** kartından kaynağı (`samples/demo_targets.avi`, kamera indeksi `0` veya RTSP URL) ve hedef rengini (`Kırmızı` / `Mavi` / `Yeşil` / `Sarı`) seçip **Kamerayı Başlat** butonuna basın; merkez sapma `(dx, dy)` (`-1.0 .. +1.0`), FPS ve işlem gecikmesi (`ms`) canlı izlenir.
