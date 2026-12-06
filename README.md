# Mini Yer Kontrol İstasyonu (Mini GCS)

ASEC / TEKNOFEST İHA yazılım hazırlığı kapsamında geliştirilen; sade, modüler ve ileride otonom görev veya görüntü işleme projelerine doğrudan bağlanabilecek mini yer kontrol istasyonu.

## Modül Yapısı

- `src/mini_gcs/core/`: İHA/simülasyon bağlantısı (`MockDroneAdapter` ve `MavlinkDroneAdapter`), ortak telemetri veri modelleri ve CSV uçuş kaydı (`FlightLogger`).
- `src/mini_gcs/server/`: FastAPI tabanlı REST komut uçları ve saniyede 5 Hz WebSocket telemetri yayını.
- `src/mini_gcs/web/`: Kurulum gerektirmeyen tarayıcı arayüzü (Leaflet harita, 4 pervaneli drone simgesi, haritadan rota planlama, telemetri kartları, uçuş komut butonları, olay günlüğü).
- `src/mini_gcs/tools/`: Yerel MAVLink v2 UDP test simülatörü (`mavlink_sim.py`).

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
- **ArduPilot SITL / Pixhawk:** Kaynak olarak `MAVLink UDP/Serial` seçip adres kutusuna `udp:127.0.0.1:14550` (veya seri port) girerek bağlanabilirsiniz.
- **Yerel MAVLink UDP Testi (ArduPilot SITL olmadan):** Gerçek `COMMAND_ACK` ve rota el sıkışmasını iki terminalde test etmek için:
  1. Terminal 1: `.\.venv\Scripts\python.exe -m mini_gcs.tools.mavlink_sim` (Ubuntu: `.venv/bin/python -m mini_gcs.tools.mavlink_sim`)
  2. Terminal 2: `.\.venv\Scripts\python.exe -m mini_gcs` -> Tarayıcıda `MAVLink UDP/Serial` (`udp:127.0.0.1:14550`) seçip **Bağlan** butonuna basın.
- **Uçuş Kayıtları:** Her aktif bağlantıda telemetri otomatik olarak `logs/` klasörüne CSV dosyası olarak kaydedilir.
