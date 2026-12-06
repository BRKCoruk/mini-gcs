# Mini Yer Kontrol İstasyonu (Mini GCS)

ASEC / TEKNOFEST İHA yazılım hazırlığı kapsamında geliştirilen; sade, modüler ve ileride otonom görev veya görüntü işleme projelerine doğrudan bağlanabilecek mini yer kontrol istasyonu.

## Planlanan Modül Yapısı

- `src/mini_gcs/core/`: İHA/simülasyon bağlantısı (`MockDrone` ve `MAVLink`), ortak telemetri veri modelleri ve CSV uçuş kaydı.
- `src/mini_gcs/server/`: FastAPI tabanlı REST komut uçları ve WebSocket telemetri yayını.
- `src/mini_gcs/web/`: Kurulum gerektirmeyen tarayıcı arayüzü (Leaflet harita, telemetri kartları, uçuş komut butonları).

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
