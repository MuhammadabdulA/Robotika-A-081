# Robot Ambatron: Kendali Gerak Berbasis Objek dengan YOLO11n

**Muhammad Abdul Aziz, NPM 23081010209**
Program Studi Informatika, UPN "Veteran" Jawa Timur

Pengembangan *Robot Cerdas Bela Negara BNU Generasi II*. Kamera di robot dibaca oleh YOLO11n di laptop, lalu objek yang terlihat diterjemahkan menjadi satu perintah gerak dan dikirim ke ESP32 lewat USB.

| Yang dilihat kamera | Gerak robot | Byte serial |
|---|---|---|
| Kamera ditutup telapak tangan | Maju | `1` |
| HP (`cell phone`) | Belok kanan | `3` |
| Tas (`backpack`, `handbag`) | Belok kiri | `2` |
| Gelas (`cup`, `wine glass`) | Mundur | `4` |
| Manusia (`person`) | Berhenti | `0` |
| Tidak ada objek di atas | Berhenti | `0` |

## Isi folder

| File | Fungsi |
|---|---|
| `robot_ambatron/robot_ambatron.ino` | Firmware ESP32: perintah `0`–`5`, identitas `?`, watchdog 1 detik, kecepatan `L/M/H`. Bisa di-compile dengan ESP32 core 2.x maupun 3.x |
| `ambatron.py` | Program utama (deteksi, keputusan, serial, log, analisis) |
| `run_ambatron.bat` | Menu klik-dua-kali untuk Windows |
| `robot_ambatron.ipynb` | Versi notebook dari program yang sama, untuk Jupyter / VS Code |

## Cara menjalankan

1. Buka `robot_ambatron/robot_ambatron.ino` di Arduino IDE, pilih board **ESP32 Dev Module** (atau DOIT ESP32 DEVKIT V1), lalu **Upload**. **Tutup Serial Monitor** setelahnya.
2. Colok ESP32 ke laptop dengan kabel USB data, dan pasang webcam menghadap ke depan robot.
3. Klik dua kali `run_ambatron.bat`, lalu pilih **[1] JALANKAN ROBOT**. Library Python diinstal otomatis saat pertama kali.
4. Di jendela kamera: `q` = keluar (log tersimpan), `spasi` = jeda, `s` = screenshot.

Port ESP32 dicari otomatis (VID/PID chip USB-serial + balasan `AMBATRON` atas perintah `?`). Jika tidak ditemukan, program berjalan dalam **DRY-RUN**: deteksi tetap jalan dan perintah hanya ditampilkan.

Argumen lain lewat terminal:

```
python ambatron.py --source 1          # pakai kamera index 1 (webcam USB)
python ambatron.py --port COM9         # isi port manual
python ambatron.py --benchmark         # YOLOv8n vs YOLO11n
python ambatron.py --manual            # kontrol keyboard W A S D
python ambatron.py --mode avoid        # mode tambahan: avoid / follow / stop
```

## Hasil yang tersimpan (`results/`)

Setiap run menyimpan log per frame (`run_<waktu>_objek.csv`), ringkasan grafik, dan **uji coba otomatis per kejadian** (`..._uji_otomatis.csv`, `..._uji_per_pemicu.csv`). Uji otomatis mencatat pemicu (HP/tas/gelas/manusia/kamera tertutup), waktu reaksi perintah, dan apakah kamera melihat robot bergerak atau diam sesuai perintah.

## Pengaturan penting (bagian atas `ambatron.py`)

| Nama | Default | Arti |
|---|---|---|
| `OBJ_CONF` | 0.45 | Confidence minimal objek perintah dan manusia |
| `COVER_MEAN`, `COVER_STD` | 50, 18 | Ambang kecerahan dan variasi gambar untuk "kamera tertutup" |
| `CONFIRM_N` | 3 | Perintah gerak dijalankan setelah 3 frame berturut-turut; berhenti langsung |
| `IMGSZ` | 640 | Ukuran masukan model |
| `HEARTBEAT_S` | 0.30 | Perintah dikirim ulang tiap 0,3 s (watchdog ESP32 = 1 s) |
