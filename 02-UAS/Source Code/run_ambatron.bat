@echo off
setlocal
rem =====================================================================
rem  ROBOT AMBATRON - launcher (mode objek, YOLO11n + ESP32)
rem  Muhammad Abdul Aziz - NPM 23081010209
rem  Klik dua kali file ini. File harus satu folder dengan ambatron.py
rem =====================================================================
title Robot Ambatron
cd /d "%~dp0"
chcp 65001 >nul
set PYTHONUTF8=1
set PYTHONIOENCODING=utf-8

rem ---------- cari Python ----------
set "PY="
python --version >nul 2>&1 && set "PY=python"
if not defined PY (
    py -3 --version >nul 2>&1 && set "PY=py -3"
)
if not defined PY (
    echo [X] Python tidak ditemukan.
    echo     Install Python 3.11/3.12 dari python.org dan centang "Add python.exe to PATH".
    pause
    exit /b 1
)

if not exist "ambatron.py" (
    echo [X] ambatron.py tidak ada di folder ini: %CD%
    pause
    exit /b 1
)

rem ---------- cek library, install kalau belum ada ----------
%PY% -c "import ultralytics, cv2, serial, pandas, matplotlib" >nul 2>&1
if errorlevel 1 (
    echo Library belum lengkap, menginstal... ^(pertama kali bisa beberapa menit^)
    %PY% -m pip install ultralytics opencv-python pyserial pandas matplotlib
    if errorlevel 1 (
        echo [X] Instalasi gagal. Cek koneksi internet lalu coba lagi.
        pause
        exit /b 1
    )
)

rem ---------- argumen langsung, mis.: run_ambatron.bat --mode avoid --source 1 ----------
if not "%~1"=="" (
    %PY% ambatron.py %*
    pause
    exit /b
)

:menu
cls
echo ============================================================
echo                 ROBOT AMBATRON  ^|  YOLO11n + ESP32
echo           Muhammad Abdul Aziz  ^|  NPM 23081010209
echo ============================================================
echo.
echo   [1] JALANKAN ROBOT (mode objek)
echo         tutup kamera = maju   ^|  HP    = belok kanan
echo         tas          = kiri   ^|  gelas = mundur
echo         manusia / tidak ada objek = berhenti
echo   [2] Benchmark YOLOv8n vs YOLO11n
echo   [3] Kontrol manual (keyboard W A S D / panah)
echo   [4] Cek port ESP32
echo   [5] Buka folder hasil (results)
echo   [0] Keluar
echo.
echo   Di jendela kamera: q = keluar, spasi = jeda, s = screenshot
echo   Pastikan Serial Monitor Arduino IDE sudah DITUTUP.
echo.
choice /c 123450 /n /m "Pilih menu [0-5]: "
set "PILIH=%errorlevel%"

if "%PILIH%"=="1" %PY% ambatron.py --mode objek
if "%PILIH%"=="2" %PY% ambatron.py --benchmark
if "%PILIH%"=="3" %PY% ambatron.py --manual
if "%PILIH%"=="4" %PY% ambatron.py --check-port
if "%PILIH%"=="5" (
    if not exist results mkdir results
    start "" "results"
    goto menu
)
if "%PILIH%"=="6" exit /b 0

echo.
pause
goto menu
