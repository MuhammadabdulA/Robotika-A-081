#!/usr/bin/env python3
# =====================================================================
#  ROBOT AMBATRON - versi skrip dari robot_ambatron.ipynb
#  Muhammad Abdul Aziz - NPM 23081010209
#
#  Paling mudah: klik dua kali run_ambatron.bat
#  Atau lewat terminal:
#    python ambatron.py                  # mode objek (default):
#                                        #   tutup kamera=maju, HP=kanan, tas=kiri,
#                                        #   gelas=mundur, manusia=berhenti
#    python ambatron.py --mode avoid     # mode tambahan: menghindar / follow / stop
#    python ambatron.py --benchmark      # YOLOv8n vs YOLO11n
#    python ambatron.py --manual         # kontrol keyboard
#    python ambatron.py --check-port     # cek port ESP32
# =====================================================================
import argparse
import os
import sys
import time
import platform
from pathlib import Path

os.chdir(Path(__file__).resolve().parent)     # results/ & bobot model disimpan di folder skrip ini



# ---------------- KONFIGURASI (bisa ditimpa lewat argumen) ----------------
from pathlib import Path

# ---------- Model ----------
MODEL_NAME   = "yolo11n.pt"   # otomatis diunduh saat pertama dipakai. Alternatif: "yolo11s.pt", "yolov8n.pt", atau "best.pt" hasil training sendiri
IMGSZ        = 640            # turunkan ke 416/320 kalau FPS di laptop terlalu rendah
PRED_CONF    = 0.25           # ambang minimum agar bbox ditampilkan

# ---------- Mode perilaku robot ----------
MODE         = "objek"        # "objek" = objek jadi perintah (utama) | "avoid" | "follow" | "stop" (perilaku YOLOv8 lama)

# objek (mode utama): objek di depan kamera = perintah gerak
OBJ_CONF     = 0.45           # confidence minimal objek perintah & manusia
OBJECT_RULES = [              # (nama, kelas COCO, perintah)
    ("HP",    ["cell phone"],          "3"),   # belok kanan
    ("tas",   ["backpack", "handbag"], "2"),   # belok kiri
    ("gelas", ["cup", "wine glass"],   "4"),   # mundur
]
PERSON_CLASS = "person"       # manusia -> berhenti
COVER_MEAN   = 50             # kecerahan rata-rata (0-255) di bawah ini ...
COVER_STD    = 18             # ... dan variasi di bawah ini = kamera tertutup -> maju
CONFIRM_N    = 3              # perintah gerak dijalankan setelah muncul 3 frame berturut-turut

# avoid
CONF_TH          = 0.50       # confidence minimal agar objek dianggap rintangan
OBSTACLE_CLASSES = None       # None = semua kelas COCO; atau mis. ["person", "chair", "bottle", "potted plant"]
CORRIDOR         = (0.30, 0.70)  # lajur depan robot (rasio lebar frame)
NEAR_AREA        = 0.06       # bbox di lajur dengan area >= ini dianggap menghalangi -> belok
BACKUP_AREA      = 0.45       # area >= ini = terlalu dekat -> mundur

# follow
TARGET_CLASS     = "person"
FOLLOW_STOP_AREA = 0.30       # target sudah cukup dekat -> berhenti
FOLLOW_DEADBAND  = 0.12       # toleransi posisi tengah sebelum belok

# stop (baseline = logika robot YOLOv8 sebelumnya)
STOP_CONF        = 0.70

# ---------- Kontrol & serial ----------
HEARTBEAT_S  = 0.30           # perintah dikirim ulang tiap 0,3 s (watchdog firmware = 1 s)
SPEED        = "M"            # "L" | "M" | "H"
SERIAL_PORT  = "auto"         # "auto", atau isi manual mis. "COM11" kalau auto-detect gagal
BAUDRATE     = 115200

# ---------- Kamera & tampilan ----------
VIDEO_SOURCE = "auto"         # "auto" = cari webcam otomatis | 0, 1, ... | path video/gambar
FRAME_W, FRAME_H = 640, 480
MIRROR       = False          # True jika gambar webcam terbalik kiri-kanan
SHOW_WINDOW  = True
MAX_FRAMES   = None           # None = jalan terus sampai tekan 'q'

# ---------- Verifikasi gerak otomatis lewat kamera ----------
CALIB_S      = 2.0            # detik awal: robot diam, kamera mengukur noise gambar
MOTION_TH    = None           # None = ambang gerak dihitung otomatis saat kalibrasi; atau isi angka mis. 2.5
RESP_S       = 1.5            # robot dianggap BERHASIL jika gerak/diamnya sesuai perintah dalam <= 1,5 s

import os, platform
if platform.system() == "Linux" and not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
    SHOW_WINDOW = False       # tidak ada layar (server/SSH) -> jalan tanpa jendela

RESULTS_DIR  = Path("results")
RESULTS_DIR.mkdir(exist_ok=True)


# ---------------- AUTO-DETECT PORT & KONEKSI ROBOT ----------------
import time
import serial
from serial.tools import list_ports

KNOWN_USB_IDS = {
    (0x10C4, 0xEA60): "Silicon Labs CP210x",
    (0x1A86, 0x7523): "WCH CH340",
    (0x1A86, 0x55D4): "WCH CH9102",
    (0x1A86, 0x55D3): "WCH CH343",
    (0x0403, 0x6001): "FTDI FT232R",
    (0x0403, 0x6015): "FTDI FT231X",
    (0x303A, 0x1001): "Espressif USB-JTAG/Serial",
}
KNOWN_VIDS = {vid for vid, _ in KNOWN_USB_IDS}
KEYWORDS = ("cp210", "ch340", "ch910", "ch343", "usb-serial", "usb serial", "usb2.0-serial",
            "uart", "esp32", "silicon labs", "wch", "espressif")

def score_port(p):
    text = f"{p.description} {p.manufacturer or ''} {p.product or ''}".lower()
    if "bluetooth" in text:
        return -1
    score = 0
    if p.vid is not None:
        score += 1
        if p.vid in KNOWN_VIDS:
            score += 5
    if any(k in text for k in KEYWORDS):
        score += 3
    return score

def chip_name(p):
    return KNOWN_USB_IDS.get((p.vid, p.pid), "") if p.vid is not None else ""

def handshake(port, baud=115200, boot_wait=2.5, reply_wait=1.2):
    # Buka port, tunggu boot ESP32, kirim '?' dan cari balasan 'AMBATRON'.
    try:
        ser = serial.Serial(port, baud, timeout=0.1)
    except (serial.SerialException, OSError) as e:
        hint = " (port dipakai program lain? tutup Serial Monitor Arduino)" if "denied" in str(e).lower() or "busy" in str(e).lower() else ""
        return None, f"gagal dibuka{hint}: {e}"
    try:
        buf, t_end = "", time.time() + boot_wait
        while time.time() < t_end:                       # pesan "AMBATRON 1.0 siap" saat boot
            buf += ser.read(256).decode(errors="ignore")
            if "AMBATRON" in buf:
                return ser, "terdeteksi saat boot"
        for _ in range(2):                               # tanya identitas
            ser.reset_input_buffer()
            ser.write(b"?"); ser.flush()
            t_end = time.time() + reply_wait
            while time.time() < t_end:
                buf += ser.read(256).decode(errors="ignore")
                if "AMBATRON" in buf:
                    return ser, "handshake '?' OK"
        ser.close()
        return None, "tidak membalas AMBATRON"
    except (serial.SerialException, OSError) as e:
        ser.close()
        return None, f"error: {e}"

def find_robot(baud=115200, verbose=True):
    ports = sorted(list_ports.comports(), key=score_port, reverse=True)
    if verbose:
        print("Port serial yang terlihat:")
        if not ports:
            print("  (tidak ada)")
        for p in ports:
            vidpid = f"{p.vid:04X}:{p.pid:04X}" if p.vid is not None else "----:----"
            print(f"  {p.device:<14} skor={score_port(p):>2}  {vidpid}  {p.description}  {chip_name(p)}")
    candidates = [p for p in ports if score_port(p) >= 1]
    for p in candidates:
        if verbose:
            print(f"→ cek {p.device} ...", end=" ")
        ser, info = handshake(p.device, baud)
        if verbose:
            print(info)
        if ser:
            return ser, p.device, "AMBATRON"
    usb = [p for p in candidates if score_port(p) >= 4]
    if usb:
        dev = usb[0].device
        try:
            ser = serial.Serial(dev, baud, timeout=0.1)
            time.sleep(2.0)
            ser.reset_input_buffer()
            print(f"⚠ Tidak ada balasan AMBATRON; memakai {dev} (kemungkinan firmware lama).")
            return ser, dev, "fallback"
        except (serial.SerialException, OSError) as e:
            print(f"⚠ {dev} gagal dibuka: {e}")
    return None, None, "not found"


class RobotLink:
    # Koneksi serial ke robot. Jika ESP32 tidak ada -> DRY-RUN (perintah hanya dicetak).
    NAMES = {"0": "STOP", "1": "FORWARD", "2": "TURN LEFT", "3": "TURN RIGHT",
             "4": "BACKWARD", "5": "STOP+LEFT"}

    def __init__(self, port="auto", baud=115200, watchdog=True, speed="M", heartbeat=0.3):
        self.ser, self.port, self.how = None, None, "dry-run"
        self.heartbeat = heartbeat
        self.last_cmd, self.last_tx, self.tx_count = None, 0.0, 0
        self.feedback = []
        if port == "auto":
            self.ser, self.port, self.how = find_robot(baud)
        elif port:
            try:
                self.ser = serial.Serial(port, baud, timeout=0.1)
                time.sleep(2.0)
                self.port, self.how = port, "manual"
            except (serial.SerialException, OSError) as e:
                print(f"⚠ Gagal membuka {port}: {e}")
        if self.ser is None:
            print("⚠ ESP32 tidak ditemukan → mode DRY-RUN (perintah hanya ditampilkan).")
            self.how = "dry-run"
        else:
            print(f"✔ Terhubung ke {self.port} @ {baud} baud ({self.how}).")
            if watchdog:
                self._raw(b"W")
            if speed:
                self._raw(speed.encode())
            time.sleep(0.1)
            self.read_feedback(echo=True)

    @property
    def dry_run(self):
        return self.ser is None

    def _raw(self, data: bytes):
        if self.ser is None:
            return
        try:
            self.ser.write(data)
        except (serial.SerialException, OSError) as e:
            print(f"⚠ Koneksi serial terputus ({e}) → DRY-RUN.")
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser, self.how = None, "dry-run"

    def send(self, cmd: str) -> bool:
        # Kirim jika perintah berubah atau sudah waktunya heartbeat.
        now = time.time()
        if cmd != self.last_cmd or now - self.last_tx >= self.heartbeat:
            self._raw(cmd.encode())
            changed = cmd != self.last_cmd
            if self.dry_run and changed:
                print(f"[DRY-RUN] kirim '{cmd}' ({self.NAMES.get(cmd, cmd)})")
            self.last_cmd, self.last_tx = cmd, now
            self.tx_count += 1
            return True
        return False

    def read_feedback(self, echo=False):
        lines = []
        if self.ser is not None:
            try:
                while self.ser.in_waiting:
                    line = self.ser.readline().decode(errors="ignore").strip()
                    if line:
                        lines.append(line)
            except (serial.SerialException, OSError):
                pass
        self.feedback.extend(lines)
        if echo:
            for l in lines:
                print("  ESP32:", l)
        return lines

    def stop(self):
        self._raw(b"0")
        self.last_cmd, self.last_tx = "0", time.time()

    def close(self):
        if self.ser is not None:
            self.stop()
            self._raw(b"w")
            time.sleep(0.05)
            try:
                self.ser.close()
            except Exception:
                pass
        self.ser = None
        print("Koneksi robot ditutup.")

# ---------------- LOGIKA KEPUTUSAN ----------------
from collections import Counter
from dataclasses import dataclass

@dataclass
class Det:
    name: str
    conf: float
    x1: float; y1: float; x2: float; y2: float     # piksel
    W: int; H: int                                  # ukuran frame

    @property
    def cx(self):   return (self.x1 + self.x2) / 2 / self.W        # pusat-x (0..1)
    @property
    def area(self): return (self.x2 - self.x1) * (self.y2 - self.y1) / (self.W * self.H)
    def in_corridor(self, corridor):
        lo, hi = corridor
        return self.x2 / self.W > lo and self.x1 / self.W < hi


RULE_OF_CLASS = {c: (label, cmd) for label, classes, cmd in OBJECT_RULES for c in classes}
TARGET_CLASSES = set(RULE_OF_CLASS) | {PERSON_CLASS}


def decide(dets, mode="objek", covered=False):
    # return (perintah, alasan, objek_fokus)
    if mode == "objek":
        if covered:
            return "1", "kamera tertutup", None
        signs = [d for d in dets if d.name in RULE_OF_CLASS and d.conf >= OBJ_CONF]
        if signs:
            s = max(signs, key=lambda d: d.area)
            label, cmd = RULE_OF_CLASS[s.name]
            return cmd, f"{label} ({s.name} {s.conf:.2f})", s
        people = [d for d in dets if d.name == PERSON_CLASS and d.conf >= OBJ_CONF]
        if people:
            p = max(people, key=lambda d: d.area)
            return "0", f"manusia ({p.conf:.2f})", p
        return "0", "tidak ada objek", None

    if mode == "stop":
        hits = [d for d in dets if d.conf > STOP_CONF]
        if hits:
            top = max(hits, key=lambda d: d.conf)
            return "0", f"objek {top.name} conf {top.conf:.2f} > {STOP_CONF}", top
        return "1", "tidak ada objek yakin", None

    if mode == "follow":
        targets = [d for d in dets if d.name == TARGET_CLASS and d.conf >= CONF_TH]
        if not targets:
            return "0", f"{TARGET_CLASS} tidak terlihat", None
        t = max(targets, key=lambda d: d.area)
        if t.area >= FOLLOW_STOP_AREA:
            return "0", f"{TARGET_CLASS} sudah dekat ({t.area:.2f})", t
        if t.cx < 0.5 - FOLLOW_DEADBAND:
            return "2", f"{TARGET_CLASS} di kiri ({t.cx:.2f})", t
        if t.cx > 0.5 + FOLLOW_DEADBAND:
            return "3", f"{TARGET_CLASS} di kanan ({t.cx:.2f})", t
        return "1", f"{TARGET_CLASS} di depan, mendekat", t

    # mode == "avoid"
    obs = [d for d in dets if d.conf >= CONF_TH and
           (OBSTACLE_CLASSES is None or d.name in OBSTACLE_CLASSES)]
    blocking = [d for d in obs if d.in_corridor(CORRIDOR) and d.area >= NEAR_AREA]
    if not blocking:
        return "1", "jalur depan bebas", None
    near = max(blocking, key=lambda d: d.area)
    if near.area >= BACKUP_AREA:
        return "4", f"{near.name} terlalu dekat ({near.area:.2f})", near
    left_occ  = sum(d.area for d in obs if d.cx < 0.5)
    right_occ = sum(d.area for d in obs if d.cx >= 0.5)
    if abs(left_occ - right_occ) < 1e-6:
        go_right = near.cx < 0.5
    else:
        go_right = left_occ > right_occ
    if go_right:
        return "3", f"{near.name} menghalangi, kanan lebih lega", near
    return "2", f"{near.name} menghalangi, kiri lebih lega", near


def rule_label(reason):
    # Pemicu ringkas dari teks alasan (untuk log & evaluasi).
    for key in ("kamera tertutup", "HP", "tas", "gelas", "manusia", "tidak ada objek", "jeda"):
        if reason.startswith(key):
            return key
    return reason.split(" ")[0]


class CommandSmoother:
    # Berhenti langsung; perintah gerak baru dipakai setelah muncul n frame berturut-turut.
    def __init__(self, n=3, urgent=("0",)):
        self.n, self.urgent = n, set(urgent)
        self.current, self.cand, self.count = "0", None, 0
    def update(self, cmd):
        if cmd == self.current:
            self.cand, self.count = None, 0
        elif cmd in self.urgent:
            self.current, self.cand, self.count = cmd, None, 0
        else:
            self.count = self.count + 1 if cmd == self.cand else 1
            self.cand = cmd
            if self.count >= self.n:
                self.current, self.cand, self.count = cmd, None, 0
        return self.current


# ---------- self-test logika (tanpa kamera & robot) ----------
def _d(name, x1, y1, x2, y2, conf=0.9, W=640, H=480):
    return Det(name, conf, x1, y1, x2, y2, W, H)

_tests = [
    # mode objek
    ("objek",  [], False,                                              "0"),   # tidak ada objek
    ("objek",  [], True,                                               "1"),   # kamera tertutup
    ("objek",  [_d("person", 100, 0, 560, 480)], False,                "0"),   # manusia
    ("objek",  [_d("cell phone", 250, 150, 400, 400)], False,          "3"),   # HP -> kanan
    ("objek",  [_d("backpack", 150, 100, 500, 470)], False,            "2"),   # tas -> kiri
    ("objek",  [_d("handbag", 150, 100, 500, 470)], False,             "2"),
    ("objek",  [_d("cup", 260, 160, 400, 380)], False,                 "4"),   # gelas -> mundur
    ("objek",  [_d("person", 0, 0, 640, 480), _d("cup", 260, 160, 400, 380)], False, "4"),  # gelas disodorkan
    ("objek",  [_d("cell phone", 300, 200, 340, 260), _d("backpack", 100, 50, 600, 470)], False, "2"),  # terbesar
    ("objek",  [_d("cell phone", 250, 150, 400, 400, conf=0.30)], False, "0"),  # conf rendah
    ("objek",  [_d("chair", 100, 100, 500, 400)], False,               "0"),   # objek lain diabaikan
    # mode tambahan
    ("avoid",  [], False,                                              "1"),
    ("avoid",  [_d("chair", 200, 150, 380, 400)], False,               "3"),
    ("avoid",  [_d("person", 100, 0, 560, 480)], False,                "4"),
    ("follow", [_d("person", 20, 100, 140, 400)], False,               "2"),
    ("stop",   [_d("cup", 0, 0, 10, 10, conf=0.8)], False,             "0"),
    ("stop",   [_d("cup", 0, 0, 10, 10, conf=0.6)], False,             "1"),
]
for mode, dets, cov, want in _tests:
    got, why, _ = decide(dets, mode, cov)
    assert got == want, (mode, dets, cov, got, want, why)
sm = CommandSmoother(3)
assert [sm.update(c) for c in ["1", "3", "3", "3", "1", "0"]] == ["0", "0", "0", "3", "3", "0"]
sm = CommandSmoother(3)
assert [sm.update(c) for c in ["4", "4", "3", "4", "4", "4"]] == ["0", "0", "0", "0", "0", "4"]
print(f"Self-test logika: {len(_tests)} skenario + 2 uji debounce lulus ✔")

# ---------------- VERIFIKASI GERAK LEWAT KAMERA ----------------
import numpy as np
import cv2
import pandas as pd

def to_small(frame):
    g = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    g = cv2.resize(g, (160, 120), interpolation=cv2.INTER_AREA)
    return cv2.GaussianBlur(g, (5, 5), 0)


def motion_score(prev_small, small, dets=()):
    # Selisih rata-rata gambar latar (di luar bbox objek), skala 0-255.
    diff = cv2.absdiff(prev_small, small)
    if dets:
        mask = np.ones(diff.shape, bool)
        for d in dets:
            sx, sy = 160 / d.W, 120 / d.H
            mask[int(d.y1 * sy):int(np.ceil(d.y2 * sy)), int(d.x1 * sx):int(np.ceil(d.x2 * sx))] = False
        if mask.mean() >= 0.15:                 # sisa latar cukup luas
            return float(diff[mask].mean())
    return float(diff.mean())


def frame_stats(small):
    # Kecerahan rata-rata & simpangan baku gambar kecil (0-255).
    return float(small.mean()), float(small.std())


def is_covered(small, mean_th=50, std_th=18):
    m, sd = frame_stats(small)
    return (m < mean_th and sd < std_th), m, sd


def calibrate_motion(cap, robot, seconds=2.0):
    # Robot diam beberapa detik, ukur noise kamera -> ambang gerak.
    robot.stop()
    scores, prev = [], None
    t_skip = time.time() + 0.4                  # buang frame awal (auto-exposure)
    t_end = time.time() + seconds
    while time.time() < t_end:
        ok, f = cap.read()
        if not ok:
            break
        s = to_small(f)
        if prev is not None and time.time() > t_skip:
            scores.append(motion_score(prev, s))
        prev = s
        robot.send("0")
        time.sleep(0.04)
    noise = float(np.percentile(scores, 90)) if scores else 0.3
    return float(np.clip(3.0 * noise, 1.0, 6.0)), noise


def evaluate_trials(log, resp_s=1.5, min_frames=3):
    # Uji coba otomatis: satu kejadian = rangkaian >= min_frames frame dengan perintah (cmd_raw) yang sama.
    d = log[log["paused"] == 0].reset_index(drop=True)
    if "motion" not in d or len(d) < 5:
        return pd.DataFrame(), pd.DataFrame(), {}
    th = float(d["motion_th"].iloc[0])
    moving = (d["motion"].rolling(3, center=True, min_periods=1).median() > th).to_numpy()
    raw = d["cmd_raw"].astype(str).to_numpy()
    cmd = d["cmd"].astype(str).to_numpy()
    t = d["t"].to_numpy()
    rule = (d["rule"].astype(str).to_numpy() if "rule" in d
            else d["reason"].astype(str).map(rule_label).to_numpy())
    covered = d["covered"].to_numpy().astype(bool) if "covered" in d else np.zeros(len(d), bool)
    n, i, rows = len(d), 0, []
    while i < n:
        j = i
        while j < n and raw[j] == raw[i]:
            j += 1
        if j - i >= min_frames:
            seg = d.iloc[i:j]
            want = raw[i]
            k_sent = next((k for k in range(i, j) if cmd[k] == want), None)
            reaksi_ms = (float(d.at[i, "infer_ms"]) + (t[k_sent] - t[i]) * 1000) if k_sent is not None else None
            should_move = want in {"1", "2", "3", "4"}
            if covered[i:j].mean() > 0.5:
                fisik, fisik_s = "–", None                 # kamera tertutup: gerak tak terukur
            else:
                k = next((k for k in range(i, j) if moving[k] == should_move), None)
                fisik_s = round(t[k] - t[i], 2) if k is not None else None
                fisik = "Ya" if fisik_s is not None and fisik_s <= resp_s else "Tidak"
            pem = pd.Series(rule[i:j]).mode()[0]
            rows.append({
                "no": len(rows) + 1, "t_mulai_s": round(t[i], 2), "durasi_s": round(t[j - 1] - t[i], 2),
                "pemicu": pem, "conf_max": round(float(seg["focus_conf"].max()), 2) if seg["focus_conf"].notna().any() else None,
                "perintah": RobotLink.NAMES.get(want, want),
                "terkirim": "Ya" if k_sent is not None else "Tidak",
                "reaksi_ms": round(reaksi_ms, 1) if reaksi_ms is not None else None,
                "harus": "gerak" if should_move else "diam",
                "fisik_sesuai": fisik, "waktu_respon_fisik_s": fisik_s,
            })
        i = j
    trials = pd.DataFrame(rows)
    if trials.empty:
        return trials, pd.DataFrame(), {"kejadian": 0}
    per = []
    for pem, g in trials.groupby("pemicu", sort=False):
        ukur = g[g["fisik_sesuai"] != "–"]
        per.append({
            "pemicu": pem, "perintah": g["perintah"].iloc[0], "kejadian": len(g),
            "perintah_terkirim": f"{(g['terkirim'] == 'Ya').sum()}/{len(g)}",
            "reaksi_ms_rata2": round(g["reaksi_ms"].dropna().mean(), 1) if g["reaksi_ms"].notna().any() else None,
            "fisik_sesuai": f"{(ukur['fisik_sesuai'] == 'Ya').sum()}/{len(ukur)}" if len(ukur) else "–",
            "respon_fisik_s_rata2": round(ukur.loc[ukur["fisik_sesuai"] == "Ya", "waktu_respon_fisik_s"].mean(), 2)
                                    if (ukur["fisik_sesuai"] == "Ya").any() else None,
        })
    per = pd.DataFrame(per)
    ukur = trials[trials["fisik_sesuai"] != "–"]
    summary = {
        "kejadian": len(trials),
        "perintah_terkirim_%": round((trials["terkirim"] == "Ya").mean() * 100, 1),
        "reaksi_ms_rata2": round(trials["reaksi_ms"].dropna().mean(), 1) if trials["reaksi_ms"].notna().any() else None,
        "fisik_sesuai": f"{(ukur['fisik_sesuai'] == 'Ya').sum()}/{len(ukur)}" if len(ukur) else "–",
        "fisik_sesuai_%": round((ukur["fisik_sesuai"] == "Ya").mean() * 100, 1) if len(ukur) else None,
        "ambang_gerak": round(th, 2),
    }
    return trials, per, summary


def plot_motion_timeline(log, trials, out_path, plt):
    fig, ax = plt.subplots(figsize=(12, 3.4))
    th = float(log["motion_th"].iloc[0])
    first = True
    for _, r in trials.iterrows():
        if r["harus"] == "gerak":
            ax.axvspan(r["t_mulai_s"], r["t_mulai_s"] + max(r["durasi_s"], 0.05), color="#f47230", alpha=0.15, lw=0,
                       label="perintah gerak aktif" if first else None)
            first = False
    ax.plot(log["t"], log["motion"], color="#257de0", lw=2, label="gerak gambar latar")
    ax.axhline(th, color="#666666", lw=1, ls="--", label=f"ambang gerak ({th:.2f})")
    ax.set(title="Gerak robot terukur kamera", xlabel="waktu (s)", ylabel="selisih piksel (0-255)")
    ax.legend(loc="upper left", frameon=False)
    fig.tight_layout()
    fig.savefig(out_path, dpi=150)
    return fig

print("Fungsi verifikasi gerak siap ✔")

# =====================================================================
#  Bagian di bawah ini khusus versi skrip (.py)
# =====================================================================
import numpy as np
import cv2
import pandas as pd

CLASS_NAMES = {}

COLORS = {"focus": (0, 0, 255), "obstacle": (0, 140, 255), "other": (180, 180, 180)}
CMD_COLOR = {"0": (0, 0, 255), "1": (0, 200, 0), "2": (255, 160, 0), "3": (255, 160, 0),
             "4": (0, 140, 255), "5": (255, 160, 0)}


def load_model(name):
    from ultralytics import YOLO
    m = YOLO(name)
    print(f"Model {name}: {len(m.names)} kelas, device = {m.device}")
    return m


class StaticImageSource:
    # Membaca satu gambar berulang-ulang, seolah video (untuk uji tanpa webcam).
    def __init__(self, path):
        self.img = cv2.imread(str(path))
        if self.img is None:
            raise FileNotFoundError(path)
    def isOpened(self): return True
    def read(self):     return True, self.img.copy()
    def release(self):  pass


def _open_cam(index):
    backend = cv2.CAP_DSHOW if platform.system() == "Windows" else cv2.CAP_ANY
    cap = cv2.VideoCapture(index, backend)
    if not cap.isOpened():
        return None
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, FRAME_W)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, FRAME_H)
    ok, _ = cap.read()
    if not ok:
        cap.release()
        return None
    return cap


def open_source(src):
    if src == "auto":
        for i in range(5):
            cap = _open_cam(i)
            if cap is not None:
                print(f"✔ Kamera ditemukan di index {i}")
                return cap, f"camera:{i}"
        raise RuntimeError("Tidak ada kamera yang bisa dibuka. Cek kabel webcam atau pakai --source.")
    if isinstance(src, int) or str(src).isdigit():
        cap = _open_cam(int(src))
        if cap is None:
            raise RuntimeError(f"Kamera index {src} tidak bisa dibuka.")
        return cap, f"camera:{src}"
    if Path(src).suffix.lower() in {".jpg", ".jpeg", ".png", ".bmp"}:
        return StaticImageSource(src), f"image:{Path(src).name}"
    cap = cv2.VideoCapture(str(src))
    if not cap.isOpened():
        raise RuntimeError(f"Video {src} tidak bisa dibuka.")
    return cap, f"video:{Path(src).name}"


def to_dets(result, W, H):
    out = []
    b = result.boxes
    if b is None or len(b) == 0:
        return out
    xyxy, confs, clss = b.xyxy.cpu().numpy(), b.conf.cpu().numpy(), b.cls.cpu().numpy().astype(int)
    for (x1, y1, x2, y2), c, k in zip(xyxy, confs, clss):
        out.append(Det(CLASS_NAMES[k], float(c), float(x1), float(y1), float(x2), float(y2), W, H))
    return out


def draw_hud(img, dets, focus, cmd, reason, fps, infer_ms, paused, robot, moving=None):
    H, W = img.shape[:2]
    if MODE == "avoid":
        for r in CORRIDOR:
            x = int(r * W)
            cv2.line(img, (x, 0), (x, H), (90, 90, 90), 1, cv2.LINE_AA)
    for d in dets:
        if d is focus:
            col = COLORS["focus"]
        elif (d.name in TARGET_CLASSES and d.conf >= OBJ_CONF) if MODE == "objek" else \
                (d.conf >= CONF_TH and (OBSTACLE_CLASSES is None or d.name in OBSTACLE_CLASSES)):
            col = COLORS["obstacle"]
        else:
            col = COLORS["other"]
        p1, p2 = (int(d.x1), int(d.y1)), (int(d.x2), int(d.y2))
        cv2.rectangle(img, p1, p2, col, 3 if d is focus else 2)
        cv2.putText(img, f"{d.name} {d.conf:.2f}", (p1[0], max(18, p1[1] - 8)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, col, 2, cv2.LINE_AA)
    cv2.rectangle(img, (0, 0), (W, 62), (25, 25, 25), -1)
    link = "DRY-RUN" if robot.dry_run else robot.port
    cv2.putText(img, f"AMBATRON | {MODEL_NAME} | {MODE} | {link} | {fps:4.1f} FPS | {infer_ms:4.0f} ms",
                (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (240, 240, 240), 1, cv2.LINE_AA)
    if moving is not None:
        tag, col = ("KAMERA: GERAK", (0, 200, 0)) if moving else ("KAMERA: DIAM", (0, 0, 255))
        (tw, _), _ = cv2.getTextSize(tag, cv2.FONT_HERSHEY_SIMPLEX, 0.55, 2)
        cv2.putText(img, tag, (W - tw - 8, 50), cv2.FONT_HERSHEY_SIMPLEX, 0.55, col, 2, cv2.LINE_AA)
    txt = "PAUSED (spasi untuk lanjut)" if paused else f"[{cmd}] {RobotLink.NAMES[cmd]} - {reason}"
    cv2.putText(img, txt, (8, 50), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                (0, 255, 255) if paused else CMD_COLOR[cmd], 2, cv2.LINE_AA)
    return img


# ---------------------------------------------------------------------
def run_robot():
    global CLASS_NAMES
    robot = RobotLink(SERIAL_PORT, BAUDRATE, watchdog=True, speed=SPEED, heartbeat=HEARTBEAT_S)
    cap, show, rows, annotated = None, SHOW_WINDOW, [], None
    run_name = time.strftime("run_%Y%m%d_%H%M%S") + f"_{MODE}"
    log_path = RESULTS_DIR / f"{run_name}.csv"
    try:
        model = load_model(MODEL_NAME)
        CLASS_NAMES = model.names
        cap, source_name = open_source(VIDEO_SOURCE)
        model.predict(np.zeros((FRAME_H, FRAME_W, 3), np.uint8), imgsz=IMGSZ, verbose=False)
        print(f"\n▶ Mode {MODE.upper()} berjalan. Di jendela kamera: q = keluar, spasi = jeda, s = screenshot")
        if not show:
            print("  (tanpa jendela: tekan Ctrl+C untuk berhenti)")

        if MOTION_TH is None:
            print(f"Kalibrasi kamera {CALIB_S:.0f} detik (robot diam, jangan disentuh)...")
            motion_th, cam_noise = calibrate_motion(cap, robot, CALIB_S)
            print(f"  noise kamera = {cam_noise:.2f} → ambang gerak = {motion_th:.2f}")
        else:
            motion_th = float(MOTION_TH)
        prev_small = None

        smoother = CommandSmoother(CONFIRM_N, urgent=("0", "4") if MODE == "avoid" else ("0",))
        paused, fps, frame_i = False, 0.0, 0
        t_start = t_prev = time.perf_counter()
        while True:
            ok, frame = cap.read()
            if not ok:
                print("Sumber video habis / kamera terputus.")
                break
            if MIRROR:
                frame = cv2.flip(frame, 1)
            H, W = frame.shape[:2]

            t0 = time.perf_counter()
            res = model.predict(frame, imgsz=IMGSZ, conf=PRED_CONF, verbose=False)[0]
            infer_ms = (time.perf_counter() - t0) * 1000
            dets = to_dets(res, W, H)

            small = to_small(frame)
            covered, bright, contrast = is_covered(small, COVER_MEAN, COVER_STD)
            motion = motion_score(prev_small, small, dets) if prev_small is not None else 0.0
            prev_small = small
            is_moving = motion > motion_th

            if paused:
                raw, reason, focus, cmd = "0", "jeda", None, "0"
            else:
                raw, reason, focus = decide(dets, MODE, covered)
                cmd = smoother.update(raw)
            prev = robot.last_cmd
            sent = robot.send(cmd)
            if not robot.dry_run and cmd != prev:
                print(f"  → {cmd} {RobotLink.NAMES[cmd]:<10} | {reason}")
            robot.read_feedback()

            now = time.perf_counter()
            inst = 1.0 / max(now - t_prev, 1e-6)
            fps = inst if frame_i == 0 else 0.9 * fps + 0.1 * inst
            t_prev = now

            rows.append({
                "t": round(now - t_start, 4), "frame": frame_i, "fps": round(inst, 2),
                "infer_ms": round(infer_ms, 2), "n_det": len(dets),
                "classes": ";".join(d.name for d in dets),
                "max_conf": round(max((d.conf for d in dets), default=0.0), 3),
                "cmd_raw": raw, "cmd": cmd, "sent": int(sent), "reason": reason,
                "focus": focus.name if focus else "", "focus_conf": round(focus.conf, 3) if focus else None,
                "focus_area": round(focus.area, 4) if focus else None,
                "focus_cx": round(focus.cx, 4) if focus else None, "paused": int(paused),
                "motion": round(motion, 3), "motion_th": round(motion_th, 3), "moving": int(is_moving),
                "covered": int(covered), "bright": round(bright, 1), "contrast": round(contrast, 1),
                "rule": rule_label(reason),
            })

            annotated = draw_hud(frame, dets, focus, cmd, reason, fps, infer_ms, paused, robot, is_moving)
            if show:
                try:
                    cv2.imshow("Ambatron", annotated)
                    key = cv2.waitKey(1) & 0xFF
                except cv2.error:
                    print("⚠ Jendela tidak bisa ditampilkan → lanjut tanpa jendela (Ctrl+C untuk berhenti).")
                    show, key = False, 255
                if key == ord("q"):
                    break
                if key == ord(" "):
                    paused = not paused
                    robot.stop()
                    print("  ⏸ jeda" if paused else "  ▶ lanjut")
                if key == ord("s"):
                    snap = RESULTS_DIR / f"{run_name}_snap{frame_i:05d}.jpg"
                    cv2.imwrite(str(snap), annotated)
                    print("  Screenshot:", snap)
            frame_i += 1
            if MAX_FRAMES and frame_i >= MAX_FRAMES:
                break
    except KeyboardInterrupt:
        print("Dihentikan (Ctrl+C).")
    finally:
        robot.close()
        if cap is not None:
            cap.release()
        if show:
            cv2.destroyAllWindows()
            for _ in range(5):
                cv2.waitKey(1)
        if rows:
            pd.DataFrame(rows).to_csv(log_path, index=False)
            if annotated is not None:
                cv2.imwrite(str(RESULTS_DIR / f"{run_name}_last.jpg"), annotated)
            print(f"\nSelesai: {len(rows)} frame, log → {log_path}")
    if rows:
        analyze(log_path)


# ---------------------------------------------------------------------
def _plot_style():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"axes.spines.top": False, "axes.spines.right": False,
                         "axes.edgecolor": "#666666", "axes.labelcolor": "#666666",
                         "xtick.color": "#666666", "ytick.color": "#666666",
                         "axes.titlecolor": "#191919", "axes.grid": True, "grid.color": "#e6e6e6",
                         "grid.linewidth": 0.8, "axes.axisbelow": True, "font.size": 10})
    return plt

BLUE, ORANGE, INK = "#257de0", "#f47230", "#191919"


def analyze(log_path):
    log = pd.read_csv(log_path, dtype={"cmd": str, "cmd_raw": str})
    data = log[log["paused"] == 0]
    if len(data) < 2:
        print("Data terlalu sedikit untuk dianalisis.")
        return
    cmd_pct = (data["cmd"].map(RobotLink.NAMES).value_counts(normalize=True) * 100).round(1)
    classes = Counter(c for s in data["classes"].fillna("") for c in str(s).split(";") if c)
    summary = pd.Series({
        "frames": len(data),
        "durasi_s": round(data["t"].iloc[-1] - data["t"].iloc[0], 1),
        "fps_mean": round(data["fps"].iloc[1:].mean(), 2),
        "infer_ms_mean": round(data["infer_ms"].mean(), 1),
        "infer_ms_p95": round(data["infer_ms"].quantile(0.95), 1),
        "det_per_frame": round(data["n_det"].mean(), 2),
        "frame_dengan_deteksi_%": round((data["n_det"] > 0).mean() * 100, 1),
        "perintah_terkirim": int(data["sent"].sum()),
        "pergantian_perintah": int((data["cmd"] != data["cmd"].shift()).sum() - 1),
    }, dtype=object)
    print("\n===== RINGKASAN RUN =====")
    print(summary.to_string())
    print("\n% frame per perintah:")
    print(cmd_pct.to_string())
    if classes:
        print("\nKelas terdeteksi (top 10):")
        print(pd.Series(classes).sort_values(ascending=False).head(10).to_string())

    plt = _plot_style()
    fig, ax = plt.subplots(1, 3, figsize=(14, 3.6))
    ax[0].plot(log["t"], log["infer_ms"], color=BLUE, lw=2)
    ax[0].set(title="Latensi inferensi per frame", xlabel="waktu (s)", ylabel="ms")
    ax[1].hist(log["infer_ms"], bins=30, color=BLUE, edgecolor="white", linewidth=2)
    ax[1].set(title="Distribusi latensi inferensi", xlabel="ms", ylabel="jumlah frame")
    cmd_pct.sort_values().plot.barh(ax=ax[2], color=BLUE, edgecolor="white", linewidth=2)
    ax[2].set(title="Proporsi perintah gerak", xlabel="% frame", ylabel="")
    fig.suptitle(f"{Path(log_path).stem}  ({MODEL_NAME}, mode {MODE})", color="#666666", fontsize=10)
    fig.tight_layout()
    out = RESULTS_DIR / f"{Path(log_path).stem}_analisis.png"
    fig.savefig(out, dpi=150)
    plt.close(fig)
    print("\nGrafik disimpan:", out)

    # ---------- uji coba otomatis lewat kamera ----------
    if "motion" in log:
        trials, per, tsum = evaluate_trials(log, RESP_S)
        print("\n===== UJI COBA OTOMATIS (verifikasi kamera) =====")
        print(pd.Series(tsum, dtype=object).to_string())
        if not trials.empty:
            with pd.option_context("display.width", 200, "display.max_columns", 20):
                print("\nPer pemicu:\n" + per.to_string(index=False))
                print("\nPer kejadian:\n" + trials.to_string(index=False))
            trials.to_csv(RESULTS_DIR / f"{Path(log_path).stem}_uji_otomatis.csv", index=False)
            per.to_csv(RESULTS_DIR / f"{Path(log_path).stem}_uji_per_pemicu.csv", index=False)
        fig = plot_motion_timeline(log, trials, RESULTS_DIR / f"{Path(log_path).stem}_gerak.png", plt)
        plt.close(fig)
        print(f"\nTabel uji : {Path(log_path).stem}_uji_otomatis.csv")
        print(f"Grafik gerak: {Path(log_path).stem}_gerak.png")


# ---------------------------------------------------------------------
def benchmark(models=("yolov8n.pt", "yolo11n.pt"), n_frames=60):
    from ultralytics import YOLO
    cap, _ = open_source(VIDEO_SOURCE)
    frames = []
    try:
        for _ in range(n_frames):
            ok, f = cap.read()
            if not ok:
                break
            frames.append(cv2.flip(f, 1) if MIRROR else f)
    finally:
        cap.release()
    if not frames:
        print("Tidak ada frame untuk benchmark.")
        return
    print(f"{len(frames)} frame diambil, mulai benchmark...")
    bench = []
    for m in models:
        bm = YOLO(m)
        bm.predict(frames[0], imgsz=IMGSZ, verbose=False)
        lat, ndet, confs = [], [], []
        for f in frames:
            t0 = time.perf_counter()
            r = bm.predict(f, imgsz=IMGSZ, conf=PRED_CONF, verbose=False)[0]
            lat.append((time.perf_counter() - t0) * 1000)
            ndet.append(len(r.boxes))
            confs.extend(r.boxes.conf.cpu().numpy().tolist())
        bench.append({"model": m, "params_M": round(sum(p.numel() for p in bm.model.parameters()) / 1e6, 2),
                      "latency_ms_mean": round(float(np.mean(lat)), 1),
                      "latency_ms_p95": round(float(np.percentile(lat, 95)), 1),
                      "fps_infer": round(1000 / float(np.mean(lat)), 1),
                      "det_per_frame": round(float(np.mean(ndet)), 2),
                      "conf_mean": round(float(np.mean(confs)), 3) if confs else 0.0})
        print(f"  {m} selesai")
    df = pd.DataFrame(bench)
    df.to_csv(RESULTS_DIR / "benchmark.csv", index=False)
    print("\n===== BENCHMARK =====")
    print(df.to_string(index=False))

    plt = _plot_style()
    fig, ax = plt.subplots(1, 3, figsize=(12, 3.2))
    for a, col, title in zip(ax, ["latency_ms_mean", "fps_infer", "conf_mean"],
                             ["Latensi rata-rata (ms)", "FPS inferensi", "Confidence rata-rata"]):
        bars = a.bar(df["model"].str.replace(".pt", ""), df[col],
                     color=[ORANGE, BLUE, "#00b894"][:len(df)], edgecolor="white", linewidth=2, width=0.6)
        a.bar_label(bars, fmt="%.2f" if col == "conf_mean" else "%.1f", color=INK, padding=2)
        a.set_title(title)
        a.grid(axis="x", visible=False)
    fig.tight_layout()
    fig.savefig(RESULTS_DIR / "benchmark.png", dpi=150)
    plt.close(fig)
    print("\nHasil disimpan: results/benchmark.csv dan results/benchmark.png")


# ---------------------------------------------------------------------
def manual_control():
    robot = RobotLink(SERIAL_PORT, BAUDRATE, watchdog=False, speed=SPEED)
    keymap = {"w": "1", "a": "2", "d": "3", "s": "4", "x": "0", " ": "0",
              "1": "1", "2": "2", "3": "3", "4": "4", "5": "5", "0": "0"}
    arrows = {"H": "1", "K": "2", "M": "3", "P": "4"}      # panah atas/kiri/kanan/bawah (Windows)
    print("\nKONTROL MANUAL")
    print("  W / ↑ maju   A / ← kiri   D / → kanan   S / ↓ mundur")
    print("  X / spasi stop   5 stop lalu kiri   L/M/H kecepatan   Q keluar\n")
    try:
        import msvcrt
    except ImportError:
        msvcrt = None
    try:
        while True:
            if msvcrt:                                       # Windows: langsung tanpa Enter
                ch = msvcrt.getwch()
                if ch in ("\x00", "\xe0"):
                    cmd = arrows.get(msvcrt.getwch())
                    ch = ""
                else:
                    cmd = None
            else:
                ch = input("perintah: ").strip()[:1]
                cmd = None
            low = ch.lower()
            if low == "q":
                break
            if ch.upper() in ("L", "M", "H") and ch:
                robot._raw(ch.upper().encode())
                print(f"  kecepatan {ch.upper()}")
                continue
            cmd = cmd or keymap.get(low)
            if cmd:
                robot._raw(cmd.encode())
                robot.last_cmd = cmd
                print(f"  kirim {cmd} ({RobotLink.NAMES[cmd]})")
                time.sleep(0.03)
                robot.read_feedback(echo=True)
    except KeyboardInterrupt:
        pass
    finally:
        robot.close()


# ---------------------------------------------------------------------
def main():
    global MODE, MODEL_NAME, VIDEO_SOURCE, SERIAL_PORT, IMGSZ, CONF_TH, SPEED, MIRROR, SHOW_WINDOW, MAX_FRAMES
    ap = argparse.ArgumentParser(description="Robot Ambatron (YOLO11n + ESP32)")
    ap.add_argument("--mode", choices=["objek", "avoid", "follow", "stop"], default=MODE)
    ap.add_argument("--model", default=MODEL_NAME, help="mis. yolo11n.pt, yolov8n.pt, best.pt")
    ap.add_argument("--source", default=VIDEO_SOURCE, help="auto | index kamera (0,1,..) | path video/gambar")
    ap.add_argument("--port", default=SERIAL_PORT, help="auto | COM9 | /dev/ttyUSB0")
    ap.add_argument("--imgsz", type=int, default=IMGSZ)
    ap.add_argument("--conf", type=float, default=CONF_TH)
    ap.add_argument("--speed", choices=["L", "M", "H"], default=SPEED)
    ap.add_argument("--mirror", action="store_true")
    ap.add_argument("--no-window", action="store_true")
    ap.add_argument("--max-frames", type=int, default=None)
    g = ap.add_mutually_exclusive_group()
    g.add_argument("--benchmark", action="store_true", help="bandingkan yolov8n vs yolo11n")
    g.add_argument("--manual", action="store_true", help="kontrol robot dengan keyboard")
    g.add_argument("--check-port", action="store_true", help="hanya cek/deteksi port ESP32")
    a = ap.parse_args()

    MODE, MODEL_NAME, IMGSZ, CONF_TH, SPEED = a.mode, a.model, a.imgsz, a.conf, a.speed
    VIDEO_SOURCE = int(a.source) if str(a.source).isdigit() else a.source
    SERIAL_PORT = a.port
    MIRROR = MIRROR or a.mirror
    SHOW_WINDOW = SHOW_WINDOW and not a.no_window
    MAX_FRAMES = a.max_frames

    print("=" * 60)
    print(" ROBOT AMBATRON | Muhammad Abdul Aziz | 23081010209")
    print("=" * 60)
    if a.check_port:
        ser, port, how = find_robot(BAUDRATE)
        if ser:
            print(f"\n✔ ESP32 Ambatron ada di {port} ({how})")
            ser.close()
        else:
            print("\n⚠ ESP32 tidak ditemukan. Cek kabel USB, driver CP210x/CH340, dan tutup Serial Monitor.")
    elif a.manual:
        manual_control()
    elif a.benchmark:
        benchmark()
    else:
        print(f"Model={MODEL_NAME}  Mode={MODE}  Sumber={VIDEO_SOURCE}  Port={SERIAL_PORT}")
        run_robot()


if __name__ == "__main__":
    main()
