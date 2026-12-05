"""
Flying Stick PID Monitor - SATU GUI untuk USB Serial DAN WiFi TCP (tema terang)
Sidebar kiri: Connection (pilih mode), Kontrol Alat (ARM/DISARM), PID Input,
Current PID Parameters, Data Logging, Serial Monitor. Kanan: 3D viewer + grafik sudut + grafik error.

Pilih "Mode" di kotak Connection:
  - USB Serial : pilih port COM, klik Connect.
  - WiFi TCP   : isi IP ESP32 (atau klik Refresh untuk mencari lewat beacon UDP), klik Connect.
Semua fitur lain (3D, grafik, ARM/DISARM, kirim PID, logging CSV) sama di kedua mode.
Di mode WiFi ada pilihan "Sambung ulang otomatis": kalau koneksi putus setelah sempat
tersambung (mis. ESP32 reset), GUI mencoba menyambung lagi tiap beberapa detik.

Serial Monitor (di bawah kotak Data Logging) menampilkan baris mentah dari ESP32 (IP, TRIP,
alasan reset, balasan ACK) dan pesan GUI. Ketik perintah (mis. IP) di kotaknya lalu Enter.

Perekaman CSV BARU dimulai saat tombol "Mulai Logging Data" ditekan, dan berhenti saat
"Stop Logging" ditekan (atau saat Disconnect / koneksi putus). Folder: data_sesi.
Format CSV SAMA di kedua mode; nama file diberi akhiran _wifi untuk sesi WiFi.

Install (sekali saja):
    py -3.12 -m pip install PySide6 pyvistaqt pyqtgraph pyvista pyserial numpy

Jalankan:
    py -3.12 gui_flying_stick.py
    py -3.12 gui_flying_stick.py --mode tcp --host 192.168.1.50
    py -3.12 gui_flying_stick.py --demo          # tanpa ESP32 (simulasi)
    py -3.12 gui_flying_stick.py --model "path/ke/model.obj" --axis z
    py -3.12 gui_flying_stick.py --csv-sep ";"   # kalau Excel (locale Indonesia) menaruh semua di satu kolom
    py -3.12 gui_flying_stick.py --pwm-max 757   # kalau firmware memakai PWM_CAP 757
    py -3.12 gui_flying_stick.py --no-log        # sembunyikan fitur logging

Syarat firmware: hw-final-wifi-telemetry.ino (telemetri T keluar lewat USB Serial DAN TCP;
nyala otomatis setelah GUI mengirim Q, jadi tidak perlu diatur lagi).

Protokol (USB 115200 baud ATAU TCP port 3333, teks per baris):
  ESP32 -> PC : T,<ms>,<angle_deg>,<gyro_dps>,<setpoint_deg>,<pid_out>,<pwm>   (telemetri, 50 Hz)
                P,<kp>,<ki>,<kd>,<setpoint>,<sp_limit>,<armed>,<tripped>[,<rssi>,<jitter_us>,<heap>]
                A,<perintah>,OK  |  A,<perintah>,ERR,<alasan>                  (konfirmasi)
                # teks debug (termasuk "# RESET_REASON: BROWNOUT" dst.)
  PC -> ESP32 : S,<kp>,<ki>,<kd>,<setpoint> | ARM | DISARM | Q

  pwm bertanda -1023..+1023. PWM positif = CW = PUSHER, negatif = CCW = PULLER.
  Parameter aktif dan status ARM HANYA diambil dari laporan P milik ESP32.

File hasil rekaman (satu pasang per sesi logging, format SAMA seperti sebelumnya):
    sesi_YYYYMMDD_HHMMSS[_wifi].csv            data mentah tiap sampel
    sesi_YYYYMMDD_HHMMSS[_wifi]_ringkasan.csv  satu baris per "langkah" (setpoint atau gain berubah)
"""

import os

os.environ.setdefault("QT_API", "pyside6")

import argparse
import csv
import math
import queue
import re
import socket
import sys
import threading
import time
from bisect import bisect_left
from datetime import datetime

import numpy as np
from PySide6 import QtCore, QtGui, QtWidgets

import pyqtgraph as pg
import pyvista as pv
from pyvistaqt import QtInteractor

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    serial = None
    list_ports = None


# ---------------------------------------------------------------------------
# Tema terang
# ---------------------------------------------------------------------------
LIGHT_QSS = """
QWidget { background: #f5f6f8; color: #1e1e1e; font-size: 13px; }
QMainWindow, QSplitter { background: #f5f6f8; }
QSplitter::handle { background: #d0d3d9; width: 3px; }
QLabel { background: transparent; }
QGroupBox { border: 1px solid #c9ccd3; border-radius: 6px; margin-top: 12px; padding: 10px 8px 8px 8px; font-weight: bold; }
QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 4px; }
QLineEdit, QComboBox {
    background: #ffffff; color: #1e1e1e;
    border: 1px solid #b8bcc4; border-radius: 4px; padding: 3px 6px;
}
QLineEdit:focus, QComboBox:focus { border: 1px solid #1f5fbf; }
QComboBox QAbstractItemView {
    background: #ffffff; color: #1e1e1e;
    selection-background-color: #cfe0f7; selection-color: #1e1e1e;
}
QPushButton {
    background: #ffffff; color: #1e1e1e;
    border: 1px solid #b8bcc4; border-radius: 4px; padding: 4px 12px;
}
QPushButton:hover { background: #e8ecf3; }
QPushButton:pressed { background: #d5dbe6; }
QPushButton:disabled { color: #9a9ea6; background: #eceef2; }
QStatusBar { background: #eceef2; color: #1e1e1e; }
QToolTip { background: #ffffff; color: #1e1e1e; border: 1px solid #b8bcc4; }
"""


def apply_light_theme(app):
    app.setStyle("Fusion")
    pal = QtGui.QPalette()
    c = QtGui.QColor
    pal.setColor(QtGui.QPalette.Window, c("#f5f6f8"))
    pal.setColor(QtGui.QPalette.WindowText, c("#1e1e1e"))
    pal.setColor(QtGui.QPalette.Base, c("#ffffff"))
    pal.setColor(QtGui.QPalette.AlternateBase, c("#eceef2"))
    pal.setColor(QtGui.QPalette.Text, c("#1e1e1e"))
    pal.setColor(QtGui.QPalette.Button, c("#ffffff"))
    pal.setColor(QtGui.QPalette.ButtonText, c("#1e1e1e"))
    pal.setColor(QtGui.QPalette.ToolTipBase, c("#ffffff"))
    pal.setColor(QtGui.QPalette.ToolTipText, c("#1e1e1e"))
    pal.setColor(QtGui.QPalette.Highlight, c("#1f5fbf"))
    pal.setColor(QtGui.QPalette.HighlightedText, c("#ffffff"))
    pal.setColor(QtGui.QPalette.Disabled, QtGui.QPalette.Text, c("#9a9ea6"))
    pal.setColor(QtGui.QPalette.Disabled, QtGui.QPalette.ButtonText, c("#9a9ea6"))
    app.setPalette(pal)
    app.setStyleSheet(LIGHT_QSS)


HEARTBEAT_S = 2.0     # GUI menanyakan parameter (Q) tiap 2 detik supaya status ARM selalu segar
ACK_TIMEOUT_S = 3.0   # batas menunggu konfirmasi ESP32 setelah Kirim PID
LOST_AFTER_S = 7.0    # mode WiFi: tidak ada data sama sekali selama ini -> dianggap putus
RECONNECT_S = 2.0     # jeda sebelum mencoba menyambung ulang (mode WiFi)
TCP_PORT = 3333
UDP_PORT = 3334       # beacon IP dari ESP32 (tombol Refresh di mode WiFi)
LAST_IP_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "last_ip.txt")
ABNORMAL_RESETS = ("BROWNOUT", "PANIC", "INT_WDT", "TASK_WDT", "WDT")


def btn_style(bg, hover, border):
    return (f"QPushButton{{background:{bg};color:white;font-weight:bold;border:1px solid {border};"
            f"padding:8px 14px;}}QPushButton:hover{{background:{hover};}}"
            "QPushButton:disabled{background:#c8ccd2;color:#f0f0f0;border:1px solid #b8bcc4;}")


# ---------------------------------------------------------------------------
# Serial link (thread terpisah)
# ---------------------------------------------------------------------------
class SerialLink:
    """Membaca baris dari ESP32 di thread terpisah dan memisahkannya:
       - self.q     : sampel telemetri "T,..." (tuple angka)
       - self.msgq  : baris lain yang relevan: "P,..." (parameter), "A,..." (ACK/NAK), "# ..." (debug)"""

    def __init__(self, baud):
        self.baud = baud
        self.ser = None
        self.thread = None
        self.q = queue.SimpleQueue()
        self.msgq = queue.SimpleQueue()
        self.stop_evt = threading.Event()
        self.wlock = threading.Lock()
        self.error = None
        self.good = 0
        self.bad = 0
        self.last_line = ""

    @property
    def is_open(self):
        return (self.ser is not None and self.thread is not None
                and self.thread.is_alive())

    def open(self, port):
        self.close()
        self.ser = serial.Serial(port, self.baud, timeout=0.2)
        self.error = None
        self.good = self.bad = 0
        self.stop_evt.clear()
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def close(self):
        self.stop_evt.set()
        if self.thread is not None and self.thread.is_alive():
            self.thread.join(timeout=1.0)
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass
        self.ser = None
        self.thread = None

    def write(self, text):
        with self.wlock:
            self.ser.write(text.encode("ascii"))

    def _run(self):
        ser = self.ser
        while not self.stop_evt.is_set():
            try:
                raw = ser.readline()
            except (serial.SerialException, OSError) as e:
                self.error = str(e)
                break
            line = raw.decode("ascii", errors="ignore").strip()
            if line:
                self.last_line = line[:60]
            if line.startswith("T,"):
                parts = line.split(",")
                try:
                    if len(parts) != 7:
                        raise ValueError
                    self.q.put(tuple(float(p) for p in parts[1:]))
                    self.good += 1
                except ValueError:
                    self.bad += 1
            elif line.startswith(("P,", "A,", "#")):
                self.msgq.put(line)


# ---------------------------------------------------------------------------
# WiFi TCP link (thread terpisah; antarmuka sama dengan SerialLink)
# ---------------------------------------------------------------------------
class TcpLink:
    """Antarmuka sama dengan SerialLink: q (telemetri T), msgq (P/A/#), is_open, write(), close().
    Beda: open() TIDAK menunggu. Sambungan dibuat di thread, status ada di self.state:
      idle | connecting | open | failed | lost   (alasan di self.error)"""

    def __init__(self):
        self.q = queue.SimpleQueue()
        self.msgq = queue.SimpleQueue()
        self.sock = None
        self.thread = None
        self.stop_evt = threading.Event()
        self.wlock = threading.Lock()
        self.gen = 0                 # penanda percobaan; thread lama tidak boleh mengubah status baru
        self.state = "idle"
        self.error = None
        self.good = 0
        self.bad = 0
        self.last_line = ""
        self.last_rx = 0.0

    @property
    def is_open(self):
        return self.state == "open"

    def open(self, target):
        host, port = target
        self.close()
        self.gen += 1
        self.q = queue.SimpleQueue()
        self.msgq = queue.SimpleQueue()
        self.stop_evt = threading.Event()
        self.error = None
        self.good = self.bad = 0
        self.last_line = ""
        self.last_rx = time.time()
        self.state = "connecting"
        self.thread = threading.Thread(
            target=self._run,
            args=(self.gen, self.stop_evt, host, port, self.q, self.msgq),
            daemon=True)
        self.thread.start()

    def close(self):
        self.gen += 1
        self.stop_evt.set()
        s, self.sock = self.sock, None
        if s is not None:
            try:
                s.shutdown(socket.SHUT_RDWR)   # membangunkan recv() yang sedang menunggu
            except OSError:
                pass
            try:
                s.close()
            except OSError:
                pass
        self.state = "idle"

    def write(self, text):
        s = self.sock
        if s is None or self.state != "open":
            raise OSError("belum terhubung")
        with self.wlock:
            s.sendall(text.encode("ascii"))

    def _set(self, gen, state, error=None):
        if gen == self.gen:
            if error is not None:
                self.error = error
            self.state = state

    def _handle(self, line, q, msgq):
        self.last_line = line[:60]
        if line.startswith("T,"):
            parts = line.split(",")
            try:
                if len(parts) != 7:
                    raise ValueError
                q.put(tuple(float(p) for p in parts[1:]))
                self.good += 1
            except ValueError:
                self.bad += 1
        elif line.startswith(("P,", "A,", "#")):
            msgq.put(line)

    def _run(self, gen, stop, host, port, q, msgq):
        try:
            s = socket.create_connection((host, port), timeout=3.0)
        except OSError as e:
            self._set(gen, "failed", str(e))
            return
        if stop.is_set() or gen != self.gen:
            s.close()
            return
        s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        s.settimeout(0.5)
        self.sock = s
        self.last_rx = time.time()
        self._set(gen, "open")

        buf = b""
        while not stop.is_set():
            try:
                data = s.recv(4096)
            except socket.timeout:
                continue
            except OSError as e:
                self._set(gen, "lost", str(e))
                break
            if not data:
                self._set(gen, "lost", "ESP32 menutup koneksi")
                break
            self.last_rx = time.time()
            buf += data
            # Parser tahan terhadap data terpotong / beberapa baris sekaligus
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                line = raw.decode("ascii", errors="ignore").strip()
                if line:
                    self._handle(line, q, msgq)
            if len(buf) > 4096:
                buf = b""
        try:
            s.close()
        except OSError:
            pass


def discover(result_q, timeout=3.5):
    """Dengarkan beacon UDP 'FLYINGSTICK,<ip>,<port>' dari ESP32 (dikirim tiap 2 detik)."""
    found = {}
    err = None
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        s.bind(("", UDP_PORT))
        s.settimeout(0.3)
        t_end = time.time() + timeout
        while time.time() < t_end:
            try:
                data, _ = s.recvfrom(256)
            except socket.timeout:
                continue
            parts = data.decode("ascii", errors="ignore").strip().split(",")
            if len(parts) >= 3 and parts[0] == "FLYINGSTICK":
                found[parts[1]] = parts[2]
        s.close()
    except OSError as e:
        err = str(e)
    result_q.put((sorted(found), err))


def load_last_ip():
    try:
        with open(LAST_IP_FILE, encoding="utf-8") as f:
            return f.read().strip()
    except OSError:
        return ""


def save_last_ip(ip):
    try:
        with open(LAST_IP_FILE, "w", encoding="utf-8") as f:
            f.write(ip)
    except OSError:
        pass


class DemoSource:
    """Simulasi ESP32 untuk tes tampilan tanpa hardware. Meniru perintah firmware
    (ARM, DISARM, X, Q, S) dengan balasan P/A yang sama, plus plant orde-2 sederhana.
    Saat DISARMED: tidak ada kontrol (PWM 0, stick kembali ke 0)."""

    LIMIT = 20.0

    def __init__(self, pwm_max):
        self.pwm_max = pwm_max
        self.t0 = time.time()
        self.last = self.t0
        self.y = 0.0
        self.v = 0.0
        self.rng = np.random.default_rng()
        self.kp, self.ki, self.kd, self.sp = 0.05, 0.0, 0.002, 0.0
        self.armed = False
        self.lines = [self._p()]

    def _p(self):
        return (f"P,{self.kp:.4f},{self.ki:.4f},{self.kd:.4f},{self.sp:.2f},"
                f"{self.LIMIT:.1f},{int(self.armed)},0")

    def command(self, text):
        u = text.strip()
        up = u.upper()
        if up == "ARM":
            self.armed = True
            self.lines += ["A,ARM,OK", self._p()]
        elif up in ("DISARM", "X"):
            self.armed = False
            self.lines += ["A,DISARM,OK", self._p()]
        elif up == "Q":
            self.lines.append(self._p())
        elif up.startswith("S,"):
            try:
                kp, ki, kd, sp = (float(x) for x in u[2:].split(","))
            except ValueError:
                self.lines.append("A,S,ERR,FORMAT")
                return
            if min(kp, ki, kd) < 0 or max(kp, ki, kd) > 10:
                self.lines.append("A,S,ERR,GAIN_DI_LUAR_0_SAMPAI_10")
            elif abs(sp) > self.LIMIT:
                self.lines.append("A,S,ERR,SETPOINT_DI_LUAR_BATAS")
            else:
                self.kp, self.ki, self.kd, self.sp = kp, ki, kd, sp
                self.lines += ["A,S,OK", self._p()]
        else:
            self.lines.append("A,?,ERR,PERINTAH_TIDAK_DIKENAL")

    def take_lines(self):
        out, self.lines = self.lines, []
        return out

    def poll(self):
        now = time.time()
        out = []
        wn, z, dt = 6.0, 0.35, 0.01
        while self.last + dt <= now:
            self.last += dt
            r = self.sp if self.armed else 0.0
            a = wn * wn * (0.97 * r - self.y) - 2 * z * wn * self.v
            self.v += a * dt
            self.y += self.v * dt
            if self.armed:
                u = max(-1.0, min(1.0, 0.05 * (r - self.y) - 0.004 * self.v))
            else:
                u = 0.0
            out.append(((self.last - self.t0) * 1000.0,
                        self.y + self.rng.normal(0, 0.05),
                        self.v, self.sp, u, u * self.pwm_max))
        return out


# ---------------------------------------------------------------------------
# Perekam sesi (CSV)
# ---------------------------------------------------------------------------
def fmt(v, nd=3):
    """Angka -> teks, None -> kolom kosong."""
    return "" if v is None else f"{v:.{nd}f}"


class SessionLogger:
    MAIN_COLS = ["boot", "waktu_pc", "t_s", "esp_ms", "setpoint_deg", "sudut_deg",
                 "error_deg", "gyro_dps", "pid_out", "pwm", "pwm_persen", "arah_motor",
                 "kp", "ki", "kd", "ess_deg", "os_persen", "ts_s", "tp_s"]
    SUM_COLS = ["boot", "langkah", "t_mulai_s", "t_selesai_s", "durasi_s",
                "sudut_awal_deg", "setpoint_deg", "kp", "ki", "kd",
                "ess_deg", "os_persen", "ts_s", "tp_s",
                "error_rms_deg", "error_maks_deg", "pwm_rata2_abs", "pwm_maks_abs",
                "jumlah_sampel"]

    def __init__(self, folder, sep=","):
        self.folder = folder
        self.sep = sep
        self.fm = self.fs = None
        self.wm = self.ws = None
        self.path = self.path_sum = None
        self.rows = 0
        self.steps = 0

    @property
    def active(self):
        return self.fm is not None

    def start(self, tag=""):
        os.makedirs(self.folder, exist_ok=True)
        base = os.path.join(self.folder,
                            "sesi_" + datetime.now().strftime("%Y%m%d_%H%M%S") + tag)
        self.path = base + ".csv"
        self.path_sum = base + "_ringkasan.csv"
        self.fm = open(self.path, "w", newline="", encoding="utf-8")
        self.fs = open(self.path_sum, "w", newline="", encoding="utf-8")
        self.wm = csv.writer(self.fm, delimiter=self.sep)
        self.ws = csv.writer(self.fs, delimiter=self.sep)
        self.wm.writerow(self.MAIN_COLS)
        self.ws.writerow(self.SUM_COLS)
        self.fm.flush()
        self.fs.flush()
        self.rows = 0
        self.steps = 0

    def row(self, values):
        self.wm.writerow(values)
        self.rows += 1
        if self.rows % 50 == 0:
            self.fm.flush()

    def summary(self, values):
        self.ws.writerow(values)
        self.steps += 1
        self.fs.flush()

    def stop(self):
        for f in (self.fm, self.fs):
            if f is not None:
                try:
                    f.close()
                except Exception:
                    pass
        self.fm = self.fs = None


# ---------------------------------------------------------------------------
# Transformasi 3D
# ---------------------------------------------------------------------------
def rotation_about_pivot(angle_deg, axis, pivot):
    a = math.radians(angle_deg)
    c, s = math.cos(a), math.sin(a)
    if axis == "x":
        R = np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
    elif axis == "y":
        R = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    else:
        R = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    pivot = np.asarray(pivot, dtype=float)
    M = np.eye(4)
    M[:3, :3] = R
    M[:3, 3] = pivot - R @ pivot
    return M


AXIS_VEC = {"x": (1, 0, 0), "y": (0, 1, 0), "z": (0, 0, 1)}


def pwm_bar(frac, n=10):
    """Bar bertanda: kiri = negatif (puller), kanan = positif (pusher)."""
    k = int(round(min(1.0, abs(frac)) * n))
    if frac >= 0:
        return "[" + "." * n + "|" + "#" * k + "." * (n - k) + "]"
    return "[" + "." * (n - k) + "#" * k + "|" + "." * n + "]"


# ---------------------------------------------------------------------------
# Jendela utama
# ---------------------------------------------------------------------------

class MainWindow(QtWidgets.QMainWindow):
    def __init__(self, args, mesh):
        super().__init__()
        self.setWindowTitle("Flying Stick - Controller (USB Serial / WiFi TCP)")
        self.args = args
        self.window_s = args.window
        self.alpha = min(max(args.smooth, 0.0), 0.95)
        self.sign = -1.0 if args.invert else 1.0
        self.offset = args.offset
        self.pos_cw = not args.pos_ccw     # PWM positif = CW = pusher (kecuali --pos-ccw)

        self.demo = DemoSource(args.pwm_max) if args.demo else None
        self.serial_link = None if args.demo else SerialLink(args.baud)
        self.tcp_link = None if args.demo else TcpLink()
        self.link = self.serial_link             # link aktif (dipilih saat Connect)
        self.mode = "tcp" if args.mode == "tcp" else "serial"
        self.connected = bool(args.demo)
        self.connecting = False                  # WiFi: sedang membuka koneksi
        self.want_conn = False                   # pengguna ingin tetap terhubung (auto-reconnect)
        self._was_up = False                     # pernah tersambung pada sesi ini
        self.reconnect_at = None
        self.reconnect_n = 0
        self.conn_target = None                  # (host, port) WiFi terakhir
        self.conn_label = ""
        self.disc_q = queue.SimpleQueue()
        self.discovering = False
        self.diag = None                         # (rssi_dbm, jitter_us, heap_byte) dari baris P
        self.reset_reason = None
        self._mon_paused = False                 # Serial Monitor: tampilan ditahan (Pause)
        self._mon_pending = []                   # baris yang tertahan selama Pause
        self._mon_last_t = 0.0                   # pencuplikan baris T di monitor
        self._conn_t0 = 0.0                      # waktu koneksi terakhir terbentuk
        self._warned_no_t = False                # catatan "belum ada telemetri" baru sekali

        # Perekaman CSV: HANYA berjalan setelah tombol "Mulai Logging Data" ditekan.
        self.logger = None if args.no_log else SessionLogger(args.log_dir, args.csv_sep)
        self.boot_no = 1                   # bertambah tiap ESP32 restart di tengah sesi
        self.live = dict(ess=None, os=None, ts=None, tp=None)
        self._rec_state = None

        # Status dari laporan ESP32 (baris P). None = belum ada laporan.
        self.params = None                 # (kp, ki, kd, sp) aktif di ESP32
        self.armed = None
        self.tripped = None
        self.sp_limit = None
        self.pending_until = 0.0           # menunggu ACK perintah S
        self.last_ping = 0.0
        self._filled = False               # isian PID diisi sekali dari laporan pertama ESP32

        self.reset_data()
        self.angle_f = 0.0
        self.last_rx = 0.0

        self._build_ui()
        self._build_scene(mesh)
        self.refresh_ports()
        self._apply_mode_visibility()
        self._set_connected_ui()
        self.update_badge()

        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(33)

    # ------------------------------------------------------------------ data
    def _gains(self):
        """Gain aktif = yang DILAPORKAN ESP32 (baris P). Belum ada laporan -> kosong di CSV."""
        if self.params:
            return tuple(self.params[:3])
        return (None, None, None)

    # ------------------------------------------------------------- perekaman
    def start_logging(self):
        lg = self.logger
        if lg is None or lg.active:
            return
        if not self.connected:
            self.msg("Hubungkan ke ESP32 dulu sebelum mulai logging.")
            return
        try:
            lg.start("_demo" if self.demo else ("_wifi" if self._is_tcp() else ""))
        except OSError as e:
            self.msg(f"Gagal membuat file CSV: {e}")
            return
        self.boot_no = 1
        self._restart_step()
        self.msg(f"Merekam ke {os.path.basename(lg.path)}")
        print(f"[rekam] {lg.path}")

    def _restart_step(self):
        """Mulai segmen langkah baru dari sampel terakhir, supaya baris ringkasan pertama
        hanya berisi data yang benar-benar direkam (bukan data sebelum tombol ditekan)."""
        self.live = dict(ess=None, os=None, ts=None, tp=None)
        if not self.T:
            return
        self.step_i = len(self.T)
        self.step_t = self.T[-1]
        self.step_y0 = self.Y[-1]
        self._seg_gains = self._gains()

    def _update_rec_label(self):
        lg = self.logger
        if lg is None:
            return
        if lg.active:
            self.lbl_rec.setText(f"REC  {os.path.basename(lg.path)}\n{lg.rows} baris")
            state = "rec"
        else:
            self.lbl_rec.setText("Tidak merekam")
            state = "idle"
        if state != self._rec_state:
            self._rec_state = state
            self.lbl_rec.setStyleSheet(
                "color:#c62828; font-weight:bold;" if state == "rec" else "color:#6b7078;")
        self.btn_log_start.setEnabled(self.connected and not lg.active)
        self.btn_log_stop.setEnabled(lg.active)

    # -------------------------------------------------------------------- UI
    def _build_ui(self):
        pg.setConfigOptions(antialias=True, background="w", foreground="k")

        central = QtWidgets.QWidget()
        self.setCentralWidget(central)
        root = QtWidgets.QHBoxLayout(central)

        # ===== Sidebar (susunan sama dengan GUI TCP) =====
        side = QtWidgets.QWidget()
        side.setFixedWidth(330)
        sl = QtWidgets.QVBoxLayout(side)
        sl.setContentsMargins(0, 0, 0, 0)

        # --- Connection ---
        g = QtWidgets.QGroupBox("Connection")
        gl = QtWidgets.QVBoxLayout(g)
        self.lbl_status = QtWidgets.QLabel("Disconnected")
        gl.addWidget(self.lbl_status)
        row = QtWidgets.QHBoxLayout()
        row.addWidget(QtWidgets.QLabel("Mode:"))
        self.cmb_mode = QtWidgets.QComboBox()
        self.cmb_mode.addItems(["USB Serial", "WiFi TCP"])
        self.cmb_mode.setCurrentIndex(1 if self.mode == "tcp" else 0)
        self.cmb_mode.currentIndexChanged.connect(self.on_mode_changed)
        row.addWidget(self.cmb_mode, 1)
        gl.addLayout(row)

        self.row_serial = QtWidgets.QWidget()
        hl = QtWidgets.QHBoxLayout(self.row_serial)
        hl.setContentsMargins(0, 0, 0, 0)
        hl.addWidget(QtWidgets.QLabel("Port:"))
        self.cmb = QtWidgets.QComboBox()
        hl.addWidget(self.cmb, 1)
        gl.addWidget(self.row_serial)

        self.row_tcp = QtWidgets.QWidget()
        hl = QtWidgets.QHBoxLayout(self.row_tcp)
        hl.setContentsMargins(0, 0, 0, 0)
        hl.addWidget(QtWidgets.QLabel("IP:"))
        self.cmb_host = QtWidgets.QComboBox()
        self.cmb_host.setEditable(True)
        if self.args.host:
            self.cmb_host.addItem(self.args.host)
        else:
            last = load_last_ip()
            if last:
                self.cmb_host.addItem(last)
        self.cmb_host.lineEdit().setPlaceholderText("contoh: 192.168.43.100")
        self.cmb_host.setToolTip("Isi IP ESP32 (lihat Serial Monitor Arduino) atau tekan Refresh.")
        hl.addWidget(self.cmb_host, 1)
        gl.addWidget(self.row_tcp)

        row = QtWidgets.QHBoxLayout()
        self.btn_refresh = QtWidgets.QPushButton("Refresh")
        self.btn_refresh.clicked.connect(self.on_refresh)
        row.addWidget(self.btn_refresh)
        self.btn_conn = QtWidgets.QPushButton("Connect")
        self.btn_conn.clicked.connect(self.on_connect)
        row.addWidget(self.btn_conn)
        gl.addLayout(row)

        self.chk_auto = QtWidgets.QCheckBox("Sambung ulang otomatis (WiFi)")
        self.chk_auto.setChecked(True)
        self.chk_auto.setToolTip("Kalau koneksi WiFi putus setelah sempat tersambung "
                                 "(mis. ESP32 reset), GUI mencoba menyambung lagi.")
        gl.addWidget(self.chk_auto)

        self.lbl_diag = QtWidgets.QLabel("")
        self.lbl_diag.setWordWrap(True)
        self.lbl_diag.setStyleSheet("color:#6b7078; font-size:12px;")
        gl.addWidget(self.lbl_diag)
        sl.addWidget(g)

        # --- ARM / DISARM ---
        g = QtWidgets.QGroupBox("Kontrol Alat")
        gl = QtWidgets.QHBoxLayout(g)
        self.btn_arm = QtWidgets.QPushButton("ARM")
        self.btn_arm.setStyleSheet(btn_style("#2e7d32", "#3b9140", "#1b5e20"))
        self.btn_arm.clicked.connect(lambda: self._send_line("ARM"))
        gl.addWidget(self.btn_arm)
        self.btn_disarm = QtWidgets.QPushButton("DISARM")
        self.btn_disarm.setStyleSheet(btn_style("#c62828", "#d84040", "#8e0000"))
        self.btn_disarm.clicked.connect(lambda: self._send_line("DISARM"))
        gl.addWidget(self.btn_disarm)
        sl.addWidget(g)

        # --- PID Input ---
        g = QtWidgets.QGroupBox("PID Input")
        gl = QtWidgets.QVBoxLayout(g)
        form = QtWidgets.QFormLayout()
        self.ed = {}
        for key, label in (("kp", "Kp"), ("ki", "Ki"), ("kd", "Kd"), ("sp", "Setpoint (deg)")):
            e = QtWidgets.QLineEdit("0")
            e.returnPressed.connect(self.on_send)
            form.addRow(label, e)
            self.ed[key] = e
        gl.addLayout(form)
        self.btn_send = QtWidgets.QPushButton("Kirim PID")
        self.btn_send.clicked.connect(self.on_send)
        gl.addWidget(self.btn_send)
        self.lbl_send = QtWidgets.QLabel("")
        self.lbl_send.setWordWrap(True)
        gl.addWidget(self.lbl_send)
        sl.addWidget(g)

        # --- Current PID Parameters ---
        g = QtWidgets.QGroupBox("Current PID Parameters (aktif di ESP32)")
        grid = QtWidgets.QGridLayout(g)
        self.cur = {}
        for r, (key, label) in enumerate((("kp", "Kp"), ("ki", "Ki"), ("kd", "Kd"), ("sp", "Setpoint"))):
            grid.addWidget(QtWidgets.QLabel(label), r, 0)
            v = QtWidgets.QLabel("-")
            v.setStyleSheet("font-size:16px; font-weight:bold;")
            grid.addWidget(v, r, 1)
            self.cur[key] = v
        sl.addWidget(g)

        # --- Data Logging ---
        if self.logger is not None:
            g = QtWidgets.QGroupBox("Data Logging (CSV)")
            gl = QtWidgets.QVBoxLayout(g)
            row = QtWidgets.QHBoxLayout()
            self.btn_log_start = QtWidgets.QPushButton("Mulai Logging Data")
            self.btn_log_start.clicked.connect(self.start_logging)
            row.addWidget(self.btn_log_start)
            self.btn_log_stop = QtWidgets.QPushButton("Stop Logging")
            self.btn_log_stop.clicked.connect(self._end_session)
            row.addWidget(self.btn_log_stop)
            gl.addLayout(row)
            self.lbl_rec = QtWidgets.QLabel("Tidak merekam")
            self.lbl_rec.setWordWrap(True)
            gl.addWidget(self.lbl_rec)
            self.btn_folder = QtWidgets.QPushButton("Folder data")
            self.btn_folder.clicked.connect(self.open_folder)
            gl.addWidget(self.btn_folder)
            sl.addWidget(g)

        # --- Serial Monitor (troubleshooting: baris mentah dari ESP32, IP, alasan reset) ---
        g = QtWidgets.QGroupBox("Serial Monitor")
        gl = QtWidgets.QVBoxLayout(g)
        row = QtWidgets.QHBoxLayout()
        self.btn_mon_pause = QtWidgets.QPushButton("Pause")
        self.btn_mon_pause.clicked.connect(self._mon_toggle_pause)
        row.addWidget(self.btn_mon_pause)
        b = QtWidgets.QPushButton("Clear")
        b.clicked.connect(self._mon_clear)
        row.addWidget(b)
        gl.addLayout(row)
        row = QtWidgets.QHBoxLayout()
        self.chk_mon_p = QtWidgets.QCheckBox("Tampil P")
        self.chk_mon_p.setToolTip("Laporan parameter (baris P) yang datang tiap 2 detik.")
        row.addWidget(self.chk_mon_p)
        self.chk_mon_t = QtWidgets.QCheckBox("Tampil T")
        self.chk_mon_t.setToolTip("Telemetri (baris T), dicuplik 5 baris per detik supaya tidak penuh.")
        row.addWidget(self.chk_mon_t)
        row.addStretch(1)
        gl.addLayout(row)
        self.mon = QtWidgets.QPlainTextEdit()
        self.mon.setReadOnly(True)
        self.mon.setMaximumBlockCount(500)
        self.mon.setMinimumHeight(140)
        self.mon.setFont(QtGui.QFont("Consolas", 8))
        self.mon.setLineWrapMode(QtWidgets.QPlainTextEdit.WidgetWidth)
        gl.addWidget(self.mon, 1)
        self.ed_mon = QtWidgets.QLineEdit()
        self.ed_mon.setPlaceholderText("ketik perintah (mis. IP) lalu Enter")
        self.ed_mon.returnPressed.connect(self.on_mon_send)
        gl.addWidget(self.ed_mon)
        sl.addWidget(g, 1)
        root.addWidget(side)

        # ===== Main: judul + status ARM, lalu 3D (kiri) dan grafik (kanan) =====
        main = QtWidgets.QVBoxLayout()
        head = QtWidgets.QHBoxLayout()
        title = QtWidgets.QLabel("Flying Stick")
        title.setStyleSheet("font-size:22px; font-weight:bold;")
        head.addWidget(title)
        head.addStretch(1)
        self.badge = QtWidgets.QLabel("-")
        self.badge.setAlignment(QtCore.Qt.AlignCenter)
        self.badge.setMinimumHeight(48)
        self.badge.setMinimumWidth(360)
        head.addWidget(self.badge)
        main.addLayout(head)

        split = QtWidgets.QSplitter(QtCore.Qt.Horizontal)
        self.plotter = QtInteractor(self)
        w3d = getattr(self.plotter, "interactor", self.plotter)
        if not isinstance(w3d, QtWidgets.QWidget):
            w3d = self.plotter
        w3d.setMinimumWidth(320)
        split.addWidget(w3d)

        self.glw = pg.GraphicsLayoutWidget()
        self.glw.setBackground("w")
        split.addWidget(self.glw)

        self.p1 = self.glw.addPlot(row=0, col=0, title="Grafik Nilai Sudut Sensor IMU")
        self.p1.setLabel("left", "Sudut (deg)")
        self.p1.setLabel("bottom", "Waktu (s)")
        self.p1.showGrid(x=True, y=True, alpha=0.3)
        self.p1.addLegend(offset=(-10, 10))
        self.c_angle = self.p1.plot(pen=pg.mkPen("#1f77b4", width=2), name="Sudut")
        self.c_set = self.p1.plot(pen=pg.mkPen("k", width=2, style=QtCore.Qt.DashLine),
                                  name="Setpoint")
        self.stats = pg.TextItem(anchor=(0, 0), color="k",
                                 fill=pg.mkBrush(255, 255, 255, 220),
                                 border=pg.mkPen("#bbbbbb"))
        self.stats.setFont(QtGui.QFont("Consolas", 9))
        self.p1.addItem(self.stats, ignoreBounds=True)

        self.p2 = self.glw.addPlot(row=1, col=0, title="Grafik Nilai Error Steady State")
        self.p2.setLabel("left", "Error (deg)")
        self.p2.setLabel("bottom", "Waktu (s)")
        self.p2.showGrid(x=True, y=True, alpha=0.3)
        self.p2.addItem(pg.InfiniteLine(pos=0, angle=0, pen=pg.mkPen("#999999")))
        self.c_err = self.p2.plot(pen=pg.mkPen("#d62728", width=2))

        self.p1.setXRange(0, self.window_s, padding=0)
        self.p2.setXRange(0, self.window_s, padding=0)
        self.p1.setYRange(-1, 1)
        self.p2.setYRange(-1, 1)
        self._update_stats_text(dict(ess=None, os=None, ts=None, tp=None), 0, 1)

        split.setSizes([480, 700])
        main.addWidget(split, 1)
        root.addLayout(main, 1)
        self.resize(1500, 820)

    # ------------------------------------------------------------- handlers
    def set_send_msg(self, text, color="#1e1e1e"):
        self.lbl_send.setText(text)
        self.lbl_send.setStyleSheet(f"color:{color}; font-weight:bold;")

    def _is_tcp(self):
        return self.tcp_link is not None and self.link is self.tcp_link

    def _busy(self):
        return self.connected or self.connecting or self.reconnect_at is not None

    def _apply_mode_visibility(self):
        tcp = self.mode == "tcp"
        self.row_serial.setVisible(not tcp)
        self.row_tcp.setVisible(tcp)
        self.chk_auto.setVisible(tcp)

    def on_mode_changed(self, idx):
        if self._busy():
            return
        self.mode = "tcp" if idx == 1 else "serial"
        self._apply_mode_visibility()

    def _set_connected_ui(self):
        conn = self.connected
        busy = self._busy()
        if self.demo:
            self.lbl_status.setText("Demo (simulasi)")
            self.lbl_status.setStyleSheet("color:#b5651d; font-weight:bold;")
            self.btn_conn.setEnabled(False)
            self.cmb_mode.setEnabled(False)
            self.cmb.setEnabled(False)
            self.cmb_host.setEnabled(False)
            self.btn_refresh.setEnabled(False)
        else:
            if conn:
                self.lbl_status.setText(f"Connected via {self.conn_label}")
                self.lbl_status.setStyleSheet("color:#2e7d32; font-weight:bold;")
                self.btn_conn.setText("Disconnect")
            elif busy:
                if self.reconnect_n > 0:
                    txt = f"Menyambung ulang... (percobaan {self.reconnect_n})"
                else:
                    txt = f"Menyambung ke {self.conn_label} ..."
                self.lbl_status.setText(txt)
                self.lbl_status.setStyleSheet("color:#b5651d; font-weight:bold;")
                self.btn_conn.setText("Batal")
            else:
                self.lbl_status.setText("Disconnected")
                self.lbl_status.setStyleSheet("color:#c62828; font-weight:bold;")
                self.btn_conn.setText("Connect")
            self.btn_conn.setEnabled(True)
            self.cmb_mode.setEnabled(not busy)
            self.cmb.setEnabled(not busy)
            self.cmb_host.setEnabled(not busy)
            self.btn_refresh.setEnabled(not busy and not self.discovering)
        self.btn_send.setEnabled(conn)
        self.btn_disarm.setEnabled(conn)
        self.refresh_arm_button()

    def refresh_arm_button(self):
        self.btn_arm.setEnabled(self.connected and self.armed is not True)

    def update_badge(self):
        if not self.connected or self.armed is None:
            txt, bg = "TIDAK TERHUBUNG", "#8a8f98"
        elif self.tripped:
            txt, bg = "TRIPPED - motor mati, tekan ARM untuk aktif lagi", "#e65100"
        elif self.armed:
            txt, bg = "ARMED - PID aktif", "#2e7d32"
        else:
            txt, bg = "DISARMED - motor mati", "#c62828"
        self.badge.setText(txt)
        self.badge.setStyleSheet(
            f"background:{bg}; color:white; font-size:16px; font-weight:bold; "
            "border-radius:8px; padding:4px 12px;")

    def clear_params(self):
        for v in self.cur.values():
            v.setText("-")
        self.params = None
        self.armed = self.tripped = self.sp_limit = None
        self.pending_until = 0.0
        self.update_badge()

    def on_refresh(self):
        if self.mode == "serial":
            self.refresh_ports()
            return
        if self.discovering:
            return
        self.discovering = True
        self.btn_refresh.setEnabled(False)
        self.btn_refresh.setText("Mencari...")
        threading.Thread(target=discover, args=(self.disc_q,), daemon=True).start()

    def on_connect(self):
        if self._busy():
            self._user_disconnect()
            return
        if self.mode == "tcp":
            self._start_tcp()
        else:
            self._start_serial()

    def _user_disconnect(self):
        self.want_conn = False
        self._was_up = False
        self.reconnect_at = None
        self.reconnect_n = 0
        self.connecting = False
        if self.link is not None:
            self.link.close()
        self.connected = False
        self._end_session()                # sesi logging yang sedang berjalan ditutup & disimpan
        self.clear_params()
        self.set_send_msg("")
        self._set_connected_ui()

    def _on_established(self):
        self.reset_data()
        self.clear_params()
        self._filled = False
        self.connected = True
        self._was_up = True
        self.last_ping = time.time()
        self._conn_t0 = time.time()
        self._warned_no_t = False
        self._mon_add(f"[GUI] Terhubung via {self.conn_label}")
        self._set_connected_ui()
        self.update_badge()
        self._send_line("Q")               # minta parameter + status ARM (juga menyalakan telemetri)

    def _start_serial(self):
        if serial is None:
            self.msg("pyserial belum terpasang (py -3.12 -m pip install pyserial)")
            return
        port = self.cmb.currentData() or self.cmb.currentText()
        if not port:
            self.msg("Tidak ada port. Colokkan ESP32 lalu klik Refresh.")
            return
        self.link = self.serial_link
        self.conn_label = port
        self.lbl_status.setText("Connecting...")
        self.lbl_status.setStyleSheet("color:#b5651d; font-weight:bold;")
        QtWidgets.QApplication.processEvents()
        try:
            self.link.open(port)
        except Exception as e:
            self.msg(f"Gagal membuka {port}: {e}")
            self._set_connected_ui()
            return
        self._on_established()

    def _start_tcp(self):
        host = self.cmb_host.currentText().strip()
        if not host:
            self.msg("Isi alamat IP ESP32 dulu (atau tekan Refresh).")
            return
        port = TCP_PORT
        if ":" in host:
            host, _, p = host.rpartition(":")
            try:
                port = int(p)
            except ValueError:
                self.msg("Port tidak valid.")
                return
        self.conn_target = (host, port)
        self.want_conn = True
        self._was_up = False
        self.reconnect_n = 0
        self._begin_tcp_attempt()

    def _begin_tcp_attempt(self):
        host, port = self.conn_target
        self.link = self.tcp_link
        self.conn_label = f"WiFi {host}:{port}"
        self.reconnect_at = None
        self.connecting = True
        self.tcp_link.open((host, port))
        self._set_connected_ui()

    def _service_connection(self, now):
        """Dipanggil tiap tick: kemajuan sambungan WiFi, sambung ulang, hasil pencarian IP."""
        if self.connecting and self._is_tcp():
            st = self.tcp_link.state
            if st == "open":
                self.connecting = False
                self.reconnect_n = 0
                save_last_ip(self.conn_target[0])
                self._on_established()
            elif st in ("failed", "lost", "idle"):
                err = self.tcp_link.error or "tidak ada jawaban"
                self.connecting = False
                if self.want_conn and self._was_up and self.chk_auto.isChecked():
                    self.reconnect_n += 1
                    self.reconnect_at = now + RECONNECT_S
                    self.msg(f"Gagal menyambung ({err}). Mencoba lagi...")
                else:
                    self.want_conn = False
                    self.reconnect_n = 0
                    self.msg(f"Gagal menyambung ke {self.conn_label}: {err}")
                self._set_connected_ui()
        if self.reconnect_at is not None and now >= self.reconnect_at:
            self._begin_tcp_attempt()

        try:
            ips, err = self.disc_q.get_nowait()
        except queue.Empty:
            return
        self.discovering = False
        self.btn_refresh.setText("Refresh")
        self.btn_refresh.setEnabled(not self._busy())
        if err:
            self.msg(f"Refresh gagal: {err}")
        elif ips:
            self.cmb_host.clear()
            for ip in ips:
                self.cmb_host.addItem(ip)
            self.cmb_host.setCurrentIndex(0)
            self.msg(f"Ditemukan: {', '.join(ips)}")
        else:
            self.msg("Tidak ada ESP32 ditemukan. Isi IP manual (lihat Serial Monitor Arduino) "
                     "dan cek firewall UDP 3334.")

    def _update_diag(self):
        lines = []
        warn = False
        if self.diag is not None:
            rssi, jit, heap = self.diag
            lines.append(f"WiFi ESP32 : {rssi} dBm" if rssi else "WiFi ESP32 : tidak terhubung")
            lines.append(f"Jitter loop maks : {jit / 1000.0:.1f} ms (target 5 ms)")
            lines.append(f"Heap bebas : {heap / 1024.0:.0f} kB")
            warn = jit > 3000
        bad = self.reset_reason in ABNORMAL_RESETS
        if self.reset_reason:
            lines.append(f"Reset terakhir : {self.reset_reason}")
        self.lbl_diag.setText("\n".join(lines))
        if bad:
            self.lbl_diag.setStyleSheet("color:#c62828; font-size:12px; font-weight:bold;")
        elif warn:
            self.lbl_diag.setStyleSheet("color:#b5651d; font-size:12px;")
        else:
            self.lbl_diag.setStyleSheet("color:#6b7078; font-size:12px;")

    def _handle_lost(self):
        err = self.link.error or "koneksi terputus"
        was_tcp = self._is_tcp()
        self.link.close()
        self.connected = False
        self._end_session()
        self.clear_params()
        self.set_send_msg("")
        name = "WiFi/TCP" if was_tcp else "Serial"
        if was_tcp and self.want_conn and self._was_up and self.chk_auto.isChecked():
            self.reconnect_n += 1
            self.reconnect_at = time.time() + RECONNECT_S
            self.msg(f"{name} terputus: {err}. Menyambung ulang...")
        else:
            self.want_conn = False
            self.reconnect_n = 0
            self.msg(f"{name} terputus: {err}")
        self._set_connected_ui()

    def _send_line(self, text):
        """Kirim satu perintah ke ESP32 (atau ke simulasi di mode --demo)."""
        if self.demo:
            self.demo.command(text)
            return True
        if not self.connected or self.link is None:
            self.msg("Belum terhubung ke ESP32.")
            return False
        try:
            self.link.write(text + "\n")
            return True
        except Exception as e:
            self.link.error = str(e)
            self._handle_lost()
            return False

    def on_send(self):
        if not self.connected:
            return
        try:
            kp, ki, kd, sp = [float(self.ed[k].text().strip().replace(",", "."))
                              for k in ("kp", "ki", "kd", "sp")]
        except ValueError:
            self.set_send_msg("Input tidak valid: isi semua kolom dengan angka.", "#c62828")
            return
        if min(kp, ki, kd) < 0 or max(kp, ki, kd) > 10:
            self.set_send_msg("Kp/Ki/Kd harus 0 sampai 10.", "#c62828")
            return
        lim = self.sp_limit if self.sp_limit is not None else 20.0
        if abs(sp) > lim:
            self.set_send_msg(f"Setpoint melebihi batas +/-{lim:g} deg.", "#c62828")
            return
        if not self._send_line(f"S,{kp:.4f},{ki:.4f},{kd:.4f},{sp:.3f}"):
            return
        self.pending_until = time.time() + ACK_TIMEOUT_S
        self.set_send_msg("Terkirim, menunggu konfirmasi ESP32...", "#b5651d")

    # --------------------------------------------------- balasan dari ESP32
    def handle_line(self, text):
        # Serial Monitor: tampilkan baris mentah (baris P hanya jika dicentang)
        if not text.startswith("P,") or self.chk_mon_p.isChecked():
            self._mon_add(text)
        if text.startswith("P,"):
            self.handle_params(text)
        elif text.startswith("A,"):
            parts = text.split(",", 3)
            cmd = parts[1] if len(parts) > 1 else "?"
            ok = len(parts) > 2 and parts[2] == "OK"
            why = parts[3] if len(parts) > 3 else ""
            if cmd == "S":
                self.pending_until = 0.0
                if ok:
                    self.set_send_msg("Parameter diterima ESP32.", "#2e7d32")
                else:
                    self.set_send_msg(f"DITOLAK ESP32: {why}", "#c62828")
            elif not ok:
                self.msg(f"{cmd} ditolak ESP32: {why}")
        elif text.startswith("#"):
            up = text.upper()
            m = re.match(r"#\s*RESET[ _]REASON:\s*(\w+)", up)
            if m:
                self.reset_reason = m.group(1)
                if self.reset_reason == "BROWNOUT":
                    self.msg("ESP32 reset karena BROWNOUT: tegangan suplai drop "
                             "(cek kapasitor, kabel, dan sumber daya).", )
                elif self.reset_reason in ABNORMAL_RESETS:
                    self.msg(f"ESP32 baru reset: {self.reset_reason}")
                self._update_diag()
            elif "TRIP" in up or "FAULT" in up or "ERROR" in up:
                self.msg(text.lstrip("# ").strip())

    def handle_params(self, text):
        p = text.split(",")
        try:
            if len(p) < 8:
                raise ValueError
            kp, ki, kd, sp, lim = (float(x) for x in p[1:6])
            armed, tripped = int(p[6]) == 1, int(p[7]) == 1
        except ValueError:
            return
        self.params = (kp, ki, kd, sp)
        self.cur["kp"].setText(f"{kp:.4f}")
        self.cur["ki"].setText(f"{ki:.4f}")
        self.cur["kd"].setText(f"{kd:.4f}")
        self.cur["sp"].setText(f"{sp:.2f} deg")
        self.sp_limit = lim
        self.armed, self.tripped = armed, tripped
        if len(p) >= 11:                   # firmware baru: RSSI, jitter loop, heap
            try:
                self.diag = (int(p[8]), int(p[9]), int(p[10]))
            except ValueError:
                self.diag = None
            self._update_diag()
        if not self._filled:               # isi kolom input sekali dengan nilai aktif
            self._filled = True
            for k, v in (("kp", kp), ("ki", ki), ("kd", kd), ("sp", sp)):
                self.ed[k].setText(f"{v:g}")
        self.update_badge()
        self.refresh_arm_button()

    # ----------------------------------------------------------------- loop
    def tick(self):
        samples, lines = [], []
        now = time.time()
        if not self.demo:
            self._service_connection(now)
        if self.demo:
            samples = self.demo.poll()
            lines = self.demo.take_lines()
        elif self.link is not None:
            try:
                while True:
                    samples.append(self.link.q.get_nowait())
            except queue.Empty:
                pass
            try:
                while True:
                    lines.append(self.link.msgq.get_nowait())
            except queue.Empty:
                pass
            if self.connected and not self.link.is_open:
                self._handle_lost()
            elif (self.connected and self._is_tcp()
                  and now - self.link.last_rx > LOST_AFTER_S):
                # WiFi putus / ESP32 reset tanpa menutup soket: tidak ada data sama sekali
                self.link.error = "tidak ada respons dari ESP32 (WiFi putus atau ESP32 reset?)"
                self._handle_lost()
        for ln in lines:
            self.handle_line(ln)
        for s in samples:
            self.ingest(s)
        # Serial Monitor: telemetri T dicuplik (maks 5 baris/detik) kalau dicentang
        if samples and self.chk_mon_t.isChecked() and now - self._mon_last_t >= 0.2:
            self._mon_last_t = now
            ms, ang, gyro, sp, pid, pwm = samples[-1]
            self._mon_add(f"T,{ms:.0f},{ang:.2f},{gyro:.2f},{sp:.2f},{pid:.3f},{pwm:.0f}")
        # ESP32 menjawab (ada laporan P) tapi 4 detik tidak ada telemetri T sama sekali
        if (self.connected and not self.demo and self.params is not None
                and self.last is None and not self._warned_no_t
                and now - self._conn_t0 > 4.0):
            self._warned_no_t = True
            self._mon_add("[GUI] Catatan: ESP32 menjawab, tapi belum ada telemetri T. "
                          + ("Cek TCP_TELEMETRY di firmware." if self._is_tcp()
                             else "Cek SERIAL_TELEMETRY di firmware."))

        # Heartbeat: tanya parameter tiap 2 detik supaya status ARM/TRIP selalu sinkron
        if (self.connected and not self.demo and self.link is not None
                and now - self.last_ping >= HEARTBEAT_S):
            self.last_ping = now
            self._send_line("Q")
        if self.pending_until and now > self.pending_until:
            self.pending_until = 0.0
            self.set_send_msg("Tidak ada konfirmasi dari ESP32. Parameter belum tentu berubah.",
                              "#c62828")

        fresh = bool(self.connected and (time.time() - self.last_rx) < 0.5 and self.last)
        if fresh:
            target = self.sign * self.last[1] + self.offset
        else:
            target = 0.0  # tidak ada data -> stick berdiri lurus
        self.angle_f = self.alpha * self.angle_f + (1 - self.alpha) * target
        self.actor.user_matrix = rotation_about_pivot(self.angle_f, self.rot_axis, self.pivot)

        if fresh:
            _, ang, gyro, sp, pid, pwm = self.last
            pk = (f"{self.link.good} ok / {self.link.bad} error"
                  if self.link else "demo")
            frac = max(-1.0, min(1.0, pwm / self.args.pwm_max))
            hud = (f"Status    : OK\n"
                   f"Angle     : {ang:+7.2f} deg\n"
                   f"Setpoint  : {sp:+7.2f} deg\n"
                   f"Gyro      : {gyro:+7.1f} deg/s\n"
                   f"PID out   : {pid:+7.3f}\n"
                   f"PWM       : {pwm:+5.0f} ({frac * 100:+6.1f}%)\n"
                   f"Motor     : {self._motor_text(pwm)}\n"
                   f"Cek arah  : {self._cek_text(ang, pwm)}\n"
                   f"Bar PWM   : {pwm_bar(frac)}\n"
                   f"Paket     : {pk}")
        else:
            if self.link is not None:
                pk2 = f"{self.link.good} ok / {self.link.bad} error"
            else:
                pk2 = "-"
            hud = ("Status    : NO DATA\nAngle     :       -\nSetpoint  :       -\n"
                   "Gyro      :       -\nPID out   :       -\nPWM       :       -\n"
                   "Motor     : STOP\nCek arah  : -\n"
                   f"Bar PWM   : {pwm_bar(0.0)}\n"
                   f"Paket     : {pk2}")
        self.plotter.add_text(hud, position="upper_left", font_size=9,
                              color="black", name="hud", font="courier")
        self.plotter.render()

        self._update_rec_label()
        if samples and self.T:
            self.update_plots()

    def reset_data(self):
        self.T, self.Y, self.R = [], [], []
        self.G, self.P, self.W = [], [], []
        self.ms0 = None
        self.step_i = 0
        self.step_t = 0.0
        self.step_y0 = 0.0
        self._seg_gains = (None, None, None)
        self.last = None

    def ingest(self, s):
        ms, ang, gyro, sp, pid, pwm = s
        if self.ms0 is None:
            self.ms0 = ms
        t = (ms - self.ms0) / 1000.0
        if self.T and t < self.T[-1] - 0.5:  # ESP32 restart
            self._finalize_step()
            self.boot_no += 1
            self.reset_data()
            self.ms0 = ms
            t = 0.0
        cur_g = self._gains()
        # langkah baru = setpoint berubah ATAU gain berubah
        if (not self.R) or abs(sp - self.R[-1]) > 1e-6 or cur_g != self._seg_gains:
            if self.R:
                self._finalize_step()
            self.step_i = len(self.T)
            self.step_t = t
            self.step_y0 = self.Y[-1] if self.Y else ang
            self._seg_gains = cur_g
        self.T.append(t)
        self.Y.append(ang)
        self.R.append(sp)
        self.G.append(gyro)
        self.P.append(pid)
        self.W.append(pwm)
        self.last = s
        self.last_rx = time.time()
        if self.logger is not None and self.logger.active:
            try:
                self._log_row(t, s)
            except (OSError, ValueError) as e:
                self._log_fail(e)
        if len(self.T) > 40000:
            cut = 10000
            for lst in (self.T, self.Y, self.R, self.G, self.P, self.W):
                del lst[:cut]
            self.step_i = max(0, self.step_i - cut)

    def compute_metrics(self):
        res = dict(ess=None, os=None, ts=None, tp=None)
        n = len(self.T)
        i0 = self.step_i
        if n - i0 < 10:
            return res
        t = np.asarray(self.T[i0:])
        y = np.asarray(self.Y[i0:])
        r = self.R[-1]
        dur = t[-1] - self.step_t
        A = r - self.step_y0

        if dur >= 1.5:  # ESS: rata-rata error 1 detik terakhir
            m = t >= t[-1] - 1.0
            res["ess"] = r - float(np.mean(y[m]))

        if abs(A) >= 2.0:  # OS dan TP hanya bermakna untuk step yang cukup besar
            s = math.copysign(1.0, A)
            k = int(np.argmax(s * y))
            if k < len(y) - 3:
                res["tp"] = float(t[k] - self.step_t)
                res["os"] = max(0.0, float((s * y[k] - s * r) / abs(A) * 100.0))

        band = max(0.02 * abs(A), 0.3)  # pita settling: 2% step atau 0.3 deg
        out = np.nonzero(np.abs(y - r) > band)[0]
        if len(out) == 0:
            res["ts"] = 0.0
        elif out[-1] < len(y) - 1 and dur >= 1.5:
            res["ts"] = float(t[out[-1] + 1] - self.step_t)
        return res

    def _end_session(self):
        lg = self.logger
        if lg is None or not lg.active:
            return
        self._finalize_step()
        rows, steps, path = lg.rows, lg.steps, lg.path
        lg.stop()
        self.msg(f"Sesi disimpan: {os.path.basename(path)} ({rows} baris, {steps} langkah)")
        print(f"[rekam] selesai: {path} ({rows} baris, {steps} langkah)")

    def _log_fail(self, err):
        self.msg(f"Perekaman CSV berhenti: {err}")
        print(f"[rekam] berhenti karena error: {err}")
        if self.logger is not None:
            self.logger.stop()

    def _log_row(self, t, s):
        ms, ang, gyro, sp, pid, pwm = s
        kp, ki, kd = self._gains()
        arah = "STOP" if abs(pwm) < 1 else ("PUSHER" if self._is_pusher(pwm) else "PULLER")
        m = self.live
        self.logger.row([
            self.boot_no, datetime.now().isoformat(timespec="milliseconds"),
            f"{t:.3f}", f"{ms:.0f}", f"{sp:.3f}", f"{ang:.3f}", f"{sp - ang:.3f}",
            f"{gyro:.3f}", f"{pid:.4f}", f"{pwm:.0f}",
            f"{pwm / self.args.pwm_max * 100:.1f}", arah,
            fmt(kp, 4), fmt(ki, 4), fmt(kd, 4),
            fmt(m["ess"], 3), fmt(m["os"], 2), fmt(m["ts"], 3), fmt(m["tp"], 3)])

    def _finalize_step(self):
        """Tulis satu baris ringkasan untuk langkah (setpoint+gain) yang baru selesai."""
        lg = self.logger
        if lg is None or not lg.active:
            return
        n = len(self.T)
        i0 = self.step_i
        if n - i0 < 10:        # terlalu pendek (< ~0,2 detik) untuk berarti
            return
        m = self.compute_metrics()
        y = np.asarray(self.Y[i0:])
        r = np.asarray(self.R[i0:])
        w = np.asarray(self.W[i0:])
        e = r - y
        kp, ki, kd = self._seg_gains
        try:
            lg.summary([
                self.boot_no, lg.steps + 1,
                f"{self.step_t:.3f}", f"{self.T[-1]:.3f}", f"{self.T[-1] - self.step_t:.3f}",
                f"{self.step_y0:.3f}", f"{r[-1]:.3f}",
                fmt(kp, 4), fmt(ki, 4), fmt(kd, 4),
                fmt(m['ess'], 3), fmt(m['os'], 2), fmt(m['ts'], 3), fmt(m['tp'], 3),
                f"{float(np.sqrt(np.mean(e ** 2))):.3f}", f"{float(np.max(np.abs(e))):.3f}",
                f"{float(np.mean(np.abs(w))):.1f}", f"{float(np.max(np.abs(w))):.0f}",
                n - i0])
        except (OSError, ValueError) as err:
            self._log_fail(err)

    def open_folder(self):
        if self.logger is None:
            return
        os.makedirs(self.logger.folder, exist_ok=True)
        QtGui.QDesktopServices.openUrl(QtCore.QUrl.fromLocalFile(self.logger.folder))

    def _build_scene(self, mesh):
        a = self.args
        b = mesh.bounds
        ext = np.array([b[1] - b[0], b[3] - b[2], b[5] - b[4]])
        lo = np.array([b[0], b[2], b[4]])
        ctr = np.array(mesh.center)

        self.up_axis = a.up or "xyz"[int(np.argmax(ext))]
        self.rot_axis = a.axis or "z"
        if self.rot_axis == self.up_axis:
            self.rot_axis = "z" if self.up_axis != "z" else "x"

        if a.pivot is not None:
            self.pivot = np.array(a.pivot, dtype=float) * a.scale
        else:  # default: ujung bawah stick (minimum sepanjang sumbu panjang)
            self.pivot = ctr.copy()
            iu = "xyz".index(self.up_axis)
            self.pivot[iu] = lo[iu]

        print(f"[model] ukuran (x,y,z) = {ext.round(4)}")
        print(f"[model] sumbu tegak = {self.up_axis}, sumbu rotasi = {self.rot_axis}")
        print(f"[model] pivot = {self.pivot.round(4)}")
        print(f"[model] invert = {a.invert}, pos-ccw = {a.pos_ccw}")

        pl = self.plotter
        pl.set_background("white")
        self.actor = pl.add_mesh(mesh, color="lightsteelblue", smooth_shading=True)
        up = np.array(AXIS_VEC[self.up_axis], dtype=float)
        pl.add_mesh(pv.Line(self.pivot, self.pivot + up * mesh.length * 0.6),
                    color="gray", line_width=2)
        pl.add_axes(color="black")

        view_dir = np.array(AXIS_VEC[self.rot_axis], dtype=float)
        pl.camera_position = [tuple(ctr + view_dir * mesh.length * 2.0),
                              tuple(ctr), tuple(up)]
        pl.reset_camera()

    # ------------------------------------------------------- serial monitor
    def _mon_add(self, text):
        """Tambah satu baris (diberi jam) ke Serial Monitor. Saat Pause, ditahan dulu."""
        if not hasattr(self, "mon"):
            return
        line = f"[{datetime.now():%H:%M:%S}] {text}"
        if self._mon_paused:
            self._mon_pending.append(line)
            del self._mon_pending[:-500]
        else:
            self.mon.appendPlainText(line)

    def _mon_toggle_pause(self):
        self._mon_paused = not self._mon_paused
        if self._mon_paused:
            self.btn_mon_pause.setText("Resume")
        else:
            self.btn_mon_pause.setText("Pause")
            for line in self._mon_pending:
                self.mon.appendPlainText(line)
            self._mon_pending = []

    def _mon_clear(self):
        self.mon.clear()
        self._mon_pending = []

    def on_mon_send(self):
        """Kirim perintah mentah ke ESP32 (mis. IP, Q). Balasannya muncul di monitor."""
        text = self.ed_mon.text().strip()
        if not text:
            return
        self.ed_mon.clear()
        if not self.connected:
            self._mon_add("[GUI] Belum terhubung, perintah tidak dikirim.")
            return
        self._mon_add(f"> {text}")
        self._send_line(text)

    def msg(self, text):
        self.statusBar().showMessage(text, 8000)
        self._mon_add("[GUI] " + text)

    def refresh_ports(self):
        self.cmb.clear()
        if list_ports is None:
            return
        for p in list_ports.comports():
            self.cmb.addItem(p.device, p.device)

    def _is_pusher(self, pwm):
        """PWM positif = CW = PUSHER (dorong); PWM negatif = CCW = PULLER (tarik)."""
        return (pwm > 0) == self.pos_cw

    def _motor_text(self, pwm):
        if abs(pwm) < 1:
            return "STOP"
        if self._is_pusher(pwm):
            return "PUSHER (dorong) - CW"
        return "PULLER (tarik) - CCW"

    def _cek_text(self, ang, pwm):
        """Aturan: sudut + (stick maju) harus PUSHER, sudut - (mundur) harus PULLER."""
        if abs(ang) < 2.0 or abs(pwm) < 1:
            return "-"
        return "sesuai" if ((ang > 0) == self._is_pusher(pwm)) else "KEBALIK"

    def update_plots(self):
        t_end = self.T[-1]
        i = bisect_left(self.T, t_end - self.window_s)
        t = np.asarray(self.T[i:])
        y = np.asarray(self.Y[i:])
        r = np.asarray(self.R[i:])
        e = r - y
        self.c_angle.setData(t, y)
        self.c_set.setData(t, r)
        self.c_err.setData(t, e)

        x0 = max(0.0, t_end - self.window_s)
        x1 = max(self.window_s, t_end)
        self.p1.setXRange(x0, x1, padding=0)
        self.p2.setXRange(x0, x1, padding=0)

        lo1, hi1 = float(min(y.min(), r.min())), float(max(y.max(), r.max()))
        pad = max(1.0, 0.1 * (hi1 - lo1))
        lo1, hi1 = lo1 - pad, hi1 + pad
        self.p1.setYRange(lo1, hi1, padding=0)
        lo2, hi2 = float(min(e.min(), 0.0)), float(max(e.max(), 0.0))
        pad = max(0.5, 0.1 * (hi2 - lo2))
        self.p2.setYRange(lo2 - pad, hi2 + pad, padding=0)

        self.live = self.compute_metrics()
        self._update_stats_text(self.live, x0 + 0.01 * self.window_s,
                                hi1 - 0.03 * (hi1 - lo1))

    def _update_stats_text(self, m, x, y):
        def f(v, fmt_):
            return "-" if v is None else fmt_.format(v)
        txt = (f"ESS : {f(m['ess'], '{:+.2f} deg')}\n"
               f"OS  : {f(m['os'], '{:.1f} %')}\n"
               f"TS  : {f(m['ts'], '{:.2f} s')}\n"
               f"TP  : {f(m['tp'], '{:.2f} s')}")
        self.stats.setText(txt)
        self.stats.setPos(x, y)

    def closeEvent(self, ev):
        self.timer.stop()
        self._end_session()
        for lk in (self.serial_link, self.tcp_link):
            if lk is not None:
                lk.close()
        try:
            self.plotter.close()
        except Exception:
            pass
        super().closeEvent(ev)


# ---------------------------------------------------------------------------
def main():
    here = os.path.dirname(os.path.abspath(__file__))
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", default=os.path.join(here, "3Dmodel", "a-final-design.obj"))
    ap.add_argument("--baud", type=int, default=115200, help="baud rate mode USB Serial")
    ap.add_argument("--mode", choices=["serial", "tcp"], default="serial",
                    help="mode koneksi awal (bisa diganti di GUI)")
    ap.add_argument("--host", default="",
                    help="IP ESP32 untuk mode WiFi, mis. 192.168.1.50 atau 192.168.1.50:3333")
    ap.add_argument("--up", choices=["x", "y", "z"],
                    help="sumbu panjang/tegak model (default: otomatis)")
    ap.add_argument("--axis", choices=["x", "y", "z"],
                    help="sumbu rotasi (pivot) model (default: z)")
    ap.add_argument("--pivot", type=float, nargs=3, metavar=("X", "Y", "Z"),
                    help="posisi pivot di koordinat OBJ (default: ujung bawah stick)")
    ap.add_argument("--scale", type=float, default=1.0)
    ap.add_argument("--invert", action=argparse.BooleanOptionalAction, default=True,
                    help="balik arah rotasi model (default AKTIF; matikan dengan --no-invert)")
    ap.add_argument("--offset", type=float, default=0.0, help="offset sudut visual (deg)")
    ap.add_argument("--smooth", type=float, default=0.0, help="0..0.95")
    ap.add_argument("--window", type=float, default=20.0, help="lebar grafik (detik)")
    ap.add_argument("--demo", action="store_true", help="data simulasi tanpa ESP32")
    ap.add_argument("--pos-ccw", action="store_true",
                    help="PWM positif = CCW/puller (default: PWM positif = CW/pusher)")
    ap.add_argument("--pwm-max", type=float, default=1023.0,
                    help="nilai PWM maksimum di firmware (default 1023 = 10 bit)")
    g = ap.add_argument_group("perekaman CSV")
    g.add_argument("--no-log", action="store_true", help="matikan perekaman CSV")
    g.add_argument("--log-dir", default=os.path.join(here, "data_sesi"),
                   help="folder file CSV (default: data_sesi di sebelah skrip)")
    g.add_argument("--csv-sep", default=",",
                   help='pemisah kolom CSV (default ","; pakai ";" untuk Excel locale Indonesia)')
    args = ap.parse_args()

    if not os.path.isfile(args.model):
        raise SystemExit(f"File model tidak ditemukan: {args.model}")

    mesh = pv.read(args.model)
    if args.scale != 1.0:
        mesh = mesh.scale([args.scale] * 3, inplace=False)

    app = QtWidgets.QApplication(sys.argv)
    apply_light_theme(app)
    win = MainWindow(args, mesh)
    win.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()