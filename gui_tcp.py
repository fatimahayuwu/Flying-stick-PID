"""
Flying Stick - GUI WiFi TCP (ARM / DISARM + kirim PID)

Topologi:  GUI Python (TCP client)  <--WiFi-->  ESP32-C3 (TCP server, port 3333)

Aturan:
  - Alat mati sampai tombol ARM ditekan. DISARM mematikan alat sampai ARM lagi.
  - Nilai Kp/Ki/Kd/Setpoint baru HANYA masuk ke ESP32 saat tombol Kirim ditekan.
  - "Parameter aktif" hanya berubah berdasarkan laporan dari ESP32 (bukan dari isian GUI).

Install:   pip install PySide6
Jalankan:  python flying_stick_tcp_gui.py

Protokol (teks per baris):
  PC -> ESP32 : S,kp,ki,kd,sp | ARM | DISARM | Q
  ESP32 -> PC : P,kp,ki,kd,sp,sp_limit,armed,tripped
                A,<perintah>,OK | A,<perintah>,ERR,<alasan>
                # teks debug
"""
"""
IP Pino Es Cup : 10.235.247.82 // 10.127.90.82
IP Aneh Tapi Sayang :  
"""
import os
import queue
import socket
import sys
import threading
import time
from datetime import datetime

from PySide6 import QtCore, QtGui, QtWidgets

LAST_IP_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "last_ip.txt")
TCP_PORT = 3333
UDP_PORT = 3334
HEARTBEAT_S = 2.0      # GUI menanyakan parameter (Q) tiap 2 detik sebagai deteksi koneksi
LOST_AFTER_S = 7.0     # tidak ada data sama sekali selama ini -> dianggap putus
ACK_TIMEOUT_S = 3.0


# ---------------------------------------------------------------------------
# Transport TCP (thread terpisah; GUI tidak pernah menunggu socket)
# ---------------------------------------------------------------------------
class TcpLink:
    """Satu objek = satu percobaan koneksi. Event masuk lewat self.q:
       ("connected", None) | ("failed", err) | ("lost", err) | ("line", teks)"""

    def __init__(self, host, port):
        self.host, self.port = host, port
        self.q = queue.SimpleQueue()
        self.stop_evt = threading.Event()
        self.wlock = threading.Lock()
        self.sock = None
        self.thread = threading.Thread(target=self._run, daemon=True)

    def start(self):
        self.thread.start()

    def close(self):
        self.stop_evt.set()
        s = self.sock
        if s is not None:
            try:
                s.shutdown(socket.SHUT_RDWR)   # membangunkan recv() yang sedang menunggu
            except OSError:
                pass
            try:
                s.close()
            except OSError:
                pass

    def send(self, text):
        s = self.sock
        if s is None:
            return False
        try:
            with self.wlock:
                s.sendall(text.encode("ascii"))
            return True
        except OSError:
            return False

    def _run(self):
        try:
            s = socket.create_connection((self.host, self.port), timeout=3.0)
        except OSError as e:
            if not self.stop_evt.is_set():
                self.q.put(("failed", str(e)))
            return
        if self.stop_evt.is_set():
            s.close()
            return
        s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        s.settimeout(0.5)
        self.sock = s
        self.q.put(("connected", None))

        buf = b""
        while not self.stop_evt.is_set():
            try:
                data = s.recv(1024)
            except socket.timeout:
                continue
            except OSError as e:
                if not self.stop_evt.is_set():
                    self.q.put(("lost", str(e)))
                break
            if not data:
                if not self.stop_evt.is_set():
                    self.q.put(("lost", "ESP32 menutup koneksi"))
                break
            buf += data
            # Parser tahan terhadap data terpotong / beberapa baris sekaligus
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                text = line.decode("ascii", errors="ignore").strip()
                if text:
                    self.q.put(("line", text))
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


# ---------------------------------------------------------------------------
# Tema
# ---------------------------------------------------------------------------
QSS = """
QWidget { background: #f5f6f8; color: #1e1e1e; font-size: 13px; }
QGroupBox { border: 1px solid #c9ccd3; border-radius: 6px; margin-top: 12px; padding: 10px 8px 8px 8px;
            font-weight: bold; }
QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 4px; }
QLabel { background: transparent; }
QLineEdit, QComboBox, QPlainTextEdit { background: #ffffff; border: 1px solid #b8bcc4;
            border-radius: 4px; padding: 3px 6px; }
QLineEdit:focus, QComboBox:focus { border: 1px solid #1f5fbf; }
QPushButton { background: #ffffff; border: 1px solid #b8bcc4; border-radius: 4px; padding: 5px 12px; }
QPushButton:hover { background: #e8ecf3; }
QPushButton:disabled { color: #9a9ea6; background: #eceef2; }
"""


def btn_style(bg, hover, border):
    return (f"QPushButton{{background:{bg};color:white;font-weight:bold;border:1px solid {border};"
            f"padding:8px 14px;}}QPushButton:hover{{background:{hover};}}"
            "QPushButton:disabled{background:#c8ccd2;color:#f0f0f0;border:1px solid #b8bcc4;}")


# ---------------------------------------------------------------------------
# Jendela utama
# ---------------------------------------------------------------------------
class MainWindow(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Flying Stick - WiFi TCP Controller")

        self.state = "disc"          # disc | connecting | conn
        self.link = None
        self.host_shown = ""
        self.armed = None            # None = belum tahu (belum ada laporan ESP32)
        self.tripped = None
        self.sp_limit = None
        self.pending_until = 0.0     # menunggu ACK perintah S
        self.last_rx = 0.0
        self.last_ping = 0.0
        self._filled = False         # isian PID diisi sekali dari laporan pertama ESP32
        self.disc_q = queue.SimpleQueue()
        self.discovering = False

        self._build_ui()
        self.set_state("disc")
        self.update_badge()

        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(50)

    # -------------------------------------------------------------- UI
    def _build_ui(self):
        central = QtWidgets.QWidget()
        self.setCentralWidget(central)
        root = QtWidgets.QHBoxLayout(central)

        # ===== Sidebar =====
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
        self.cmb_mode.addItem("WiFi TCP")
        self.cmb_mode.setToolTip("Mode USB Serial menyusul di tahap berikutnya.")
        row.addWidget(self.cmb_mode, 1)
        gl.addLayout(row)
        row = QtWidgets.QHBoxLayout()
        row.addWidget(QtWidgets.QLabel("IP:"))
        self.cmb_host = QtWidgets.QComboBox()
        self.cmb_host.setEditable(True)
        last = load_last_ip()
        if last:
            self.cmb_host.addItem(last)
        self.cmb_host.lineEdit().setPlaceholderText("contoh: 192.168.43.100")
        self.cmb_host.setToolTip("Isi IP ESP32 (lihat Serial Monitor Arduino) atau tekan Refresh.")
        row.addWidget(self.cmb_host, 1)
        gl.addLayout(row)
        row = QtWidgets.QHBoxLayout()
        self.btn_refresh = QtWidgets.QPushButton("Refresh")
        self.btn_refresh.clicked.connect(self.on_refresh)
        row.addWidget(self.btn_refresh)
        self.btn_conn = QtWidgets.QPushButton("Connect")
        self.btn_conn.clicked.connect(self.on_conn_click)
        row.addWidget(self.btn_conn)
        gl.addLayout(row)
        sl.addWidget(g)

        # --- ARM / DISARM ---
        g = QtWidgets.QGroupBox("Kontrol Alat")
        gl = QtWidgets.QHBoxLayout(g)
        self.btn_arm = QtWidgets.QPushButton("ARM")
        self.btn_arm.setStyleSheet(btn_style("#2e7d32", "#3b9140", "#1b5e20"))
        self.btn_arm.clicked.connect(lambda: self.send_cmd("ARM", "ARM"))
        gl.addWidget(self.btn_arm)
        self.btn_disarm = QtWidgets.QPushButton("DISARM")
        self.btn_disarm.setStyleSheet(btn_style("#c62828", "#d84040", "#8e0000"))
        self.btn_disarm.clicked.connect(lambda: self.send_cmd("DISARM", "DISARM"))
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
        sl.addStretch(1)
        root.addWidget(side)

        # ===== Main =====
        main = QtWidgets.QVBoxLayout()
        title = QtWidgets.QLabel("Flying Stick")
        title.setStyleSheet("font-size:22px; font-weight:bold;")
        main.addWidget(title)

        self.badge = QtWidgets.QLabel("-")
        self.badge.setAlignment(QtCore.Qt.AlignCenter)
        self.badge.setMinimumHeight(130)
        main.addWidget(self.badge)

        self.lbl_note = QtWidgets.QLabel(
            "Mode WiFi TCP: monitoring real-time (3D, grafik, telemetry, logging) tidak tersedia "
            "karena ESP32 tidak mampu mengirim data real-time lewat wireless. "
            "Hanya kirim/lihat parameter PID dan ARM/DISARM. Gunakan USB Serial untuk monitoring.")
        self.lbl_note.setWordWrap(True)
        self.lbl_note.setStyleSheet("background:#fff4d6; border:1px solid #e0b84c; border-radius:4px; padding:8px;")
        main.addWidget(self.lbl_note)

        hdr = QtWidgets.QHBoxLayout()
        hdr.addWidget(QtWidgets.QLabel("Log kejadian"))
        hdr.addStretch(1)
        b = QtWidgets.QPushButton("Clear")
        b.clicked.connect(lambda: self.log_box.clear())
        hdr.addWidget(b)
        main.addLayout(hdr)
        self.log_box = QtWidgets.QPlainTextEdit()
        self.log_box.setReadOnly(True)
        self.log_box.setMaximumBlockCount(500)
        self.log_box.setFont(QtGui.QFont("Consolas", 9))
        main.addWidget(self.log_box, 1)
        root.addLayout(main, 1)
        self.resize(980, 640)

    # ------------------------------------------------------------ util
    def log(self, text):
        self.log_box.appendPlainText(f"[{datetime.now():%H:%M:%S}] {text}")

    def set_send_msg(self, text, color="#1e1e1e"):
        self.lbl_send.setText(text)
        self.lbl_send.setStyleSheet(f"color:{color}; font-weight:bold;")

    def set_state(self, s):
        self.state = s
        conn = (s == "conn")
        if s == "conn":
            self.lbl_status.setText(f"Connected via TCP ({self.host_shown})")
            self.lbl_status.setStyleSheet("color:#2e7d32; font-weight:bold;")
            self.btn_conn.setText("Disconnect")
        elif s == "connecting":
            self.lbl_status.setText("Connecting...")
            self.lbl_status.setStyleSheet("color:#b5651d; font-weight:bold;")
            self.btn_conn.setText("Batal")
        else:
            self.lbl_status.setText("Disconnected")
            self.lbl_status.setStyleSheet("color:#c62828; font-weight:bold;")
            self.btn_conn.setText("Connect")
        self.cmb_host.setEnabled(s == "disc")
        self.btn_refresh.setEnabled(s == "disc" and not self.discovering)
        self.btn_send.setEnabled(conn)
        self.btn_disarm.setEnabled(conn)
        self.refresh_arm_button()

    def refresh_arm_button(self):
        self.btn_arm.setEnabled(self.state == "conn" and self.armed is not True)

    def update_badge(self):
        if self.state != "conn" or self.armed is None:
            txt, bg = "TIDAK TERHUBUNG", "#8a8f98"
        elif self.tripped:
            txt, bg = "TRIPPED\nMotor mati (aman). Tekan ARM untuk mengaktifkan lagi", "#e65100"
        elif self.armed:
            txt, bg = "ARMED\nPID aktif", "#2e7d32"
        else:
            txt, bg = "DISARMED\nMotor mati", "#c62828"
        self.badge.setText(txt)
        self.badge.setStyleSheet(
            f"background:{bg}; color:white; font-size:24px; font-weight:bold; border-radius:8px;")

    def clear_params(self):
        for v in self.cur.values():
            v.setText("-")
        self.armed = self.tripped = self.sp_limit = None
        self.update_badge()

    # -------------------------------------------------------- handlers
    def on_refresh(self):
        if self.discovering:
            return
        self.discovering = True
        self.btn_refresh.setEnabled(False)
        self.btn_refresh.setText("Mencari...")
        threading.Thread(target=discover, args=(self.disc_q,), daemon=True).start()

    def on_conn_click(self):
        if self.state == "disc":
            host = self.cmb_host.currentText().strip()
            if not host:
                self.statusBar().showMessage("Isi alamat IP ESP32 dulu.", 5000)
                return
            port = TCP_PORT
            if ":" in host:
                host, _, p = host.rpartition(":")
                try:
                    port = int(p)
                except ValueError:
                    self.statusBar().showMessage("Port tidak valid.", 5000)
                    return
            self.host_shown = host
            self.link = TcpLink(host, port)
            self.link.start()
            self.set_state("connecting")
            self.log(f"Menghubungkan ke {host}:{port} ...")
        else:
            self.disconnect("Diputus oleh pengguna")

    def disconnect(self, why):
        if self.link is not None:
            self.link.close()
            self.link = None
        self.pending_until = 0.0
        self.set_send_msg("")
        self.clear_params()
        self.set_state("disc")
        self.log(why)

    def send_cmd(self, text, name):
        if self.state != "conn" or self.link is None:
            return
        if not self.link.send(text + "\n"):
            self.disconnect("Gagal mengirim, koneksi terputus")
            return
        self.log(f"Kirim: {text}")

    def on_send(self):
        if self.state != "conn":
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
        if self.sp_limit is not None and abs(sp) > self.sp_limit:
            self.set_send_msg(f"Setpoint melebihi batas +/-{self.sp_limit:g} deg.", "#c62828")
            return
        cmd = f"S,{kp:.4f},{ki:.4f},{kd:.4f},{sp:.3f}"
        if not self.link.send(cmd + "\n"):
            self.disconnect("Gagal mengirim, koneksi terputus")
            return
        self.pending_until = time.time() + ACK_TIMEOUT_S
        self.set_send_msg("Terkirim, menunggu konfirmasi ESP32...", "#b5651d")
        self.log(f"Kirim: {cmd}")

    # ---------------------------------------------------------- events
    def handle_line(self, text):
        self.last_rx = time.time()
        if text.startswith("P,"):
            self.handle_params(text)
        elif text.startswith("A,"):
            parts = text.split(",", 3)
            cmd = parts[1] if len(parts) > 1 else "?"
            ok = len(parts) > 2 and parts[2] == "OK"
            why = parts[3] if len(parts) > 3 else ""
            self.log(f"ESP32: {cmd} {'OK' if ok else 'DITOLAK: ' + why}")
            if cmd == "S":
                self.pending_until = 0.0
                if ok:
                    self.set_send_msg("Parameter diterima ESP32.", "#2e7d32")
                else:
                    self.set_send_msg(f"DITOLAK ESP32: {why}", "#c62828")
            elif not ok:
                self.statusBar().showMessage(f"{cmd} ditolak ESP32: {why}", 8000)
        elif text.startswith("#"):
            self.log(text)
        else:
            self.log(text)

    def handle_params(self, text):
        p = text.split(",")
        try:
            if len(p) < 8:
                raise ValueError
            kp, ki, kd, sp, lim = (float(x) for x in p[1:6])
            armed, tripped = int(p[6]) == 1, int(p[7]) == 1
        except ValueError:
            self.log(f"Laporan tidak valid: {text}")
            return
        self.cur["kp"].setText(f"{kp:.4f}")
        self.cur["ki"].setText(f"{ki:.4f}")
        self.cur["kd"].setText(f"{kd:.4f}")
        self.cur["sp"].setText(f"{sp:.2f} deg")
        self.sp_limit = lim
        if (armed, tripped) != (self.armed, self.tripped):
            self.log(f"Status ESP32: {'TRIPPED' if tripped else ('ARMED' if armed else 'DISARMED')}")
        self.armed, self.tripped = armed, tripped
        if not self._filled:           # isi kolom input sekali dengan nilai aktif
            self._filled = True
            for k, v in (("kp", kp), ("ki", ki), ("kd", kd), ("sp", sp)):
                self.ed[k].setText(f"{v:g}")
        self.update_badge()
        self.refresh_arm_button()

    def on_event(self, kind, val):
        now = time.time()
        if kind == "connected":
            self.last_rx = self.last_ping = now
            self._filled = False
            self.set_state("conn")
            save_last_ip(self.host_shown)
            self.log("Terhubung.")
            self.link.send("Q\n")
        elif kind == "failed":
            self.log(f"Gagal terhubung: {val}")
            if "getaddrinfo" in str(val):
                self.log("Alamat tidak valid. Isi IP berupa angka (lihat Serial Monitor Arduino).")
            self.statusBar().showMessage(f"Gagal terhubung ke {self.host_shown}: {val}", 8000)
            if self.link is not None:
                self.link.close()
                self.link = None
            self.set_state("disc")
        elif kind == "lost":
            self.disconnect(f"Koneksi terputus: {val}")
        elif kind == "line":
            self.handle_line(val)

    def tick(self):
        link = self.link
        if link is not None:
            while self.link is link:
                try:
                    kind, val = link.q.get_nowait()
                except queue.Empty:
                    break
                self.on_event(kind, val)

        now = time.time()
        if self.state == "conn" and self.link is not None:
            if now - self.last_ping >= HEARTBEAT_S:
                self.last_ping = now
                self.link.send("Q\n")
            if now - self.last_rx > LOST_AFTER_S:
                self.disconnect("Tidak ada respons dari ESP32 (WiFi putus?)")
        if self.pending_until and now > self.pending_until:
            self.pending_until = 0.0
            self.set_send_msg("Tidak ada konfirmasi dari ESP32. Parameter belum tentu berubah.", "#c62828")

        try:
            ips, err = self.disc_q.get_nowait()
        except queue.Empty:
            pass
        else:
            self.discovering = False
            self.btn_refresh.setText("Refresh")
            self.btn_refresh.setEnabled(self.state == "disc")
            if err:
                self.log(f"Refresh gagal: {err}")
            elif ips:
                self.cmb_host.clear()
                for ip in ips:
                    self.cmb_host.addItem(ip)
                self.cmb_host.setCurrentIndex(0)
                self.log(f"Ditemukan: {', '.join(ips)}")
            else:
                self.log("Tidak ada ESP32 ditemukan. Isi IP manual (lihat Serial Monitor Arduino) "
                         "dan cek firewall UDP 3334.")

    def closeEvent(self, ev):
        self.timer.stop()
        if self.link is not None:
            self.link.close()
        super().closeEvent(ev)


def main():
    app = QtWidgets.QApplication(sys.argv)
    app.setStyle("Fusion")
    app.setStyleSheet(QSS)
    win = MainWindow()
    win.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()