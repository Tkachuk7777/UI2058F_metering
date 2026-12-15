#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ui2058_gui.py — графический интерфейс для UI2058.
Поддержка RS-485 (COM/USB) и Ethernet (Moxa NPort).
Версия с расширенной диагностикой.
"""

import sys, time, struct, csv, os, select, re, threading, queue
import numpy as np
import tkinter as tk
from tkinter import ttk, filedialog, messagebox

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    print("нужен pyserial: pip install pyserial"); sys.exit(1)


# ─────────── папка для отчётов ───────────
REPORT_DIR = "report"

def ensure_report_dir() -> str:
    os.makedirs(REPORT_DIR, exist_ok=True)
    return REPORT_DIR


# ══════════════════════════════════════════════════════════════
#  1. КАНАЛ СВЯЗИ (Serial / TCP-Moxa)
# ══════════════════════════════════════════════════════════════

class TcpSerial:
    """Обёртка над socket с API как у pyserial.Serial."""
    def __init__(self, host, port, timeout=2.0): # Увеличен таймаут по умолчанию
        import socket
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.sock.settimeout(timeout)
        self.sock.connect((host, port))
        try:
            self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        except Exception:
            pass
        self._buf = bytearray()
        self._timeout = timeout

    @property
    def in_waiting(self):
        try:
            r, _, _ = select.select([self.sock], [], [], 0)
        except Exception:
            return len(self._buf)
        if r:
            try:
                data = self.sock.recv(65536)
                if data:
                    self._buf += data
            except Exception:
                pass
        return len(self._buf)

    def read(self, n=1):
        if not self._buf:
            return b''
        data = bytes(self._buf[:n])
        del self._buf[:n]
        return data

    def write(self, b):
        self.sock.sendall(b)
        return len(b)

    def flush(self):
        pass

    def reset_input_buffer(self):
        end = time.time() + 0.3 # Увеличено время сброса буфера
        while time.time() < end:
            try:
                r, _, _ = select.select([self.sock], [], [], 0.02)
            except Exception:
                break
            if r:
                try:
                    self.sock.recv(65536)
                except Exception:
                    break
        self._buf.clear()

    def close(self):
        try:
            self.sock.close()
        except Exception:
            pass


# ══════════════════════════════════════════════════════════════
#  2. ОБМЕН, ПАРСИНГ, FFT, ФАЗЫ
# ══════════════════════════════════════════════════════════════

def drain(ser, ms=800): # Увеличен таймаут ожидания для TCP
    t0 = time.time(); buf = bytearray()
    while (time.time() - t0) * 1000 < ms:
        n = ser.in_waiting
        if n:
            buf += ser.read(n)
        else:
            time.sleep(0.005)
    return bytes(buf)


def cmd(ser, b, ms=800):
    ser.write(b); ser.flush()
    return drain(ser, ms)


def as_i16(data, off=0):
    raw = data[off:]
    n = len(raw) - (len(raw) % 2)
    if n < 2:
        return np.array([], dtype=float)
    return np.frombuffer(raw[:n], dtype='<i2').astype(float)


def safe_resample(sig, n=256):
    s = np.asarray(sig, dtype=float).flatten()
    if len(s) >= n: return s[:n].copy()
    if len(s) == 0: return np.zeros(n)
    return np.tile(s, (n + len(s) - 1) // len(s))[:n]


def _is_M(v5):
    return (3 < v5[0] < 500 and 0.0001 < v5[1] < 10 and
            -5000 < v5[2] < 5000 and -1.5 <= v5[3] <= 1.5 and
            40 < v5[4] < 70)


def find_M(data):
    for off in range(0, len(data) - 20 + 1):
        try:
            v5 = struct.unpack_from('<5f', data, off)
        except Exception:
            continue
        if _is_M(v5):
            try:
                return off, struct.unpack_from('<15f', data, off)
            except Exception:
                return off, v5 + (0.0,) * 10
    return None, None


def find_M_in_chunks(chunks):
    for i, c in enumerate(chunks):
        if len(c) > 520:
            off, v = find_M(c)
            if v is not None: return i, off, v
    for i, c in enumerate(chunks):
        off, v = find_M(c)
        if v is not None: return i, off, v
    return None, None, None


def harmonics(sig, nh=40):
    x = np.asarray(sig, dtype=float).flatten()
    if len(x) < 32:
        return np.zeros(nh)
    dc = abs(float(np.mean(x)))
    xc = x - x.mean()
    n = len(xc)
    a = np.abs(np.fft.rfft(xc, n=n)) * np.sqrt(2.0) / n
    result = np.zeros(nh)
    result[0] = dc
    result[1:] = a[1:nh]
    return result


def collect_signals(chunks, skip_chunk=None):
    out = []
    for i, c in enumerate(chunks):
        if i == skip_chunk or len(c) < 400:
            continue
        for off in range(0, min(10, len(c) - 400)):
            sig = as_i16(c, off)
            if len(sig) < 200: continue
            ptp = float(np.ptp(sig))
            if ptp < 200 or ptp > 5000: continue
            a = harmonics(sig)
            if a[1] < 1e-9: continue
            thd = float(np.sqrt(np.sum(a[2:]**2)) / a[1] * 100)
            if thd > 60: continue
            rms = float(np.sqrt(np.mean(sig**2)))
            if rms < 100: continue
            out.append({'chunk': i, 'off': off, 'sig': sig, 'amp': a,
                        'thd': thd, 'rms': rms, 'ptp': ptp})
    out.sort(key=lambda w: (w['chunk'], w['off']))
    uniq = []
    for w in out:
        if not any(u['chunk'] == w['chunk'] and abs(u['off'] - w['off']) <= 3
                   for u in uniq):
            uniq.append(w)
    return uniq


def zero_cross(u, n=256):
    u = np.asarray(u, dtype=float)[:n]
    for k in range(n - 1):
        if u[k] <= 0 and u[k + 1] > 0:
            d = u[k] - u[k + 1]
            return k + (u[k] / d if abs(d) > 1e-12 else 0.0)
    return 0.0


def phase_ui2058(i_sig, n=256, pct=5.0):
    i = safe_resample(i_sig, n) - safe_resample(i_sig, n).mean()
    pk = float(np.max(i))
    if pk <= 0: return 0.0, 90.0, 180.0
    above = i > pk * pct / 100.0
    if not above.any(): return 0.0, 90.0, 180.0
    d = np.diff(above.astype(int))
    starts = list(np.where(d == 1)[0])
    ends   = list(np.where(d == -1)[0])
    if above[0] and (not starts or starts[0] > 0): starts = [0] + starts
    if above[-1] and (not ends or ends[-1] < n - 1): ends = ends + [n - 1]
    if not starts or not ends: return 0.0, 90.0, 180.0
    z0 = int(starts[0])
    beg = (z0 * 360.0 / n) % 360
    end = 180.0
    return beg, (beg + end) / 2.0, end


def read_packet(ser):
    chunks = []
    for _ in range(15):
        d = cmd(ser, b'\x21', 700) # Увеличен таймаут
        if not d: 
            break
        chunks.append(d)
        # Убрано строгое условие len(d) < 80, чтобы собирать пакеты частями
        if len(d) < 10: 
            break
    return chunks


def measure(ser, logger_func=None):
    """
    Выполняет измерение. 
    logger_func - функция для вывода отладочной информации.
    """
    def log(msg):
        if logger_func:
            logger_func(msg)

    for attempt in range(5):
        cmd(ser, b'\x3f', 200)
        cmd(ser, b'\x32', 200)
        time.sleep(0.15)
        
        chunks = read_packet(ser)
        log(f"[DBG] Попытка {attempt+1}: чанков={len(chunks)}, размеры={[len(c) for c in chunks]}")
        
        if not chunks: 
            continue
            
        M_ci, Moff, M = find_M_in_chunks(chunks)
        log(f"[DBG] Структура M: индекс={M_ci}, offset={Moff}, данные={M}")
        
        if M is None: 
            continue
            
        sigs = collect_signals(chunks, skip_chunk=M_ci)
        log(f"[DBG] Найдено сигналов: {len(sigs)}")
        
        if not sigs: 
            continue

        U = min(sigs, key=lambda w: w['thd'])
        others = [w for w in sigs if w is not U]
        I = max(others, key=lambda w: w['thd']) if others else U

        scale = M[1] / (I['rms'] + 1e-12)
        amps = I['amp'] * scale
        i1 = abs(amps[1]) + 1e-12
        thdi = float(np.sqrt(np.sum(amps[2:]**2)) / i1 * 100)

        u = safe_resample(U['sig'], 256); u = u - u.mean()
        v0 = zero_cross(u, 256); sh = int(v0); fr = v0 - sh
        i_sh = np.roll(safe_resample(I['sig'], 256), -sh)
        if fr > 1e-6:
            xs = np.arange(256)
            i_sh = np.interp(xs + fr, xs, i_sh)
        beg, peak, end = phase_ui2058(i_sh)

        return {'urms': M[0], 'irms': M[1], 'p': M[2], 'pf': M[3],
                'freq': M[4], 'amps': amps, 'i1': i1, 'thdi': thdi,
                'beg': beg, 'peak': peak, 'end': end}
                
    return None


# ══════════════════════════════════════════════════════════════
#  3. CSV / XLSX
# ══════════════════════════════════════════════════════════════

def build_header():
    cols = ["n", "Urms_V", "Irms_A", "P_W", "PF", "Freq_Hz",
            "I_THD_%", "Beg_deg", "Peak_deg", "End_deg"]
    for h in range(40): cols.append(f"mA_W_h{h}")
    for h in range(40): cols.append(f"Current_A_h{h}")
    for h in range(40): cols.append(f"Current_pct_h{h}")
    return cols


def build_row(n, r):
    amps = r['amps']; p = r['p']; i1 = r['i1']
    ma_w  = amps * 1000.0 / (p if abs(p) > 0.05 else 1.0)
    i_pct = amps / i1 * 100.0

    row = [n,
           round(r['urms'], 4), round(r['irms'], 5), round(r['p'], 4),
           round(r['pf'], 5), round(r['freq'], 4), round(r['thdi'], 3),
           round(r['beg'], 2), round(r['peak'], 2), round(r['end'], 2)]
    for h in range(40): row.append(round(float(ma_w[h]), 5))
    for h in range(40): row.append(round(float(amps[h]), 7))
    for h in range(40): row.append(round(float(i_pct[h]), 4))
    return row


def save_csv(path, rows):
    ensure_report_dir()
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f, delimiter=";")
        w.writerow(build_header())
        for r in rows:
            w.writerow(r)


def save_xlsx(path, rows):
    try:
        from openpyxl import Workbook
    except ImportError:
        return False, "openpyxl не установлен (pip install openpyxl)"
    ensure_report_dir()
    wb = Workbook()
    ws = wb.active
    ws.title = "measurements"
    ws.append(build_header())
    for r in rows:
        ws.append(r)
    wb.save(path)
    return True, ""


# ══════════════════════════════════════════════════════════════
#  4. GUI
# ══════════════════════════════════════════════════════════════

class App(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("UI2058 — измерение гармоник (Debug)")
        self.geometry("1180x780")
        self.minsize(900, 600)

        ensure_report_dir()

        self.ser = None
        self.worker = None
        self.stop_flag = threading.Event()
        self.q = queue.Queue()
        self.rows = []
        self.last_r = None
        self.count = 0

        self._build_ui()
        self.after(100, self._pump)

    # ─────────────── UI ───────────────

    def _build_ui(self):
        pad = {"padx": 6, "pady": 4}

        # --- Подключение ------------------------------------------------
        frm_conn = ttk.LabelFrame(self, text="Подключение")
        frm_conn.pack(fill="x", **pad)

        self.conn_type = tk.StringVar(value="serial")
        ttk.Radiobutton(frm_conn, text="RS-485 (COM / USB)",
                        variable=self.conn_type, value="serial",
                        command=self._on_conn_change
                        ).grid(row=0, column=0, sticky="w", padx=6, pady=2)
        ttk.Radiobutton(frm_conn, text="Ethernet (Moxa NPort)",
                        variable=self.conn_type, value="tcp",
                        command=self._on_conn_change
                        ).grid(row=1, column=0, sticky="w", padx=6, pady=2)

        # Serial row
        self.lbl_com = ttk.Label(frm_conn, text="COM-порт:")
        self.lbl_com.grid(row=0, column=1, sticky="e", padx=4)
        self.cmb_com = ttk.Combobox(frm_conn, width=14)
        self.cmb_com.grid(row=0, column=2, sticky="w")
        self.btn_refresh = ttk.Button(frm_conn, text="Обновить",
                                      command=self._refresh_ports, width=10)
        self.btn_refresh.grid(row=0, column=3, padx=4)
        self.lbl_baud = ttk.Label(frm_conn, text="Baud:")
        self.lbl_baud.grid(row=0, column=4, sticky="e", padx=4)
        self.ent_baud = ttk.Entry(frm_conn, width=8)
        self.ent_baud.insert(0, "19200")
        self.ent_baud.grid(row=0, column=5, sticky="w")

        # TCP row
        self.lbl_ip = ttk.Label(frm_conn, text="IP / host:")
        self.lbl_ip.grid(row=1, column=1, sticky="e", padx=4)
        self.ent_ip = ttk.Entry(frm_conn, width=16)
        self.ent_ip.insert(0, "172.16.8.145")
        self.ent_ip.grid(row=1, column=2, sticky="w")
        self.lbl_tport = ttk.Label(frm_conn, text="TCP-порт:")
        self.lbl_tport.grid(row=1, column=3, sticky="e", padx=4)
        self.ent_tport = ttk.Entry(frm_conn, width=8)
        self.ent_tport.insert(0, "4001")
        self.ent_tport.grid(row=1, column=4, sticky="w")
        self.lbl_tport_hint = ttk.Label(
            frm_conn, text="(обычно 4001 или 61000)", foreground="#666")
        self.lbl_tport_hint.grid(row=1, column=5, sticky="w")

        # Кнопки + статус
        self.btn_connect = ttk.Button(frm_conn, text="Подключить",
                                      command=self._on_connect)
        self.btn_connect.grid(row=2, column=0, padx=6, pady=6, sticky="w")
        self.btn_disconnect = ttk.Button(frm_conn, text="Отключить",
                                         command=self._on_disconnect,
                                         state="disabled")
        self.btn_disconnect.grid(row=2, column=1, padx=6, pady=6, sticky="w")
        self.lbl_status = ttk.Label(frm_conn, text="Статус: не подключено",
                                    foreground="#a00")
        self.lbl_status.grid(row=2, column=2, columnspan=4, sticky="w", padx=10)

        # --- Тест -------------------------------------------------------
        frm_test = ttk.LabelFrame(self, text="Тест")
        frm_test.pack(fill="x", **pad)

        ttk.Label(frm_test, text="Количество опросов:").grid(
            row=0, column=0, sticky="e", padx=4, pady=4)
        self.ent_count = ttk.Entry(frm_test, width=8)
        self.ent_count.insert(0, "1")
        self.ent_count.grid(row=0, column=1, sticky="w")

        ttk.Label(frm_test, text="Файл для сохранения:").grid(
            row=0, column=2, sticky="e", padx=4)
        self.ent_out = ttk.Entry(frm_test, width=42)
        self.ent_out.insert(
            0, os.path.join(REPORT_DIR,
                            time.strftime("measurement_%Y%m%d_%H%M%S.csv")))
        self.ent_out.grid(row=0, column=3, sticky="we")
        ttk.Button(frm_test, text="Обзор…",
                   command=self._browse_out).grid(row=0, column=4, padx=4)

        self.btn_start = ttk.Button(frm_test, text="ПУСК",
                                    command=self._on_start, state="disabled")
        self.btn_start.grid(row=1, column=0, padx=6, pady=6, sticky="w")
        self.btn_stop = ttk.Button(frm_test, text="СТОП",
                                   command=self._on_stop, state="disabled")
        self.btn_stop.grid(row=1, column=1, padx=6, pady=6, sticky="w")

        self.progress = ttk.Progressbar(frm_test, mode="determinate",
                                        length=400)
        self.progress.grid(row=1, column=2, columnspan=2,
                           sticky="we", padx=8)
        self.lbl_progress = ttk.Label(frm_test, text="0 / 0")
        self.lbl_progress.grid(row=1, column=4, padx=6)

        frm_test.columnconfigure(3, weight=1)

        # --- Ноутбук с результатами ------------------------------------
        self.nb = ttk.Notebook(self)
        self.nb.pack(fill="both", expand=True, padx=6, pady=4)

        # Вкладка "Измерения"
        tab_m = ttk.Frame(self.nb)
        self.nb.add(tab_m, text="Измерения")

        cols = ("n", "Urms", "Irms", "P", "PF", "Freq", "THD",
                "Beg", "Peak", "End")
        heads = ("№", "Urms,V", "Irms,A", "P,W", "PF",
                 "Freq,Hz", "THD,%", "Beg°", "Peak°", "End°")
        widths = (50, 80, 80, 80, 70, 80, 70, 70, 70, 70)

        self.tree = ttk.Treeview(tab_m, columns=cols, show="headings", height=14)
        for c, h, w in zip(cols, heads, widths):
            self.tree.heading(c, text=h)
            self.tree.column(c, width=w, anchor="center")
        sb = ttk.Scrollbar(tab_m, orient="vertical", command=self.tree.yview)
        self.tree.configure(yscrollcommand=sb.set)
        self.tree.pack(side="left", fill="both", expand=True)
        sb.pack(side="right", fill="y")

        # Вкладка "Гармоники"
        tab_h = ttk.Frame(self.nb)
        self.nb.add(tab_h, text="Гармоники (последнее измерение)")

        cols_h = ("k", "mA_W", "I_A", "I_pct")
        heads_h = ("Harmonic k", "mA/W", "Current (A)", "Current (%)")
        widths_h = (80, 130, 130, 130)

        self.tree_harm = ttk.Treeview(tab_h, columns=cols_h, show="headings", height=15)
        for c, h, w in zip(cols_h, heads_h, widths_h):
            self.tree_harm.heading(c, text=h)
            self.tree_harm.column(c, width=w, anchor="center")
        sbh = ttk.Scrollbar(tab_h, orient="vertical", command=self.tree_harm.yview)
        self.tree_harm.configure(yscrollcommand=sbh.set)
        self.tree_harm.pack(side="left", fill="both", expand=True)
        sbh.pack(side="right", fill="y")

        # Вкладка "Лог"
        tab_l = ttk.Frame(self.nb)
        self.nb.add(tab_l, text="Лог")
        self.txt_log = tk.Text(tab_l, font=("Consolas", 10), wrap="word")
        sbl = ttk.Scrollbar(tab_l, orient="vertical", command=self.txt_log.yview)
        self.txt_log.configure(yscrollcommand=sbl.set)
        self.txt_log.pack(side="left", fill="both", expand=True)
        sbl.pack(side="right", fill="y")

        # Нижняя панель
        frm_save = ttk.Frame(self)
        frm_save.pack(fill="x", padx=6, pady=(0, 6))
        ttk.Button(frm_save, text="Сохранить в CSV…",
                   command=self._save_csv_dlg).pack(side="left", padx=4)
        ttk.Button(frm_save, text="Сохранить в Excel (XLSX)…",
                   command=self._save_xlsx_dlg).pack(side="left", padx=4)
        self.lbl_saved = ttk.Label(frm_save, text="")
        self.lbl_saved.pack(side="left", padx=10)

        self._refresh_ports()
        self._on_conn_change()

    # ─────────────── Вспомогательные UI ───────────────

    def _on_conn_change(self):
        is_serial = self.conn_type.get() == "serial"
        state_s = "normal" if is_serial else "disabled"
        state_t = "disabled" if is_serial else "normal"
        for w in (self.lbl_com, self.cmb_com, self.btn_refresh,
                  self.lbl_baud, self.ent_baud):
            w.configure(state=state_s)
        for w in (self.lbl_ip, self.ent_ip, self.lbl_tport,
                  self.ent_tport, self.lbl_tport_hint):
            w.configure(state=state_t)

    def _refresh_ports(self):
        ports = [p.device for p in list_ports.comports()]
        self.cmb_com["values"] = ports
        if ports and not self.cmb_com.get():
            self.cmb_com.set(ports[0])

    def _browse_out(self):
        ensure_report_dir()
        fn = filedialog.asksaveasfilename(
            defaultextension=".csv",
            filetypes=[("CSV", "*.csv"), ("Все файлы", "*.*")],
            initialdir=os.path.abspath(REPORT_DIR),
            initialfile=os.path.basename(self.ent_out.get() or "measurement.csv"))
        if fn:
            self.ent_out.delete(0, "end")
            self.ent_out.insert(0, fn)

    def _log(self, msg):
        # Защита от вызова из другого потока
        self.q.put(("log", msg, None))

    def _log_ui(self, msg):
        self.txt_log.insert("end", f"{time.strftime('%H:%M:%S')}  {msg}\n")
        self.txt_log.see("end")

    # ─────────────── Подключение ───────────────

    def _on_connect(self):
        self._on_disconnect(silent=True)
        try:
            if self.conn_type.get() == "serial":
                port = self.cmb_com.get().strip()
                if not port:
                    messagebox.showwarning("Подключение", "Выберите COM-порт")
                    return
                baud = int(self.ent_baud.get().strip() or "19200")
                self.ser = serial.Serial(port, baud, timeout=0.15)
                info = f"SERIAL {port} @ {baud}"
            else:
                host = self.ent_ip.get().strip()
                tport = int(self.ent_tport.get().strip() or "4001")
                if not host:
                    messagebox.showwarning("Подключение", "Введите IP")
                    return
                self.ser = TcpSerial(host, tport, timeout=2.0)
                info = f"TCP {host}:{tport}"
        except Exception as e:
            self.ser = None
            self._log(f"[!] Ошибка подключения: {e}")
            messagebox.showerror("Ошибка подключения", str(e))
            return

        time.sleep(0.3)
        try:
            self.ser.reset_input_buffer()
            cmd(self.ser, b'\x76', 800)
        except Exception as e:
            self._log(f"[!] Ошибка инициализации: {e}")
            self._on_disconnect(silent=True)
            return

        self._log(f"[*] Подключено: {info}")
        self.lbl_status.configure(text=f"Статус: подключено ({info})", foreground="#080")
        self.btn_connect.configure(state="disabled")
        self.btn_disconnect.configure(state="normal")
        self.btn_start.configure(state="normal")

    def _on_disconnect(self, silent=False):
        self._on_stop(silent=True)
        if self.ser is not None:
            try: self.ser.close()
            except Exception: pass
            self.ser = None
        self.btn_connect.configure(state="normal")
        self.btn_disconnect.configure(state="disabled")
        self.btn_start.configure(state="disabled")
        self.lbl_status.configure(text="Статус: не подключено", foreground="#a00")
        if not silent:
            self._log("[*] Отключено")

    # ─────────────── Тест ───────────────

    def _on_start(self):
        if self.ser is None:
            messagebox.showwarning("Тест", "Сначала подключитесь")
            return
        try:
            n = int(self.ent_count.get().strip())
            if n <= 0: raise ValueError
        except ValueError:
            messagebox.showwarning("Тест", "Некорректное количество опросов")
            return

        for iid in self.tree.get_children():
            self.tree.delete(iid)
        for iid in self.tree_harm.get_children():
            self.tree_harm.delete(iid)
        self.rows.clear()
        self.last_r = None
        self.count = 0
        self.progress.configure(maximum=n, value=0)
        self.lbl_progress.configure(text=f"0 / {n}")
        self.lbl_saved.configure(text="")

        self.stop_flag.clear()
        self.btn_start.configure(state="disabled")
        self.btn_stop.configure(state="normal")
        self._log(f"[*] ПУСК: {n} опросов")

        self.worker = threading.Thread(target=self._worker_run, args=(n,), daemon=True)
        self.worker.start()

    def _on_stop(self, silent=False):
        self.stop_flag.set()
        if not silent:
            self._log("[*] СТОП запрошен")

    def _worker_run(self, n):
        done = 0
        max_attempts = n * 10 # Увеличено количество попыток
        attempts = 0
        
        while (not self.stop_flag.is_set() and done < n and attempts < max_attempts):
            attempts += 1
            try:
                # Передаем метод логирования в measure
                r = measure(self.ser, logger_func=self._log)
            except Exception as e:
                self._log(f"[!] Ошибка измерения: {e}")
                break
                
            if r is None:
                self._log(f"[!] Попытка {attempts} провалилась (вернулся None)")
                time.sleep(0.5) # Пауза перед повтором
                continue
                
            done += 1
            self.q.put(("row", done, r))
            time.sleep(0.1) # Небольшая пауза между успешными опросами
            
        if done == 0:
            self._log("[!] ВНИМАНИЕ: Собрано 0 измерений. Проверьте логи выше.")
            
        self.q.put(("done", done, None))

    # ─────────────── Приём сообщений из worker ───────────────

    def _pump(self):
        try:
            while True:
                kind, a, b = self.q.get_nowait()
                if kind == "row":
                    self._add_row(a, b)
                elif kind == "done":
                    self._on_done(a)
                elif kind == "log":
                    self._log_ui(a)
        except queue.Empty:
            pass
        self.after(100, self._pump)

    def _add_row(self, n, r):
        row = build_row(n, r)
        self.rows.append(row)
        self.tree.insert("", "end", values=(
            n,
            f"{r['urms']:.3f}", f"{r['irms']:.4f}", f"{r['p']:.3f}",
            f"{r['pf']:+.4f}", f"{r['freq']:.3f}", f"{r['thdi']:.2f}",
            f"{r['beg']:.1f}", f"{r['peak']:.1f}", f"{r['end']:.1f}"))
        self.tree.yview_moveto(1.0)
        self.last_r = r
        self.count = n
        self.progress.configure(value=n)
        self.lbl_progress.configure(text=f"{n} / {self.progress['maximum']:.0f}")
        self._render_harmonics(r)

    def _on_done(self, done):
        self.btn_stop.configure(state="disabled")
        if self.ser is not None:
            self.btn_start.configure(state="normal")
        self._log(f"[*] Завершено. Собрано измерений: {done}")

        out = self.ent_out.get().strip()
        if out and self.rows:
            try:
                d = os.path.dirname(out)
                if d == "":
                    out = os.path.join(REPORT_DIR, out)
                ensure_report_dir()
                save_csv(out, self.rows)
                self.lbl_saved.configure(text=f"Сохранено: {out}")
                self._log(f"[*] Автосохранение в CSV: {os.path.abspath(out)}")
            except Exception as e:
                self._log(f"[!] Ошибка автосохранения: {e}")

    # ─────────────── Гармоники — таблица ───────────────

    def _render_harmonics(self, r):
        amps = r['amps']; i1 = r['i1']; p = r['p']
        ma_w  = amps * 1000.0 / (p if abs(p) > 0.05 else 1.0)
        i_pct = amps / i1 * 100.0

        for iid in self.tree_harm.get_children():
            self.tree_harm.delete(iid)

        for h in range(40):
            self.tree_harm.insert("", "end", values=(
                h,
                f"{ma_w[h]:+.4f}",
                f"{amps[h]:.5f}",
                f"{i_pct[h]:.2f}"))

    # ─────────────── Сохранение вручную ───────────────

    def _save_csv_dlg(self):
        if not self.rows:
            messagebox.showinfo("Сохранение", "Нет данных")
            return
        ensure_report_dir()
        cur = self.ent_out.get().strip()
        fn = filedialog.asksaveasfilename(
            defaultextension=".csv",
            filetypes=[("CSV", "*.csv"), ("Все файлы", "*.*")],
            initialdir=os.path.abspath(REPORT_DIR),
            initialfile=os.path.basename(cur) if cur else "measurement.csv")
        if not fn: return
        try:
            save_csv(fn, self.rows)
            self.lbl_saved.configure(text=f"Сохранено: {fn}")
            self._log(f"[*] CSV сохранён: {os.path.abspath(fn)}")
        except Exception as e:
            messagebox.showerror("Ошибка", str(e))

    def _save_xlsx_dlg(self):
        if not self.rows:
            messagebox.showinfo("Сохранение", "Нет данных")
            return
        ensure_report_dir()
        fn = filedialog.asksaveasfilename(
            defaultextension=".xlsx",
            filetypes=[("Excel", "*.xlsx"), ("Все файлы", "*.*")],
            initialdir=os.path.abspath(REPORT_DIR),
            initialfile="measurement.xlsx")
        if not fn: return
        ok, msg = save_xlsx(fn, self.rows)
        if ok:
            self.lbl_saved.configure(text=f"Сохранено: {fn}")
            self._log(f"[*] XLSX сохранён: {os.path.abspath(fn)}")
        else:
            messagebox.showerror("Ошибка", msg)


# ══════════════════════════════════════════════════════════════

def main():
    ensure_report_dir()
    app = App()
    app.mainloop()


if __name__ == "__main__":
    main()
