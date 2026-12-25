#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ui2058_gui.py — графический интерфейс для измерителя гармоник UI2058.
Поддержка RS-485 (COM/USB) и Ethernet (Moxa NPort).
Экспорт в CSV/XLSX с выбором столбцов и расчётов (см. config_columns.py).
"""

import sys, time, struct, csv, os, select, re, threading, queue
import datetime
import numpy as np
import tkinter as tk
from tkinter import ttk, filedialog, messagebox

import config_columns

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
    def __init__(self, host, port, timeout=2.0):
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
        end = time.time() + 0.3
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

def drain(ser, ms=800):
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
        d = cmd(ser, b'\x21', 700)
        if not d:
            break
        chunks.append(d)
        if len(d) < 10:
            break
    return chunks


def measure(ser, logger_func=None):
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
#  2.5. ХЕЛПЕРЫ ЭКСПОРТА + РАСЧЁТЫ
# ══════════════════════════════════════════════════════════════

def _is_datetime(v):
    return isinstance(v, (datetime.datetime, datetime.date, datetime.time))


def _fmt_cell(v, fmt):
    """Форматирование значения для Treeview (None/datetime → пустая строка)."""
    if v is None or _is_datetime(v):
        return ""
    try:
        return fmt.format(float(v))
    except Exception:
        return ""


def _safe_round(v, nd=5):
    """None / datetime / нечисловое → None; иначе round(float(v), nd)."""
    if v is None or _is_datetime(v):
        return None
    try:
        return round(float(v), nd)
    except Exception:
        return None


def _calc_harmonic(row_dict, spec):
    """Агрегирует гармонические поля по спецификации из config_columns."""
    cols = spec.get("columns")
    vals = []
    if cols:
        for c in cols:
            v = row_dict.get(c)
            if v is None or _is_datetime(v):
                continue
            try:
                vals.append(float(v))
            except Exception:
                continue
    else:
        group = spec.get("group")
        parity = spec.get("parity", "any")
        lo, hi = spec.get("range", (0, 40))
        for h in range(int(lo), int(hi) + 1):
            if parity == "odd" and h % 2 != 1:
                continue
            if parity == "even" and h % 2 != 0:
                continue
            v = row_dict.get(f"{group}_h{h}")
            if v is None or _is_datetime(v):
                continue
            try:
                vals.append(float(v))
            except Exception:
                continue

    thr = spec.get("threshold_pct")
    if thr is not None:
        vals = [v for v in vals if abs(v) >= float(thr)]

    if not vals:
        return None

    agg = spec.get("agg", "max")
    if agg == "min":
        return min(vals)
    if agg == "mean":
        return sum(vals) / len(vals)
    return max(vals)


def _measurement_to_dict(n, r):
    """Строит словарь всех базовых и гармонических полей (по 40).
    Используется и в build_row, и в _render_harmonics — единый источник формул.
    """
    amps_raw = r.get("amps")
    if amps_raw is None:
        amps = np.zeros(40)
    else:
        amps = np.asarray(amps_raw, dtype=float).flatten()

    p_raw = r.get("p")
    p = 0.0 if p_raw is None else float(p_raw)
    i1_raw = r.get("i1")
    i1 = 0.0 if i1_raw is None else float(i1_raw)

    denom_p = p if abs(p) > 0.05 else 1.0
    denom_i = i1 if abs(i1) > 1e-12 else 1e-12
    ma_w = amps * 1000.0 / denom_p
    i_pct = amps / denom_i * 100.0

    row_dict = {
        "n":        n,
        "Urms_V":   _safe_round(r.get("urms"), 4),
        "Irms_A":   _safe_round(r.get("irms"), 5),
        "P_W":      _safe_round(r.get("p"), 4),
        "PF":       _safe_round(r.get("pf"), 5),
        "Freq_Hz":  _safe_round(r.get("freq"), 4),
        "I_THD_%":  _safe_round(r.get("thdi"), 3),
        "Beg_deg":  _safe_round(r.get("beg"), 2),
        "Peak_deg": _safe_round(r.get("peak"), 2),
        "End_deg":  _safe_round(r.get("end"), 2),
    }
    for h in range(40):
        row_dict[f"mA_W_h{h}"]        = _safe_round(ma_w[h], 5)  if h < len(ma_w)  else None
        row_dict[f"Current_A_h{h}"]   = _safe_round(amps[h], 7)  if h < len(amps)  else None
        row_dict[f"Current_pct_h{h}"] = _safe_round(i_pct[h], 4) if h < len(i_pct) else None

    for k, v in list(row_dict.items()):
        if _is_datetime(v):
            row_dict[k] = None
    return row_dict


def _rebuild_rows(measurements):
    """Пересборка строк экспорта из measurement-словарей с текущим config_columns."""
    return [build_row(i + 1, r) for i, r in enumerate(measurements)]


# ══════════════════════════════════════════════════════════════
#  3. CSV / XLSX (с пересборкой строк по текущему config)
# ══════════════════════════════════════════════════════════════

def build_header():
    cols = list(config_columns.build_keep_columns())
    cols += list(config_columns.enabled_calculations().keys())
    return cols


def build_row(n, r):
    row_dict = _measurement_to_dict(n, r)

    calcs = config_columns.enabled_calculations()
    for name, spec in calcs.items():
        row_dict[name] = _safe_round(_calc_harmonic(row_dict, spec), 5)

    order = list(config_columns.build_keep_columns()) + list(calcs.keys())
    return [row_dict.get(c) for c in order]


def save_csv(path, measurements):
    ensure_report_dir()
    rows = _rebuild_rows(measurements)
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f, delimiter=";")
        w.writerow(build_header())
        for r in rows:
            w.writerow(r)


def save_xlsx(path, measurements):
    try:
        from openpyxl import Workbook
    except ImportError:
        return False, "openpyxl не установлен (pip install openpyxl)"
    ensure_report_dir()
    rows = _rebuild_rows(measurements)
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
        self.title("UI2058 — измерение гармоник (с выбором экспорта)")
        self.geometry("1180x820")
        self.minsize(900, 600)

        ensure_report_dir()

        self.ser = None
        self.worker = None
        self.stop_flag = threading.Event()
        self.q = queue.Queue()
        self.measurements = []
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

        self.lbl_calcs = ttk.Label(tab_h, text="", foreground="#006")
        self.lbl_calcs.pack(fill="x", padx=6, pady=(2, 4))

        # Вкладка "Лог"
        tab_l = ttk.Frame(self.nb)
        self.nb.add(tab_l, text="Лог")
        self.txt_log = tk.Text(tab_l, font=("Consolas", 10), wrap="word")
        sbl = ttk.Scrollbar(tab_l, orient="vertical", command=self.txt_log.yview)
        self.txt_log.configure(yscrollcommand=sbl.set)
        self.txt_log.pack(side="left", fill="both", expand=True)
        sbl.pack(side="right", fill="y")

        # Вкладка "Выбор экспорта"
        tab_e = ttk.Frame(self.nb)
        self.nb.add(tab_e, text="Выбор экспорта")
        self._build_export_tab(tab_e)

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

    # ─────────────── Вкладка выбора экспорта ───────────────

    def _build_export_tab(self, tab):
        frm_base = ttk.LabelFrame(tab, text="Базовые столбцы (A–J)")
        frm_base.pack(fill="x", padx=6, pady=4)

        self._base_vars = {}
        for i, name in enumerate(config_columns.BASE_COLUMNS.keys()):
            var = tk.BooleanVar(value=bool(config_columns.BASE_COLUMNS[name]))
            cb = ttk.Checkbutton(
                frm_base, text=name, variable=var,
                command=lambda n=name, v=var: self._on_base_toggle(n, v))
            cb.grid(row=i // 5, column=i % 5, sticky="w", padx=10, pady=2)
            self._base_vars[name] = var

        frm_groups = ttk.Frame(tab)
        frm_groups.pack(fill="both", expand=True, padx=6, pady=4)

        self._group_master = {}
        self._harm_vars = {}
        self._harm_cbs = {}

        for group in ("mA_W", "Current_A", "Current_pct"):
            frm_g = ttk.LabelFrame(frm_groups, text=group)
            frm_g.pack(side="left", fill="both", expand=True, padx=4, pady=2)

            master_val = bool(config_columns.GROUPS_ENABLED.get(group, True))
            master = tk.BooleanVar(value=master_val)
            ttk.Checkbutton(frm_g, text="Вся группа", variable=master,
                            command=lambda g=group, v=master: self._on_master_toggle(g, v)
                            ).pack(anchor="w", padx=4, pady=(2, 4))
            self._group_master[group] = master

            holder = ttk.Frame(frm_g)
            holder.pack(fill="both", expand=True, padx=2, pady=2)
            canvas = tk.Canvas(holder, height=240, width=150,
                               highlightthickness=0, borderwidth=0)
            sb = ttk.Scrollbar(holder, orient="vertical", command=canvas.yview)
            inner = ttk.Frame(canvas)
            inner.bind("<Configure>",
                       lambda e, c=canvas: c.configure(scrollregion=c.bbox("all")))
            canvas.create_window((0, 0), window=inner, anchor="nw")
            canvas.configure(yscrollcommand=sb.set)
            canvas.pack(side="left", fill="both", expand=True)
            sb.pack(side="right", fill="y")

            hs = set(config_columns.HARMONICS_ON.get(group, []))
            hvars = {}
            cbs = []
            for h in range(40):
                var = tk.BooleanVar(value=(h in hs))
                cb = ttk.Checkbutton(
                    inner, text=f"h{h}", variable=var,
                    command=lambda g=group, hh=h, v=var: self._on_harm_toggle(g, hh, v))
                cb.pack(anchor="w", padx=6, pady=0)
                if not master_val:
                    cb.configure(state="disabled")
                hvars[h] = var
                cbs.append(cb)
                self._bind_wheel(cb, canvas)
            self._bind_wheel(canvas, canvas)
            self._bind_wheel(inner, canvas)

            self._harm_vars[group] = hvars
            self._harm_cbs[group] = cbs

        frm_calc = ttk.LabelFrame(tab, text="Расчёты (доп. столбцы)")
        frm_calc.pack(fill="x", padx=6, pady=4)

        self._calc_vars = {}
        for name, spec in config_columns.CALCULATIONS.items():
            var = tk.BooleanVar(value=bool(spec.get("enabled", True)))
            cb = ttk.Checkbutton(frm_calc, text=name, variable=var,
                                 command=lambda n=name, v=var: self._on_calc_toggle(n, v))
            cb.pack(side="left", padx=10, pady=4)
            self._calc_vars[name] = var

        frm_btn = ttk.Frame(tab)
        frm_btn.pack(fill="x", padx=6, pady=6)
        ttk.Button(frm_btn, text="Применить",
                   command=self._on_apply_export).pack(side="left", padx=4)
        ttk.Button(frm_btn, text="Сбросить",
                   command=self._on_reset_export).pack(side="left", padx=4)
        self.lbl_export_summary = ttk.Label(frm_btn, text="", foreground="#080")
        self.lbl_export_summary.pack(side="left", padx=12)

        self._update_export_summary()

    def _bind_wheel(self, widget, canvas):
        def on_wheel(event):
            try:
                if getattr(event, "num", None) == 4:
                    canvas.yview_scroll(-1, "units")
                elif getattr(event, "num", None) == 5:
                    canvas.yview_scroll(1, "units")
                elif getattr(event, "delta", 0):
                    canvas.yview_scroll(int(-1 * (event.delta / 120)), "units")
            except Exception:
                pass
        for b in ("<MouseWheel>", "<Button-4>", "<Button-5>"):
            widget.bind(b, on_wheel)

    # ─────────────── Обработчики чекбоксов ───────────────

    def _on_base_toggle(self, name, var):
        config_columns.BASE_COLUMNS[name] = bool(var.get())
        self._update_export_summary()

    def _on_master_toggle(self, group, var):
        enabled = bool(var.get())
        config_columns.GROUPS_ENABLED[group] = enabled
        for cb in self._harm_cbs.get(group, []):
            cb.configure(state="normal" if enabled else "disabled")
        self._update_export_summary()

    def _on_harm_toggle(self, group, h, var):
        lst = config_columns.HARMONICS_ON.setdefault(group, [])
        if var.get():
            if h not in lst:
                lst.append(h)
                lst.sort()
        else:
            if h in lst:
                lst.remove(h)
        self._update_export_summary()

    def _on_calc_toggle(self, name, var):
        config_columns.CALCULATIONS[name]["enabled"] = bool(var.get())
        self._update_export_summary()

    def _on_apply_export(self):
        self._update_export_summary()
        cols = config_columns.build_keep_columns()
        calcs = list(config_columns.enabled_calculations().keys())
        self._log(f"[i] К экспорту: {len(cols)} столбцов, {len(calcs)} расчётов")
        if self.last_r is not None:
            self._render_harmonics(self.last_r)

    def _on_reset_export(self):
        config_columns.reset_to_default()
        self._sync_checkboxes_from_config()
        self._update_export_summary()
        self._log("[i] Настройки экспорта сброшены к значениям по умолчанию")

    def _sync_checkboxes_from_config(self):
        for name, var in self._base_vars.items():
            var.set(bool(config_columns.BASE_COLUMNS.get(name, False)))
        for group, var in self._group_master.items():
            enabled = bool(config_columns.GROUPS_ENABLED.get(group, False))
            var.set(enabled)
            for cb in self._harm_cbs.get(group, []):
                cb.configure(state="normal" if enabled else "disabled")
        for group, hvars in self._harm_vars.items():
            hs = set(config_columns.HARMONICS_ON.get(group, []))
            for h, var in hvars.items():
                var.set(h in hs)
        for name, var in self._calc_vars.items():
            var.set(bool(config_columns.CALCULATIONS.get(name, {}).get("enabled", False)))

    def _update_export_summary(self):
        cols = config_columns.build_keep_columns()
        calcs = list(config_columns.enabled_calculations().keys())
        self.lbl_export_summary.configure(
            text=f"К экспорту: {len(cols)} столбцов + {len(calcs)} расчётов")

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
        self.measurements.clear()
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
        max_attempts = n * 10
        attempts = 0

        while (not self.stop_flag.is_set() and done < n and attempts < max_attempts):
            attempts += 1
            try:
                r = measure(self.ser, logger_func=self._log)
            except Exception as e:
                self._log(f"[!] Ошибка измерения: {e}")
                break

            if r is None:
                self._log(f"[!] Попытка {attempts} провалилась (вернулся None)")
                time.sleep(0.5)
                continue

            done += 1
            self.q.put(("row", done, r))
            time.sleep(0.1)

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
        self.measurements.append(r)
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
        if out and self.measurements:
            try:
                d = os.path.dirname(out)
                if d == "":
                    out = os.path.join(REPORT_DIR, out)
                ensure_report_dir()
                save_csv(out, self.measurements)
                self.lbl_saved.configure(text=f"Сохранено: {out}")
                self._log(f"[*] Автосохранение в CSV: {os.path.abspath(out)}")
            except Exception as e:
                self._log(f"[!] Ошибка автосохранения: {e}")

    # ─────────────── Гармоники — таблица ───────────────

    def _render_harmonics(self, r):
        row_dict = _measurement_to_dict(self.count, r)

        for iid in self.tree_harm.get_children():
            self.tree_harm.delete(iid)

        for h in range(40):
            self.tree_harm.insert("", "end", values=(
                h,
                _fmt_cell(row_dict.get(f"mA_W_h{h}"),        "{:+.4f}"),
                _fmt_cell(row_dict.get(f"Current_A_h{h}"),   "{:.5f}"),
                _fmt_cell(row_dict.get(f"Current_pct_h{h}"), "{:.2f}"),
            ))

        calcs = {name: _calc_harmonic(row_dict, spec)
                 for name, spec in config_columns.enabled_calculations().items()}
        if calcs:
            pretty = ", ".join(
                f"{k}={_fmt_cell(v, '{:.5f}') or 'n/a'}" for k, v in calcs.items())
            self.lbl_calcs.configure(text=f"Расчёты: {pretty}")
        else:
            self.lbl_calcs.configure(text="")

    # ─────────────── Сохранение вручную ───────────────

    def _save_csv_dlg(self):
        if not self.measurements:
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
            save_csv(fn, self.measurements)
            self.lbl_saved.configure(text=f"Сохранено: {fn}")
            self._log(f"[*] CSV сохранён: {os.path.abspath(fn)}")
        except Exception as e:
            messagebox.showerror("Ошибка", str(e))

    def _save_xlsx_dlg(self):
        if not self.measurements:
            messagebox.showinfo("Сохранение", "Нет данных")
            return
        ensure_report_dir()
        fn = filedialog.asksaveasfilename(
            defaultextension=".xlsx",
            filetypes=[("Excel", "*.xlsx"), ("Все файлы", "*.*")],
            initialdir=os.path.abspath(REPORT_DIR),
            initialfile="measurement.xlsx")
        if not fn: return
        ok, msg = save_xlsx(fn, self.measurements)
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
