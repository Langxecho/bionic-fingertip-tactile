import csv
import json
import re
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import serial
import serial.tools.list_ports

PORT = 8796
BAUD = 115200
BASE_DIR = Path(__file__).resolve().parent
HTML_PATH = BASE_DIR / "tactile_panel.html"
CSV_PATH = BASE_DIR / "probe_records.csv"
CFG_PATH = BASE_DIR / "panel_config.json"

STAT_RE = re.compile(
    r"STAT\s*\|\s*HX711:(OK|NC)\s+raw=(-?\d+)\s+mass=([-+0-9.]+)g\s+\(Fz=([-+0-9.]+)N\)\s*\|\s*"
    r"ADXL:(OK|NC)\((0x[0-9A-Fa-f]+)\)\s+xyz=\[([-+0-9.]+),([-+0-9.]+),([-+0-9.]+)\]g\s*\|\s*"
    r"T_tip=([^\s]+)\s+T_env=([^\s]+)\s*\|\s*"
    r"LIM\[X=(\d),Z=(\d)\]\s+HEAT=(\d+)%\s+POS\[X=([-+0-9.]+),Z=([-+0-9.]+)\]"
)
BURST_RE = re.compile(r"\[ADXL345\]\s+Burst\s+(\d+)ms\s+samples=(\d+)\s+\(~(\d+)\s+Hz\)\s+dynamic_RMS=([0-9.]+)g")
FORCE_RE = re.compile(r"PROBE_FORCE\s*\|\s*dz=([-+0-9.]+)\s+mass=([-+0-9.]+)\s+fz=([-+0-9.]+)")
THERM_RE = re.compile(r"PROBE_THERM\s*\|\s*ms=(\d+)\s+tip=([-+0-9.nanNaN]+)\s+mass=([-+0-9.]+)")
DONE_RE = re.compile(
    r"PROBE_DONE\s*\|\s*T0=([-+0-9.]+)\s+T2s=([-+0-9.]+)\s+dT2s=([-+0-9.]+)\s+slope=([-+0-9.]+)\s*\|\s*"
    r"Keq=([-+0-9.]+)\s+maxG=([-+0-9.]+)\s+dz=([-+0-9.]+)\s*\|\s*"
    r"vibRMS=([-+0-9.]+)\s+vibHF=([-+0-9.]+)\s+samples=(\d+)"
)


def parse_ntc(tok: str):
    if tok.startswith("NC(") and tok.endswith("mV)"):
        try:
            mv = float(tok[3:-3])
        except ValueError:
            mv = None
        return {"valid": False, "temp_c": None, "mv": mv, "raw": tok}
    if tok.endswith("C"):
        try:
            return {"valid": True, "temp_c": float(tok[:-1]), "mv": None, "raw": tok}
        except ValueError:
            pass
    return {"valid": False, "temp_c": None, "mv": None, "raw": tok}


def find_default_port():
    ports = list(serial.tools.list_ports.comports())
    for p in ports:
        desc = (p.description or "").upper()
        if any(k in desc for k in ("CH343", "CH340", "CP210", "USB-ENHANCED", "ESP32", "JTAG")):
            return p.device
    for p in ports:
        if p.device.upper() == "COM7":
            return p.device
    return ports[0].device if ports else "COM7"


def classify_material(rec: dict, history_records: list):
    """Physics-based baseline + adaptive refinement from user-labeled samples."""
    dT = rec["dT2s"]
    t0 = rec["T0"]
    amb = rec.get("ambient_c") or 20.0
    delta_init = max(4.0, t0 - amb)
    # Normalized thermal drop fraction (independent of exact room/start temp)
    norm_dT = dT / delta_init
    keq = rec["Keq"]
    vib = rec["vibRMS"]

    # If user has labeled samples across >= 2 materials, use normalized nearest-centroid
    labeled = [r for r in history_records if r.get("label") and r["label"] != "未知盲测"]
    by_cls = {}
    for r in labeled:
        by_cls.setdefault(r["label"], []).append(r)
    if len(by_cls) >= 2:
        best_lbl, best_d, scores = None, 1e9, {}
        for lbl, rows in by_cls.items():
            c_dt = sum(x["dT2s"] / max(4.0, x["T0"] - (x.get("ambient_c") or 20.0)) for x in rows) / len(rows)
            c_k = sum(x["Keq"] for x in rows) / len(rows)
            c_v = sum(x["vibRMS"] for x in rows) / len(rows)
            dist = ((norm_dT - c_dt) / 0.12) ** 2 + ((keq - c_k) / 2.5) ** 2 + ((vib - c_v) / 0.08) ** 2
            scores[lbl] = dist
            if dist < best_d:
                best_d = dist
                best_lbl = lbl
        conf = max(0.50, min(0.99, 1.0 / (1.0 + 0.35 * best_d)))
        return f"{best_lbl}（基于已采样本匹配）", round(conf * 100, 1)

    # Physics prior fallback (before labeled dataset is collected)
    if norm_dT >= 0.22 or dT >= 3.5:
        return "金属铝块（高导热骤降）", 92.0
    if keq > 0 and keq < 1.2:
        return "硅橡胶块（低刚度柔软）", 88.0
    if vib >= 0.12:
        return "实木方块（高粗糙度纹理）", 82.0
    return "亚克力硬塑料（高刚度·低导热·光滑）", 78.0


class TactileController:
    def __init__(self):
        self.lock = threading.RLock()
        self.ser = None
        self.port_name = find_default_port()
        self._cached_ports = []
        self._ports_ts = 0.0
        self.connected = False
        self.last_error = ""
        self.last_update_ts = 0.0
        self.ambient_c = None
        self.state = {
            "hx_ok": False,
            "hx_raw": 0,
            "mass_g": 0.0,
            "fz_n": 0.0,
            "adxl_ok": False,
            "adxl_id": "0x00",
            "ax": 0.0,
            "ay": 0.0,
            "az": 0.0,
            "t_tip": {"valid": False, "temp_c": None, "mv": None, "raw": "--"},
            "t_env": {"valid": False, "temp_c": None, "mv": None, "raw": "--"},
            "lim_x": 0,
            "lim_z": 0,
            "heat_pct": 0,
            "pos_x": 0.0,
            "pos_z": 0.0,
            "burst": None,
        }
        self.history = deque(maxlen=120)
        self.logs = deque(maxlen=140)
        self.preheat_active = False
        self.preheat_target_c = 38.0
        # Auto-probe sequence state
        self.probe_busy = False
        self.probe_cancel = False
        self.probe_stage = "空闲"
        self.probe_round_idx = 0
        self.probe_round_total = 0
        self.probe_round_event = threading.Event()
        self.probe_round_ok = False
        self.move_x_event = threading.Event()
        self.probe_label = "铝块"
        self.probe_force_pts = []
        self.probe_therm_pts = []
        self.probe_records = []
        self.last_probe = None
        self.batch_summary = None
        self.scale_center_x = None
        self._load_config()
        self._load_existing_csv()
        self._stop = False
        self._thread = threading.Thread(target=self._reader_loop, daemon=True)
        self._thread.start()

    def _load_config(self):
        if CFG_PATH.exists():
            try:
                cfg = json.loads(CFG_PATH.read_text(encoding="utf-8"))
                if cfg.get("scale_center_x") is not None:
                    self.scale_center_x = float(cfg["scale_center_x"])
            except Exception:
                pass

    def _save_config(self):
        CFG_PATH.write_text(json.dumps({"scale_center_x": self.scale_center_x}, ensure_ascii=False, indent=2), encoding="utf-8")

    def save_scale_center(self):
        with self.lock:
            cx = round(float(self.state["pos_x"]), 2)
            self.scale_center_x = cx
        self._save_config()
        self.log(f"📍 已永久记录秤台中心位置: X = {cx:.2f} mm")
        # 顺手把 X 右软限位自动锁在秤台中心 + 22 mm (上限 88mm)，防撞右框
        if cx > 5.0:
            self.send_cmd(f"CMD:SET_XMAX:{min(88.0, cx + 22.0):.1f}")
        return True, cx

    def goto_scale_center(self):
        with self.lock:
            cx = self.scale_center_x
        if cx is None:
            return False, "尚未记录秤台中心，请先手动对准秤台后点击「锁定当前为秤台中心」"
        self.log(f"🎯 自动前往已记录秤台中心: X = {cx:.2f} mm")
        return self.send_cmd(f"CMD:GOTO:X:{cx:.2f}")

    def _load_existing_csv(self):
        if not CSV_PATH.exists():
            return
        try:
            with CSV_PATH.open("r", encoding="utf-8-sig", newline="") as f:
                for row in csv.DictReader(f):
                    self.probe_records.append(
                        {
                            "ts": row.get("ts", ""),
                            "label": row.get("label", ""),
                            "ambient_c": float(row.get("ambient_c") or 20.0),
                            "T0": float(row.get("T0") or 0.0),
                            "T2s": float(row.get("T2s") or 0.0),
                            "dT2s": float(row.get("dT2s") or 0.0),
                            "slope": float(row.get("slope") or 0.0),
                            "Keq": float(row.get("Keq") or 0.0),
                            "maxG": float(row.get("maxG") or 0.0),
                            "dz": float(row.get("dz") or 0.0),
                            "vibRMS": float(row.get("vibRMS") or 0.0),
                            "vibHF": float(row.get("vibHF") or 0.0),
                            "pred": row.get("pred", ""),
                            "conf": float(row.get("conf") or 0.0),
                        }
                    )
        except Exception:
            pass

    def _append_csv(self, rec: dict):
        is_new = not CSV_PATH.exists()
        cols = ["ts", "label", "ambient_c", "T0", "T2s", "dT2s", "slope", "Keq", "maxG", "dz", "vibRMS", "vibHF", "pred", "conf"]
        with CSV_PATH.open("a", encoding="utf-8-sig", newline="") as f:
            w = csv.DictWriter(f, fieldnames=cols)
            if is_new:
                w.writeheader()
            w.writerow({k: rec.get(k, "") for k in cols})

    def log(self, msg: str):
        ts = time.strftime("%H:%M:%S")
        with self.lock:
            self.logs.append(f"[{ts}] {msg}")

    def connect(self, port: str = None):
        with self.lock:
            if port:
                self.port_name = port
            if self.ser:
                try:
                    self.ser.close()
                except Exception:
                    pass
                self.ser = None
            self.connected = False
        try:
            s = serial.Serial(self.port_name, BAUD, timeout=0.15)
            s.dtr = False
            s.rts = False
            with self.lock:
                self.ser = s
                self.connected = True
                self.last_error = ""
            self.log(f"已连接串口 {self.port_name} @ {BAUD}")
            self.send_cmd("CMD:AUTO:1")
            return True, ""
        except Exception as e:
            with self.lock:
                self.connected = False
                self.last_error = str(e)
            self.log(f"串口连接失败 ({self.port_name}): {e}")
            return False, str(e)

    def send_cmd(self, cmd: str):
        cmd = cmd.strip()
        if not cmd:
            return False, "空指令"
        if cmd in ("CMD:STOP", "CMD:MOTOR:OFF", "CMD:HEAT:0"):
            with self.lock:
                self.preheat_active = False
                if cmd == "CMD:STOP":
                    self.probe_cancel = True
                    self.probe_busy = False
                    self.probe_stage = "已急停"
                    self.probe_round_event.set()
                    self.move_x_event.set()
        with self.lock:
            s = self.ser
            ok = self.connected and s is not None and s.is_open
        if not ok:
            return False, f"串口 {self.port_name} 未连接"
        try:
            s.write((cmd + "\n").encode("utf-8"))
            self.log(f">>> {cmd}")
            return True, ""
        except Exception as e:
            with self.lock:
                self.connected = False
                self.last_error = str(e)
            return False, str(e)

    def lock_ambient(self):
        with self.lock:
            tt = self.state["t_tip"]
            if tt["valid"] and tt["temp_c"] is not None:
                self.ambient_c = round(tt["temp_c"], 2)
                return True, self.ambient_c
        return False, None

    def set_preheat(self, active: bool, target_c: float = 38.0):
        target_c = max(25.0, min(48.0, float(target_c)))
        with self.lock:
            self.preheat_active = active
            self.preheat_target_c = target_c
            if active and self.ambient_c is None and self.state["t_tip"]["valid"]:
                self.ambient_c = round(self.state["t_tip"]["temp_c"], 2)
        if active:
            self.log(f"启动快热恒温预热 -> 目标 {target_c:.1f} °C")
            self.send_cmd("CMD:HEAT:95")
        else:
            self.log("已停止恒温预热，关闭加热")
            self.send_cmd("CMD:HEAT:0")

    def stop_probe(self):
        with self.lock:
            self.probe_cancel = True
            self.preheat_active = False
            self.probe_stage = "正在停止连续探测..."
            self.probe_round_event.set()
        self.send_cmd("CMD:HEAT:0")
        self.log("⏹️ 用户请求停止连续探测")
        return True, ""

    def start_auto_probe(self, label: str, do_preheat: bool, target_c: float, target_g: float, hold_ms: int, slide_mm: float, repeat_count: int = 1, interval_s: float = 3.0):
        repeat_count = max(1, min(30, int(repeat_count)))
        interval_s = max(1.0, min(30.0, float(interval_s)))
        with self.lock:
            if self.probe_busy:
                return False, "正在执行探测任务，请稍候或先点击停止"
            self.probe_busy = True
            self.probe_cancel = False
            self.probe_round_idx = 0
            self.probe_round_total = repeat_count
            self.probe_label = label or "未知盲测"
            self.batch_summary = None
            if self.ambient_c is None and self.state["t_tip"]["valid"]:
                self.ambient_c = round(self.state["t_tip"]["temp_c"], 2)

        def worker():
            batch_recs = []
            try:
                # 若已锁定秤台中心且当前 X 不在秤台中心，先自动移动到秤台中心！
                with self.lock:
                    cx = self.scale_center_x
                    cur_x = float(self.state.get("pos_x", 0.0))
                if cx is not None and abs(cur_x - cx) > 0.5:
                    with self.lock:
                        self.probe_stage = f"0/4 自动移至秤台中心 X={cx:.1f}mm..."
                    self.log(f"🎯 自动连测前先移至已锁定秤台中心: X = {cx:.2f} mm (当前 {cur_x:.2f} mm)")
                    self.send_cmd(f"CMD:GOTO:X:{cx:.2f}")
                    t_mv = time.time()
                    while time.time() - t_mv < 22.0:
                        with self.lock:
                            if self.probe_cancel or not self.probe_busy:
                                return
                            now_x = float(self.state.get("pos_x", 0.0))
                        if abs(now_x - cx) <= 0.6:
                            break
                        time.sleep(0.15)
                    time.sleep(0.25)

                for idx in range(1, repeat_count + 1):
                    with self.lock:
                        if self.probe_cancel or not self.probe_busy:
                            break
                        self.probe_round_idx = idx
                        self.probe_force_pts = []
                        self.probe_therm_pts = []
                        tag = f"[{idx}/{repeat_count}] " if repeat_count > 1 else ""

                    if do_preheat:
                        with self.lock:
                            self.probe_stage = f"{tag}预热指尖至 {target_c:.0f}°C..."
                        self.set_preheat(True, target_c)
                        t_start = time.time()
                        while time.time() - t_start < 30.0:
                            with self.lock:
                                if self.probe_cancel or not self.probe_busy:
                                    self.preheat_active = False
                                    self.send_cmd("CMD:HEAT:0")
                                    return
                                tt = self.state["t_tip"]
                                cur = tt["temp_c"] if (tt["valid"] and tt["temp_c"] is not None) else None
                            if cur is not None and cur >= target_c - 0.5:
                                break
                            time.sleep(0.2)
                        with self.lock:
                            self.preheat_active = False

                    with self.lock:
                        if self.probe_cancel or not self.probe_busy:
                            self.send_cmd("CMD:HEAT:0")
                            return
                        self.probe_stage = f"{tag}下压测刚度 → 停2s温降 → 短滑测振..."
                        self.probe_round_ok = False
                        self.probe_round_event.clear()

                    self.send_cmd(f"CMD:PROBE:{target_g:.0f}:{int(hold_ms)}:{slide_mm:.1f}")
                    done = self.probe_round_event.wait(timeout=35.0)

                    with self.lock:
                        if self.probe_cancel:
                            break
                        if done and self.probe_round_ok and self.last_probe is not None:
                            batch_recs.append(dict(self.last_probe))
                        else:
                            self.log(f"⚠️ 第 {idx}/{repeat_count} 次探测未完成或超时，中止后续轮次")
                            break

                    if idx < repeat_count:
                        t_wait = time.time()
                        while time.time() - t_wait < interval_s:
                            rem = max(0.0, interval_s - (time.time() - t_wait))
                            with self.lock:
                                if self.probe_cancel:
                                    break
                                self.probe_stage = f"第 {idx}/{repeat_count} 次完成，{rem:.1f}s 后开始下一轮..."
                            time.sleep(0.2)

                with self.lock:
                    was_cancelled = self.probe_cancel
                    self.probe_busy = False
                    self.preheat_active = False
                    if len(batch_recs) >= 2:
                        avg_dt = sum(r["dT2s"] for r in batch_recs) / len(batch_recs)
                        avg_k = sum(r["Keq"] for r in batch_recs) / len(batch_recs)
                        avg_v = sum(r["vibRMS"] for r in batch_recs) / len(batch_recs)
                        self.batch_summary = {
                            "label": self.probe_label,
                            "count": len(batch_recs),
                            "avg_dT2s": round(avg_dt, 2),
                            "avg_Keq": round(avg_k, 2),
                            "avg_vibRMS": round(avg_v, 4),
                        }
                        self.probe_stage = (
                            f"{'已中止' if was_cancelled else '连测完成'}({len(batch_recs)}/{repeat_count}次) · "
                            f"均值 ΔT={avg_dt:.2f}°C | K={avg_k:.2f} | vib={avg_v:.4f}g"
                        )
                        self.log(f"📊 批量汇总 [{self.probe_label} ×{len(batch_recs)}]: 平均ΔT2s={avg_dt:.2f}°C, 平均Keq={avg_k:.2f}N/mm, 平均vibRMS={avg_v:.4f}g")
                    elif len(batch_recs) == 1:
                        p = batch_recs[0]
                        self.probe_stage = f"完成：{p['pred']} ({p['conf']:.0f}%)"
                    elif was_cancelled:
                        self.probe_stage = "已停止连续探测"
            except Exception as e:
                self.log(f"自动探测异常: {e}")
                with self.lock:
                    self.probe_busy = False
                    self.preheat_active = False
                    self.probe_stage = "异常中止"
                self.send_cmd("CMD:STOP")

        threading.Thread(target=worker, daemon=True).start()
        return True, ""

    def _handle_line(self, line: str):
        m = STAT_RE.search(line)
        if m:
            t_tip = parse_ntc(m.group(10))
            t_env = parse_ntc(m.group(11))
            now = time.time()
            with self.lock:
                if self.ambient_c is None and t_tip["valid"] and int(m.group(14)) == 0:
                    self.ambient_c = round(t_tip["temp_c"], 2)
                self.state.update(
                    {
                        "hx_ok": m.group(1) == "OK",
                        "hx_raw": int(m.group(2)),
                        "mass_g": float(m.group(3)),
                        "fz_n": float(m.group(4)),
                        "adxl_ok": m.group(5) == "OK",
                        "adxl_id": m.group(6),
                        "ax": float(m.group(7)),
                        "ay": float(m.group(8)),
                        "az": float(m.group(9)),
                        "t_tip": t_tip,
                        "t_env": t_env,
                        "lim_x": int(m.group(12)),
                        "lim_z": int(m.group(13)),
                        "heat_pct": int(m.group(14)),
                        "pos_x": float(m.group(15)),
                        "pos_z": float(m.group(16)),
                    }
                )
                self.last_update_ts = now
                self.history.append(
                    {
                        "t": round(now, 2),
                        "tip": t_tip["temp_c"],
                        "env": self.ambient_c,
                        "mass": float(m.group(3)),
                    }
                )
                preheat = self.preheat_active
                target = self.preheat_target_c
                cur_heat = int(m.group(14))

            if preheat:
                if not t_tip["valid"] or t_tip["temp_c"] is None:
                    self.set_preheat(False, target)
                else:
                    tc = t_tip["temp_c"]
                    if tc >= target:
                        if cur_heat != 0:
                            self.send_cmd("CMD:HEAT:0")
                    elif tc >= target - 1.5:
                        if cur_heat != 50:
                            self.send_cmd("CMD:HEAT:50")
                    else:
                        if cur_heat != 95:
                            self.send_cmd("CMD:HEAT:95")
            elif t_tip["valid"] and t_tip["temp_c"] is not None and t_tip["temp_c"] >= 55.0 and cur_heat > 0:
                self.log("⚠️ 超过 55°C 安全上限，强制关加热！")
                self.send_cmd("CMD:HEAT:0")
            return

        mf = FORCE_RE.search(line)
        if mf:
            with self.lock:
                self.probe_force_pts.append({"dz": float(mf.group(1)), "mass": float(mf.group(2)), "fz": float(mf.group(3))})
            return

        mt = THERM_RE.search(line)
        if mt:
            try:
                tip_v = float(mt.group(2))
            except ValueError:
                tip_v = None
            with self.lock:
                self.probe_therm_pts.append({"ms": int(mt.group(1)), "tip": tip_v, "mass": float(mt.group(3))})
            return

        md = DONE_RE.search(line)
        if md:
            with self.lock:
                rec = {
                    "ts": time.strftime("%H:%M:%S"),
                    "label": self.probe_label,
                    "ambient_c": self.ambient_c or 20.0,
                    "T0": float(md.group(1)),
                    "T2s": float(md.group(2)),
                    "dT2s": float(md.group(3)),
                    "slope": float(md.group(4)),
                    "Keq": float(md.group(5)),
                    "maxG": float(md.group(6)),
                    "dz": float(md.group(7)),
                    "vibRMS": float(md.group(8)),
                    "vibHF": float(md.group(9)),
                    "samples": int(md.group(10)),
                }
                pred, conf = classify_material(rec, self.probe_records)
                rec["pred"] = pred
                rec["conf"] = conf
                self.last_probe = rec
                self.probe_records.append(rec)
                self.probe_round_ok = True
                if self.probe_round_total <= 1:
                    self.probe_stage = f"完成：{pred} ({conf:.0f}%)"
                self.probe_round_event.set()
            self._append_csv(rec)
            self.log(f"✅ 探测完成 [{rec['label']}] -> 预测: {pred} | dT2s={rec['dT2s']:.2f}°C, Keq={rec['Keq']:.2f}N/mm, vibRMS={rec['vibRMS']:.4f}g")
            return

        if line.startswith("PROBE_ERR"):
            with self.lock:
                self.probe_round_ok = False
                self.preheat_active = False
                self.probe_stage = "未检测到试样接触（已自动关加热）"
                self.probe_round_event.set()
            self.send_cmd("CMD:HEAT:0")
            self.log(line)
            return

        if line.startswith("[MOVE:X]"):
            self.move_x_event.set()

        mb = BURST_RE.search(line)
        if mb:
            with self.lock:
                self.state["burst"] = {
                    "dur_ms": int(mb.group(1)),
                    "samples": int(mb.group(2)),
                    "hz": int(mb.group(3)),
                    "rms_g": float(mb.group(4)),
                    "ts": time.strftime("%H:%M:%S"),
                }
        self.log(line)

    def _reader_loop(self):
        self.connect(self.port_name)
        while not self._stop:
            with self.lock:
                s = self.ser
                conn = self.connected
            if not conn or s is None:
                time.sleep(1.5)
                self.connect(self.port_name)
                continue
            try:
                raw = s.readline()
                if raw:
                    line = raw.decode("utf-8", errors="replace").strip()
                    if line:
                        self._handle_line(line)
            except Exception as e:
                with self.lock:
                    self.connected = False
                    self.last_error = str(e)
                    try:
                        s.close()
                    except Exception:
                        pass
                    self.ser = None
                self.log(f"串口读取中断: {e}")
                time.sleep(1.0)

    def snapshot(self):
        now = time.time()
        if now - self._ports_ts > 5.0 or not self._cached_ports:
            self._cached_ports = [{"device": p.device, "desc": p.description} for p in serial.tools.list_ports.comports()]
            self._ports_ts = now
        ports = self._cached_ports
        with self.lock:
            return {
                "connected": self.connected,
                "port": self.port_name,
                "ports": ports,
                "ambient_c": self.ambient_c,
                "scale_center_x": self.scale_center_x,
                "preheat_active": self.preheat_active,
                "preheat_target_c": self.preheat_target_c,
                "probe_busy": self.probe_busy,
                "probe_stage": self.probe_stage,
                "probe_round_idx": self.probe_round_idx,
                "probe_round_total": self.probe_round_total,
                "batch_summary": self.batch_summary,
                "probe_force_pts": self.probe_force_pts[-80:],
                "probe_therm_pts": self.probe_therm_pts[-40:],
                "last_probe": self.last_probe,
                "probe_records": self.probe_records[-15:][::-1],
                "csv_path": str(CSV_PATH),
                "state": dict(self.state),
                "history": list(self.history),
                "logs": list(self.logs)[-45:],
            }


CTRL = TactileController()


class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        return

    def _send_json(self, code, obj):
        body = json.dumps(obj, ensure_ascii=False).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path in ("/", "/index.html"):
            data = HTML_PATH.read_bytes()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)
            return
        if self.path == "/api/state":
            self._send_json(200, CTRL.snapshot())
            return
        self.send_error(404)

    def do_POST(self):
        length = int(self.headers.get("Content-Length", "0") or "0")
        raw = self.rfile.read(length) if length > 0 else b"{}"
        try:
            payload = json.loads(raw.decode("utf-8"))
        except Exception:
            payload = {}

        if self.path == "/api/cmd":
            ok, err = CTRL.send_cmd(str(payload.get("cmd", "")))
            self._send_json(200 if ok else 400, {"ok": ok, "error": err})
            return
        if self.path == "/api/preheat":
            CTRL.set_preheat(bool(payload.get("active", False)), float(payload.get("target_c", 38.0)))
            self._send_json(200, {"ok": True})
            return
        if self.path == "/api/lock_ambient":
            ok, val = CTRL.lock_ambient()
            self._send_json(200 if ok else 400, {"ok": ok, "ambient_c": val})
            return
        if self.path == "/api/save_center":
            ok, cx = CTRL.save_scale_center()
            self._send_json(200 if ok else 400, {"ok": ok, "scale_center_x": cx})
            return
        if self.path == "/api/goto_center":
            ok, err = CTRL.goto_scale_center()
            self._send_json(200 if ok else 400, {"ok": ok, "error": err})
            return
        if self.path == "/api/probe":
            ok, err = CTRL.start_auto_probe(
                label=str(payload.get("label", "未知盲测")),
                do_preheat=bool(payload.get("do_preheat", True)),
                target_c=float(payload.get("target_c", 38.0)),
                target_g=float(payload.get("target_g", 250.0)),
                hold_ms=int(payload.get("hold_ms", 2000)),
                slide_mm=float(payload.get("slide_mm", 10.0)),
                repeat_count=int(payload.get("repeat_count", 1)),
                interval_s=float(payload.get("interval_s", 3.0)),
            )
            self._send_json(200 if ok else 400, {"ok": ok, "error": err})
            return
        if self.path == "/api/stop_probe":
            ok, err = CTRL.stop_probe()
            self._send_json(200, {"ok": ok, "error": err})
            return
        if self.path == "/api/reconnect":
            ok, err = CTRL.connect(payload.get("port"))
            self._send_json(200 if ok else 400, {"ok": ok, "error": err})
            return
        self.send_error(404)


if __name__ == "__main__":
    srv = ThreadingHTTPServer(("127.0.0.1", PORT), Handler)
    print(f"Tactile-ProjA Control Panel V2 listening on http://127.0.0.1:{PORT}/", flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
