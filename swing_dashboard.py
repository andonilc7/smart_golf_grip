#!/usr/bin/env python3
"""
Swing dashboard for the smart golf grip (9 x 7 velostat matrix + LSM6DSOX IMU on a
Seeed XIAO ESP32C3 running tactile_stream.ino).

Runs a local web app (Dash + Plotly) that reads the grip over USB serial, detects
each swing with the IMU, saves it to swings/ as JSON, and plays it back with a
stick-figure golfer, the tapered pressure map, a sweet-spot gauge and a timeline.

    python swing_dashboard.py                    live, port from dashboard_config.json
    python swing_dashboard.py --port /dev/cu.usbmodem1101
    python swing_dashboard.py --replay           synthetic grip: a new fake swing every ~10 s
    python swing_dashboard.py --replay swings/X.json   stream a saved swing through detection
    python swing_dashboard.py --measure          print the real frame / IMU rate, then exit
    python swing_dashboard.py --generate 4       headless: make 4 synthetic swings, check detection
    python swing_dashboard.py --verify FILE.json headless: re-detect a saved swing, compare events

Then open http://127.0.0.1:8050 (opened automatically unless --no-browser).
The swing file format is documented in README.md ("Swing file format").
"""
import argparse
import copy
import json
import math
import os
import re
import sys
import threading
import time
import webbrowser
from collections import deque
from datetime import datetime
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
DEFAULT_CONFIG = HERE / "dashboard_config.json"
NO_IMU_HINT = "check IMU SDA (D0), SCL (D5), VIN and GND, or look for #IMU lines in the serial output"
FORMAT_NAME = "smart-golf-grip-swing"
FORMAT_VERSION = 1
PHASES = ["address", "backswing", "top", "downswing", "impact", "follow_through"]
PHASE_LABELS = {"address": "Address", "backswing": "Backswing", "top": "Top / transition",
                "downswing": "Downswing", "impact": "Impact", "follow_through": "Follow-through"}
G = 9.80665
# LSM6DSOX true full scale: the "2000 dps" setting is 70 mdps/LSB x 32767 = 2293.7 dps.
GYRO_FULL_SCALE = {125: 4.375e-3 * 32767, 250: 8.75e-3 * 32767, 500: 17.5e-3 * 32767,
                   1000: 35e-3 * 32767, 2000: 70e-3 * 32767}
ACCEL_MG_PER_LSB = {2: 0.061, 4: 0.122, 8: 0.244, 16: 0.488}

# Built-in fallbacks; dashboard_config.json overrides every key it contains.
DEFAULTS = {
    "serial": {"port": "auto", "baud": 460800},
    "sensor": {"rows": 9, "cols": 7, "a0_at_butt": True, "b0_on_right": True,
               "top_width_mm": 80.0, "bottom_width_mm": 63.8, "length_mm": 135.0, "adc_max": 4095},
    "hands": {"handedness": "right", "split_row": 5},
    "imu": {"accel_range_g": 16, "gyro_range_dps": 2000, "odr_hz": 833, "clip_fraction": 0.995},
    "capture": {"pre_impact_s": 2.0, "post_impact_s": 1.0, "buffer_s": 12.0,
                "swings_dir": "swings", "demo_swings_dir": "swings_demo"},
    "detection": {"still_gyro_rads": 0.6, "still_min_s": 0.3, "start_gyro_rads": 1.2,
                  "impact_min_gyro_rads": 12.0, "backswing_min_s": 0.35, "backswing_max_s": 2.5,
                  "downswing_max_s": 0.6, "impact_search_s": 0.08, "impact_phase_half_s": 0.03,
                  "top_fraction": 0.2, "top_max_half_s": 0.15, "smoothing_s": 0.02,
                  "jolt_min_ms3": 8000.0, "jolt_ratio": 4.0, "pressure_spike_window_s": 0.06},
    "manual": {"countdown_s": 3.0, "max_s": 12.0, "stop_still_s": 1.0, "move_gyro_rads": 0.8,
               "min_rotation_deg": 180.0, "start_fraction": 0.12, "still_fraction": 0.06,
               "smoothing_s": 0.05, "backswing_min_s": 0.15, "backswing_max_s": 8.0,
               "downswing_max_s": 4.0, "top_max_half_s": 0.3, "keep_before_takeaway_s": 1.0,
               "keep_after_finish_s": 0.5},
    "noise": {"node_deadband_pct": 0.0, "moving_average_frames": 0, "display_smoothing": "off",
              "sensitivity_pct": 100.0},
    "calibration_procedure": {"baseline_s": 3.0, "max_squeeze_s": 5.0, "address_s": 3.0, "settle_s": 0.5,
                              "warmup_swings": 3, "min_node_span_adc": 150, "max_percentile": 98},
    "sweet_spot": {"phases": {}},
    "scoring": {"green_min_fraction": 0.7, "yellow_min_fraction": 0.4,
                "steadiness_full_scale_pct": 25.0},
    "active_player": None,
    "players": {},
}


# ============================================================================ config
def deep_merge(base, over):
    out = copy.deepcopy(base)
    for k, v in (over or {}).items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k] = deep_merge(out[k], v)
        else:
            out[k] = copy.deepcopy(v)
    return out


def load_config(path):
    path = Path(path)
    user = json.loads(path.read_text()) if path.exists() else {}
    return deep_merge(DEFAULTS, user)


def dumps_pretty(obj):
    """Indented JSON, but numeric lists stay on one line (calibration arrays)."""
    s = json.dumps(obj, indent=2)
    return re.sub(r"\[\s+([-+0-9.eE,\s]+?)\s+\]",
                  lambda m: "[" + ", ".join(x.strip() for x in m.group(1).split(",")) + "]", s)


def write_atomic(path, text):
    path = Path(path)
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(text)
    os.replace(tmp, path)


def clip_limits(cfg):
    imu = cfg["imu"]
    f = imu["clip_fraction"]
    gyro = GYRO_FULL_SCALE.get(int(imu["gyro_range_dps"]), imu["gyro_range_dps"] * 1.1468) * math.pi / 180
    accel = ACCEL_MG_PER_LSB.get(int(imu["accel_range_g"]), imu["accel_range_g"] / 32.768) * 1e-3 * 32767 * G
    return {"gyro_rads": gyro * f, "accel_ms2": accel * f,
            "gyro_full_scale_rads": gyro, "accel_full_scale_ms2": accel}


# ========================================================================== geometry
def build_cells(rows, cols, top_w, bottom_w, length):
    """Copy of heatmap.build_cells(), taking the layout as arguments instead of module
    constants. Returns 4-corner polygons in display order (row r from the butt end,
    column c from the left) plus the width(y) function. y grows toward the club head."""
    def width(y):
        return top_w + (bottom_w - top_w) * y / length

    def x(y, c):
        w = width(y)
        return -w / 2 + c * w / cols

    cells, centers = [], []
    for r in range(rows):
        y0, y1 = r * length / rows, (r + 1) * length / rows
        for c in range(cols):
            poly = [(x(y0, c), y0), (x(y0, c + 1), y0), (x(y1, c + 1), y1), (x(y1, c), y1)]
            cells.append(poly)
            centers.append((float(np.mean([p[0] for p in poly])), (y0 + y1) / 2))
    return cells, centers, width


def display_node_index(sensor):
    """For each display cell (r, c) in row-major order, the stream index a*cols+b.
    Same mapping as heatmap.to_display(): butt end on top, B0 on the right if b0_on_right."""
    rows, cols = sensor["rows"], sensor["cols"]
    out = []
    for r in range(rows):
        a = r if sensor["a0_at_butt"] else rows - 1 - r
        for c in range(cols):
            b = cols - 1 - c if sensor["b0_on_right"] else c
            out.append(a * cols + b)
    return out


def lead_mask(cfg):
    """Boolean mask over stream indices: True = lead-hand node (rows nearest the butt)."""
    s, split = cfg["sensor"], cfg["hands"]["split_row"]
    rows, cols = s["rows"], s["cols"]
    m = np.zeros(rows * cols, bool)
    for a in range(rows):
        from_butt = a if s["a0_at_butt"] else rows - 1 - a
        if from_butt < split:
            m[a * cols:(a + 1) * cols] = True
    return m


def check_heatmap_layout(cfg):
    """Confirm the copied layout logic still agrees with heatmap.py."""
    try:
        import heatmap as hm
    except Exception as e:  # pragma: no cover
        return f"could not import heatmap.py for the layout check ({e})"
    s = cfg["sensor"]
    if (hm.LONG_LEADS, hm.WIDE_LEADS) != (s["rows"], s["cols"]):
        return (f"grid {s['rows']}x{s['cols']} differs from heatmap.py's "
                f"{hm.LONG_LEADS}x{hm.WIDE_LEADS} (fine if intended)")
    notes = []
    if (hm.TOP_WIDTH, hm.BOTTOM_WIDTH, hm.LENGTH) == (s["top_width_mm"], s["bottom_width_mm"], s["length_mm"]):
        mine, _, _ = build_cells(s["rows"], s["cols"], s["top_width_mm"], s["bottom_width_mm"], s["length_mm"])
        theirs, _, _ = hm.build_cells()
        if not np.allclose(np.array(mine), np.array(theirs)):
            return "MISMATCH: trapezoid cells differ from heatmap.build_cells()"
        notes.append("cells identical")
    else:
        notes.append("dimensions differ from heatmap.py (fine if measured)")
    if (hm.A0_AT_TOP, hm.B0_ON_RIGHT) == (s["a0_at_butt"], s["b0_on_right"]):
        m = np.arange(s["rows"] * s["cols"]).reshape(s["rows"], s["cols"])
        if list(hm.to_display(m).ravel()) != display_node_index(s):
            return "MISMATCH: node orientation differs from heatmap.to_display()"
        notes.append("orientation identical")
    else:
        notes.append("orientation flags differ from heatmap.py")
    return "matches heatmap.py (" + ", ".join(notes) + ")"


# ===================================================================== stream parsing
class LineParser:
    """Parses tactile_stream.ino lines. A 'T,<start_us>,<end_us>' line timestamps the
    next F or I line. Without T lines (old firmware) host arrival time is used."""

    def __init__(self, n_nodes):
        self.n = n_nodes
        self.pending = None
        self.last_raw = None
        self.wraps = 0
        self.device_time = None   # True once a T line is seen
        self.host_t0 = None
        self.stats = {"F": 0, "I": 0, "T": 0, "status": 0, "bad": 0, "untimed": 0}

    def _unwrap(self, us):
        if self.last_raw is not None and us < self.last_raw - 2 ** 31:
            self.wraps += 1
        elif self.last_raw is not None and us > self.last_raw + 2 ** 31 and self.wraps:
            return (self.wraps - 1) * 2 ** 32 + us     # late value from before a wrap
        self.last_raw = us
        return self.wraps * 2 ** 32 + us

    def _times(self, host_t):
        if self.pending is not None:
            t0, t1 = self.pending
            self.pending = None
            return t0, t1
        self.stats["untimed"] += 1
        if self.host_t0 is None:
            self.host_t0 = host_t
        t = host_t - self.host_t0
        return t, t

    def feed(self, line, host_t):
        if not line:
            return None
        try:
            if line.startswith("T,"):
                a, b = line[2:].split(",")[:2]
                self.pending = (self._unwrap(int(a)) / 1e6, self._unwrap(int(b)) / 1e6)
                self.device_time = True
                self.stats["T"] += 1
                return None
            if line.startswith("F,"):
                parts = line[2:].split(",")
                if len(parts) != self.n:
                    raise ValueError("wrong length")
                vals = np.array(parts, dtype=np.int32)
                t0, t1 = self._times(host_t)
                self.stats["F"] += 1
                return ("F", t0, t1, vals)
            if line.startswith("I,"):
                v = [float(x) for x in line[2:].split(",")]
                if len(v) != 6:
                    raise ValueError("wrong length")
                t0, t1 = self._times(host_t)
                self.stats["I"] += 1
                return ("I", t0, t1, v)
            if line.startswith("#"):
                self.stats["status"] += 1
                return ("S", line[1:].strip())
        except ValueError:
            self.pending = None
            self.stats["bad"] += 1
        return None


# ======================================================================= calibration
def auto_profile(base, cfg, player=None):
    """Uncalibrated fallback like heatmap.py: 100% = ADC max."""
    span = np.maximum(cfg["sensor"]["adc_max"] - base, 1.0)
    lm = lead_mask(cfg)
    return {"player": player or "Uncalibrated", "handedness": cfg["hands"]["handedness"],
            "calibrated": False, "source": "auto-baseline", "created_at": now_iso(),
            "baseline": base.round(2).tolist(), "max": (base + span).round(2).tolist(),
            "span": span.round(2).tolist(), "total_max_adc": float(span.sum()),
            "lead_max_adc": float(span[lm].sum()), "trail_max_adc": float(span[~lm].sum()),
            "address": None, "imu_rest": None, "detection": None, "warmup": None}


def calib_baseline(raw):
    return {"baseline": raw.mean(0), "noise_adc": float(raw.std(0).mean()), "frames": len(raw)}


def calib_max(raw, base, cfg):
    cp = cfg["calibration_procedure"]
    lm = lead_mask(cfg)
    mx = np.percentile(raw, cp["max_percentile"], axis=0)
    span = np.maximum(mx - base, cp["min_node_span_adc"])
    d = np.clip(raw - base, 0, None)
    return {"max": mx, "span": span, "total_max_adc": float(d.sum(1).max()),
            "lead_max_adc": float(d[:, lm].sum(1).max()), "trail_max_adc": float(d[:, ~lm].sum(1).max()),
            "responded": int((mx - base >= cp["min_node_span_adc"]).sum()), "frames": len(raw)}


def calib_address(raw, acc, gyr, norm):
    tot, lead, trail, share = norm.totals(raw)
    out = {"total_pct": float(tot.mean()), "lead_pct": float(lead.mean()),
           "trail_pct": float(trail.mean()), "lead_share": float(np.nanmean(share)), "frames": len(raw)}
    rest = None
    if len(gyr) > 10:
        bias = gyr.mean(0)
        rest = {"gravity_ms2": acc.mean(0).round(3).tolist(), "gyro_bias_rads": bias.round(4).tolist(),
                "gyro_noise_rads": float(np.linalg.norm(gyr - bias, axis=1).std() +
                                         np.linalg.norm(gyr - bias, axis=1).mean()),
                "samples": len(gyr)}
    return out, rest


def tune_from_warmup(results, rest, det):
    peaks = np.array([r["peak_gyro_rads"] for r in results])
    backs = np.array([r["backswing_peak_rads"] for r in results])
    noise = rest["gyro_noise_rads"] if rest else 0.05
    tuned = {
        "still_gyro_rads": round(float(max(0.3, min(det["still_gyro_rads"], 6 * noise + 0.2))), 3),
        "start_gyro_rads": round(float(max(4 * noise + 0.3, 0.1 * np.median(backs))), 3),
        "impact_min_gyro_rads": round(float(max(6.0, 0.5 * np.median(peaks))), 3),
    }
    info = {"swings": len(results), "median_peak_gyro_rads": round(float(np.median(peaks)), 3),
            "median_backswing_peak_rads": round(float(np.median(backs)), 3),
            "median_backswing_s": round(float(np.median([r["backswing_s"] for r in results])), 3),
            "median_downswing_s": round(float(np.median([r["downswing_s"] for r in results])), 3)}
    return tuned, info


class Norm:
    """Turns raw ADC frames into % of the player's calibrated range."""

    def __init__(self, profile, cfg):
        self.p = profile
        self.base = np.array(profile["baseline"], float)
        self.span = np.maximum(np.array(profile["span"], float), 1.0)
        self.lm = lead_mask(cfg)
        self.tmax = max(profile["total_max_adc"], 1.0)
        self.lmax = max(profile["lead_max_adc"], 1.0)
        self.trmax = max(profile["trail_max_adc"], 1.0)
        self.deadband = float(cfg["noise"]["node_deadband_pct"])

    def nodes(self, raw):
        return (np.asarray(raw, float) - self.base) / self.span * 100.0

    def totals(self, raw, deadband=None):
        raw = np.atleast_2d(np.asarray(raw, float))
        d = np.clip(raw - self.base, 0, None)
        db = self.deadband if deadband is None else deadband
        if db > 0:
            d[(d / self.span * 100.0) < db] = 0
        ls, ts = d[:, self.lm].sum(1), d[:, ~self.lm].sum(1)
        with np.errstate(invalid="ignore", divide="ignore"):
            share = np.where(ls + ts > 0, ls / (ls + ts), np.nan)
        return d.sum(1) / self.tmax * 100, ls / self.lmax * 100, ts / self.trmax * 100, share


# ========================================================================= detection
def moving_average(x, n):
    x = np.asarray(x, float)
    if n <= 1 or len(x) < 2:
        return x.copy()
    k = np.ones(n) / n
    if x.ndim == 1:
        return np.convolve(np.pad(x, (n // 2, n - 1 - n // 2), mode="edge"), k, "valid")
    return np.column_stack([moving_average(x[:, i], n) for i in range(x.shape[1])])


def runs(mask):
    """(start, end) index pairs of contiguous True runs (end inclusive)."""
    m = np.concatenate([[False], mask, [False]]).astype(int)
    d = np.diff(m)
    return list(zip(np.where(d == 1)[0], np.where(d == -1)[0] - 1))


def manual_det(det, peak, noise, man):
    """Detection settings for a Record-button swing: the speed thresholds scale with
    this swing's own peak rotation, so a slow swing is analysed like a fast one."""
    d = dict(det)
    d.update({
        "smoothing_s": man["smoothing_s"],
        "start_gyro_rads": round(max(man["start_fraction"] * peak, 3 * noise + 0.1), 3),
        "still_gyro_rads": round(max(man["still_fraction"] * peak, 2 * noise + 0.1), 3),
        "backswing_min_s": man["backswing_min_s"], "backswing_max_s": man["backswing_max_s"],
        "downswing_max_s": man["downswing_max_s"], "top_max_half_s": man["top_max_half_s"],
        "axis_window_s": man["backswing_max_s"],
    })
    return d


def analyze_swing(it, gyro, accel, fr_t, total_pct, det, clip, bias, t_first, pre_s, post_s,
                  manual=None):
    """Find takeaway, top, impact and finish around one candidate swing.
    Auto mode: t_first = first IMU time whose |gyro| exceeded impact_min. The analysis
    window is fixed relative to t_first, so live detection and replay give the same answer.
    Manual mode (Record button): manual = {"t0", "t1", "noise", "settings"}; the window is
    t0..t1, the peak is the fastest moment in it, and thresholds come from manual_det()."""
    if manual:
        lo, hi = manual["t0"], manual["t1"]
    else:
        lo, hi = t_first - pre_s - 1.5, t_first + post_s + 0.35
    m = (it >= lo) & (it <= hi)
    it, gyro, accel = it[m], gyro[m], accel[m]
    if len(it) < 30:
        return {"valid": False, "reason": f"only {len(it)} IMU samples in the window (need 30); "
                                          "is the IMU sending data? " + NO_IMU_HINT}
    dt = np.diff(it)
    rate = 1.0 / max(np.median(dt), 1e-4)
    g = gyro - np.asarray(bias)
    if manual:
        nsm = max(1, int(round(manual["settings"]["smoothing_s"] * rate)))
        wmag = moving_average(np.linalg.norm(g, axis=1), nsm)
        ipk = int(np.argmax(wmag))
        det = manual_det(det, float(wmag[ipk]), manual["noise"], manual["settings"])
        i_first, j_end = 0, len(it) - 1
        post_s = hi - it[ipk]
    else:
        nsm = max(1, int(round(det["smoothing_s"] * rate)))
        wmag = moving_average(np.linalg.norm(g, axis=1), nsm)
        i_first = int(np.searchsorted(it, t_first))
        j_end = max(i_first + 1, int(np.searchsorted(it, t_first + 0.3)))
        ipk = i_first + int(np.argmax(wmag[i_first:j_end]))

    gclip = (np.abs(gyro) >= clip["gyro_rads"]).any(1)
    aclip = (np.abs(accel) >= clip["accel_ms2"]).any(1)
    clip_run = None
    for s, e in runs(gclip):
        if s <= j_end and e >= i_first and (clip_run is None or e - s > clip_run[1] - clip_run[0]):
            clip_run = (int(s), int(e))
    if clip_run:
        ref_t, ref_method = (it[clip_run[0]] + it[clip_run[1]]) / 2, "gyro_clip_center"
    else:
        ref_t, ref_method = it[ipk], "gyro_peak"

    sel = (it >= it[ipk] - det.get("axis_window_s", 1.5)) & (it <= it[ipk]) & (wmag > det["start_gyro_rads"])
    if sel.sum() < 10:
        return {"valid": False, "reason": "too little rotation before the peak"}
    _, _, vt = np.linalg.svd(g[sel], full_matrices=False)
    axis = vt[0]
    if g[ipk] @ axis < 0:
        axis = -axis
    ws = moving_average(g @ axis, nsm)          # signed swing-plane angular velocity

    neg = np.where(ws[:ipk] <= 0)[0]
    if not neg.size:
        return {"valid": False, "reason": "no rotation reversal (top) before the downswing"}
    k = int(neg[-1])
    top_t = it[k] + (it[k + 1] - it[k]) * (-ws[k]) / max(ws[k + 1] - ws[k], 1e-9)
    b_lo = int(np.searchsorted(it, top_t - det["backswing_max_s"] - 0.5))
    if k + 1 - b_lo < 3:
        return {"valid": False, "reason": "backswing not in buffer"}
    ibmin = b_lo + int(np.argmin(ws[b_lo:k + 1]))
    bmin = ws[ibmin]
    if bmin > -det["start_gyro_rads"]:
        return {"valid": False, "reason": "no backswing rotation"}

    thr = det["top_fraction"] * abs(bmin)
    a = k
    while a > ibmin and abs(ws[a]) < thr and it[a] > top_t - det["top_max_half_s"]:
        a -= 1
    b = k + 1
    while b < ipk and abs(ws[b]) < thr and it[b] < top_t + det["top_max_half_s"]:
        b += 1
    top_start, top_end = float(min(it[a], top_t)), float(max(it[b], top_t))

    still_idx = np.where(wmag[:ibmin] < det["still_gyro_rads"])[0]
    address_found = bool(still_idx.size)
    if address_found:
        # The threshold crossing is late; walk back to where motion rose above the
        # resting level measured just before it.
        i = int(still_idx[-1])
        r0 = int(np.searchsorted(it, it[i] - det["still_min_s"]))
        rest_level = float(np.median(wmag[r0:i + 1])) if i > r0 else float(wmag[i])
        floor = 1.5 * rest_level + 0.05
        while i > 0 and wmag[i] > floor and it[i] > it[still_idx[-1]] - 0.3:
            i -= 1
        takeaway_t = float(it[i])
    else:
        takeaway_t = float(it[0])
    backswing_s = top_t - takeaway_t

    # impact: accel jolt near the gyro peak / clipped stretch
    srch = det["impact_search_s"]
    w_lo, w_hi = ((it[clip_run[0]] - srch, it[clip_run[1]] + srch) if clip_run else (ref_t - srch, ref_t + srch))
    jerk = np.linalg.norm(np.diff(accel, axis=0), axis=1) / np.maximum(dt, 2e-4)
    jt = (it[1:] + it[:-1]) / 2
    win = (jt >= w_lo) & (jt <= w_hi)
    ds = (jt >= top_t) & (jt < w_lo)
    base_jerk = float(np.median(jerk[ds])) if ds.sum() > 3 else float(np.median(jerk))
    impact_t, method, jolt = float(ref_t), ref_method, None
    if win.any():
        idx = np.where(win)[0]
        jm = idx[int(np.argmax(jerk[idx]))]
        jolt = float(jerk[jm])
        if jolt >= det["jolt_min_ms3"] and jolt >= det["jolt_ratio"] * base_jerk:
            impact_t, method = float(jt[jm]), "accel_jolt"
    downswing_s = impact_t - top_t
    if manual:
        post_s = hi - impact_t

    if not (det["backswing_min_s"] <= backswing_s <= det["backswing_max_s"]) and address_found:
        return {"valid": False, "reason": f"backswing {backswing_s:.2f}s out of range"}
    if not (0 < downswing_s <= det["downswing_max_s"]):
        return {"valid": False, "reason": f"downswing {downswing_s:.2f}s out of range"}

    cues = [method]
    if method == "accel_jolt" and abs(ref_t - impact_t) <= srch + (
            (it[clip_run[1]] - it[clip_run[0]]) / 2 if clip_run else 0):
        cues.append(ref_method)
    if fr_t is not None and len(fr_t) > 3:
        dp = np.diff(total_pct) / np.maximum(np.diff(fr_t), 1e-4)
        pt = (fr_t[1:] + fr_t[:-1]) / 2
        pw = (pt >= top_t) & (pt <= impact_t + 0.15)
        if pw.any():
            ip = np.where(pw)[0][int(np.argmax(dp[pw]))]
            if dp[ip] > 0 and abs(pt[ip] - impact_t) <= det["pressure_spike_window_s"]:
                cues.append("pressure_spike")

    finish_t = None
    n_still = max(2, int(det["still_min_s"] * rate))
    after = np.where((it > impact_t + det["impact_phase_half_s"]) & (it <= impact_t + post_s))[0]
    quiet = wmag < det["still_gyro_rads"]
    for i in after:
        if i + n_still <= len(it) and it[min(i + n_still, len(it) - 1)] <= impact_t + post_s + 0.35 \
                and quiet[i:i + n_still].all():
            finish_t = float(it[i])
            break

    # swing progress for the golfer: 0 address, 1 top, 2 impact, 3 finish
    absw = np.abs(ws)
    cum = np.concatenate([[0.0], np.cumsum((absw[1:] + absw[:-1]) / 2 * dt)])
    prog = np.zeros(len(it))
    end_t = finish_t if finish_t is not None else impact_t + post_s

    def seg(t0, t1, p0, p1):
        mm = (it >= t0) & (it <= t1)
        c0, c1 = np.interp(t0, it, cum), np.interp(t1, it, cum)
        prog[mm] = p0 + (cum[mm] - c0) / max(c1 - c0, 1e-9) * (p1 - p0)

    seg(takeaway_t, top_t, 0, 1)
    seg(top_t, impact_t, 1, 2)
    seg(impact_t, end_t, 2, 3)
    prog[it > end_t] = 3.0

    return {"valid": True, "takeaway": takeaway_t, "address_found": address_found,
            "top": float(top_t), "top_start": top_start, "top_end": top_end,
            "impact": impact_t, "impact_method": method, "impact_cues": cues, "jolt_ms3": jolt,
            "gyro_ref_t": float(ref_t), "finish": finish_t,
            "backswing_s": float(backswing_s), "downswing_s": float(downswing_s),
            "peak_gyro_rads": float(wmag[ipk]), "backswing_peak_rads": float(abs(bmin)),
            "gyro_clipped": bool(clip_run), "accel_clipped_near_impact":
                bool(aclip[(it >= impact_t - 0.05) & (it <= impact_t + 0.05)].any()),
            "swing_axis": axis.round(4).tolist(),
            "prog_t": it, "prog": prog, "det": det}


def build_phases(res, w_lo, w_hi, det):
    h = det["impact_phase_half_s"]
    imp = res["impact"]
    bounds = [("address", w_lo, res["takeaway"]), ("backswing", res["takeaway"], res["top_start"]),
              ("top", res["top_start"], res["top_end"]), ("downswing", res["top_end"], imp - h),
              ("impact", imp - h, imp + h), ("follow_through", imp + h, w_hi)]
    out = []
    for name, a, b in bounds:
        a, b = max(a, w_lo), min(b, w_hi)
        if b > a:
            out.append({"name": name, "start": a, "end": b})
    return out


def phase_of(t, phases):
    names = np.empty(len(t), dtype=object)
    names[:] = phases[0]["name"] if phases else "address"
    for p in phases:
        names[(t >= p["start"]) & (t <= p["end"])] = p["name"]
    return names


def band(cfg, phase, metric):
    b = cfg["sweet_spot"].get("phases", {}).get(phase, {}).get(metric)
    return (b["low"], b["high"]) if b else None


def compute_metrics(t, total, lead, trail, share, phases, takeaway, profile, cfg):
    names = phase_of(t, phases)
    frac = {}
    for metric, series in (("total", total), ("lead", lead), ("trail", trail)):
        ok, n = 0, 0
        for v, ph in zip(series, names):
            bnd = band(cfg, ph, metric)
            if bnd:
                n += 1
                ok += bnd[0] <= v <= bnd[1]
        frac[metric] = round(ok / n, 4) if n else None
    sc = cfg["scoring"]
    f = frac["total"] or 0.0
    dot = "green" if f >= sc["green_min_fraction"] else "yellow" if f >= sc["yellow_min_fraction"] else "red"
    addr = profile.get("address") if profile else None
    if addr:
        ref, ref_src = addr["total_pct"], "calibrated_address"
    else:
        am = names == "address"
        ref, ref_src = (float(total[am].mean()), "this_swing_address") if am.any() else (float(total[0]), "first_frame")
    sw = t >= takeaway
    drift = total[sw] - ref if sw.any() else np.zeros(1)
    rms = float(np.sqrt(np.mean(drift ** 2)))
    return {"peak_total_pct": round(float(total.max()), 1),
            "peak_lead_pct": round(float(lead.max()), 1), "peak_trail_pct": round(float(trail.max()), 1),
            "mean_lead_share": round(float(np.nanmean(share)), 3) if np.isfinite(share).any() else None,
            "sweet_spot_fraction": frac, "sweet_spot_dot": dot,
            "steadiness": {"reference_total_pct": round(ref, 1), "reference": ref_src,
                           "rms_drift_pct": round(rms, 2), "max_drift_pct": round(float(np.abs(drift).max()), 2),
                           "score": round(max(0.0, 100 - 100 * rms / sc["steadiness_full_scale_pct"]), 1)}}


# ========================================================================= synthetic
def _rot(v, k, a):
    """Rodrigues rotation of vector v about unit axis k by angle a."""
    return v * math.cos(a) + np.cross(k, v) * math.sin(a) + k * (k @ v) * (1 - math.cos(a))


def _smooth_interp(t, ts, vs):
    """Piecewise smoothstep interpolation through keyframes (ts ascending)."""
    if t <= ts[0]:
        return np.array(vs[0], float)
    for i in range(len(ts) - 1):
        if t <= ts[i + 1]:
            u = (t - ts[i]) / max(ts[i + 1] - ts[i], 1e-9)
            u = u * u * (3 - 2 * u)
            return np.array(vs[i], float) * (1 - u) + np.array(vs[i + 1], float) * u
    return np.array(vs[-1], float)


# Grip-pressure keyframes (lead, trail) as fractions of max squeeze, by swing event.
# 'steady' follows the reported pro pattern, 'late_squeeze' the high-handicap one.
PATTERNS = {
    "steady": {"address": (0.50, 0.40), "mid_back": (0.50, 0.40), "top": (0.52, 0.30),
               "mid_down": (0.56, 0.33), "impact": (0.66, 0.42), "post": (0.58, 0.36),
               "late": (0.50, 0.34), "finish": (0.46, 0.30)},
    "late_squeeze": {"address": (0.20, 0.26), "mid_back": (0.22, 0.30), "top": (0.32, 0.50),
                     "mid_down": (0.55, 0.80), "impact": (0.75, 0.98), "post": (0.72, 0.92),
                     "late": (0.66, 0.85), "finish": (0.60, 0.80)},
}


class SyntheticGrip:
    """Generates the exact serial lines tactile_stream.ino would send for a realistic
    golfer: address, backswing, top, downswing (gyro clips at full speed), an impact
    jolt, follow-through and finish, with crosstalk, noise and release lag on the
    pressure side. Device time starts just before the 32-bit micros() wrap so the
    unwrap logic is exercised."""
    ROW_S, IMU_S, GAP_S = 0.00135, 0.00040, 0.0021

    def __init__(self, cfg, seed=7, start_us=2 ** 32 - 4_000_000):
        s = cfg["sensor"]
        self.rows, self.cols = s["rows"], s["cols"]
        self.adc_max = s["adc_max"]
        self.clip = clip_limits(cfg)
        self.split = cfg["hands"]["split_row"]
        self.a0_at_butt = s["a0_at_butt"]
        self.rng = np.random.default_rng(seed)
        self.base = self.rng.uniform(120, 380, self.rows * self.cols)
        self.w_lead, self.w_trail = self._hand_maps()
        self.sq_lead, self.sq_trail = self.w_lead ** 0.7, self.w_trail ** 0.7
        self.sw_lead = self.w_lead ** 1.2 * self.sq_lead.sum() / (self.w_lead ** 1.2).sum()
        self.sw_trail = self.w_trail ** 1.2 * self.sq_trail.sum() / (self.w_trail ** 1.2).sum()
        self.S = 1900.0
        self.us0 = start_us
        self.t = 0.0
        self.last_t = 0.0
        self.levels = np.zeros(2)
        self.prev_levels = np.zeros(2)
        self.theta = 0.0
        self.axis = np.array([0.15, 0.25, 0.95]) / np.linalg.norm([0.15, 0.25, 0.95])
        sh = np.array([1.0, 0.0, 0.0])
        self.shaft = sh - self.axis * (self.axis @ sh)
        self.shaft /= np.linalg.norm(self.shaft)
        self.g_hold = G * np.array([0.70, 0.10, 0.70]) / np.linalg.norm([0.70, 0.10, 0.70])
        self.g_flat = G * np.array([0.05, 0.0, 1.0]) / np.linalg.norm([0.05, 0.0, 1.0])
        self.bias = np.array([0.008, -0.005, 0.010])
        self.scenario = "auto"
        self.segments = deque()
        self.cur = None
        self.cycle = 0
        self.truth = []
        self.prev_ws = 0.0

    def _hand_maps(self):
        rows, cols = self.rows, self.cols
        r = np.arange(rows)[:, None] if self.a0_at_butt else (rows - 1 - np.arange(rows))[:, None]
        c = np.arange(cols)[None, :]

        def blobs(spec):
            m = np.zeros((rows, cols))
            for rr, cc, amp in spec:
                dc = np.minimum(np.abs(c - cc), cols - np.abs(c - cc))   # wraps around the grip
                m += amp * np.exp(-((r - rr) ** 2 + dc ** 2) / (2 * 0.85 ** 2))
            return m
        sc = self.split / 5.0
        lead = blobs([(0.8 * sc, 3.5, 1.0), (2.5 * sc, 1.0, 0.9), (3.5 * sc, 5.5, 0.7), (3.8 * sc, 3.2, 0.6)])
        trail = blobs([(self.split + 0.8, 3.0, 0.7), (self.split + 2.0, 1.0, 0.9),
                       (self.split + 3.2, 5.5, 0.6), (self.split + 3.8, 3.5, 0.5)])
        from_butt = np.broadcast_to(r, (rows, cols))
        lead[from_butt >= self.split] *= 0.15     # a hand's pressure bleeds only slightly
        trail[from_butt < self.split] *= 0.15
        return (lead / lead.max()).ravel(), (trail / trail.max()).ravel()

    # ---------------------------------------------------------------- scenario plan
    def set_scenario(self, name):
        self.scenario = name
        self.segments.clear()
        self.cur = None

    def _plan(self, t0):
        sc = self.scenario
        if sc == "slow":
            segs = [("address", 4.2, {"pattern": "steady"}),       # covers the 3 s countdown
                    ("swing", 2.0, {"pattern": "steady", "speed": 0.15}),
                    ("hold", 3.0, {"pattern": "steady"})] + [("hold", 3.0, {"pattern": "steady"})] * 3
        elif sc in ("auto", "warmup"):
            pattern = "steady" if sc == "warmup" or self.cycle % 2 == 0 else "late_squeeze"
            speed = 0.6 if sc == "warmup" else 1.0
            self.cycle += 1
            segs = [("address", 2.2, {"pattern": pattern}), ("swing", 2.0, {"pattern": pattern, "speed": speed}),
                    ("hold", 0.8, {"pattern": pattern}), ("return", 1.2, {"pattern": pattern}),
                    ("relax", 2.0, {}), ("readdress", 0.8, {"pattern": pattern})]
        else:
            segs = [(sc, 1.0, {"pattern": "steady"})]
        t = t0
        for name, dur, kw in segs:
            seg = {"name": name, "t0": t, "t1": t + dur, **kw}
            if name == "swing":
                self._swing_params(seg)
            self.segments.append(seg)
            t += dur

    def _swing_params(self, seg):
        sp = seg["speed"]
        if sp < 0.5:            # slow, careful practice swing (e.g. tethered by wires): no ball
            tb, td = 2.2, 1.1
            seg.update(tb=tb, td=td, wb=2 * 2.6 / tb, wd=3.5 * 1.6 / td, jolt=False)   # peaks ~5 rad/s
        else:
            tb = 0.85 if seg["pattern"] == "steady" else 0.72
            td = 0.28 / math.sqrt(sp)
            arc = 1.0 if sp >= 1 else 0.88
            seg.update(tb=tb, td=td, wb=2 * 3.4 * arc / tb, wd=3.5 * 3.5 * arc / td, jolt=True)
        seg["t1"] = seg["t0"] + tb + td + 1.25
        self.truth.append({"takeaway": seg["t0"], "top": seg["t0"] + tb, "impact": seg["t0"] + tb + td,
                           "pattern": seg["pattern"], "speed": sp})

    def _segment(self, t):
        while self.cur is None or t >= self.cur["t1"]:
            if not self.segments:
                self._plan(self.cur["t1"] if self.cur else t)
            self.cur = self.segments.popleft()
        return self.cur

    def _state(self, t):
        """(target levels, swing-plane angular velocity, tremor, jolt accel, jolt gyro)."""
        seg = self._segment(t)
        tau = t - seg["t0"]
        pat = PATTERNS[seg.get("pattern", "steady")]
        zero = np.zeros(3)
        name = seg["name"]
        if name == "hands_off":
            return np.zeros(2), 0.0, 0.0, zero, zero
        if name == "squeeze":
            lv = min(1.0, tau / 0.5) * (0.97 + 0.03 * math.sin(7 * tau))
            return np.array([lv, lv]), 0.25 * math.sin(3.1 * tau), 0.12, zero, zero   # uses the flatter squeeze map
        if name in ("address", "hold_still", "address_hold"):
            return np.array(pat["address"]), 0.0, 0.05, zero, zero
        if name == "hold":
            return np.array(pat["finish"]), 0.0, 0.06, zero, zero
        if name == "return":
            return np.array(pat["finish"]) * 0.8, -1.5 * math.sin(math.pi * tau / 1.2), 0.08, zero, zero
        if name == "relax":
            return np.array([0.12, 0.08]), 0.0, 0.10, zero, zero
        if name == "readdress":
            return _smooth_interp(tau, [0, 0.6], [(0.12, 0.08), pat["address"]]), 0.0, 0.08, zero, zero
        # swing
        tb, td = seg["tb"], seg["td"]
        ti = tb + td
        keys_t = [0, tb / 2, tb, tb + td / 2, ti, ti + 0.06, ti + 0.5, ti + 1.0]
        keys_v = [pat["address"], pat["mid_back"], pat["top"], pat["mid_down"], pat["impact"],
                  pat["post"], pat["late"], pat["finish"]]
        lv = _smooth_interp(tau, keys_t, keys_v)
        if 0 <= tau - ti < 0.03 and seg["jolt"]:      # impact shock felt through the grip
            lv = lv + 0.12 * math.exp(-(tau - ti) / 0.01)
        jolt_a, jolt_g = zero, zero
        if tau < tb:
            ws = -seg["wb"] * math.sin(math.pi * tau / tb) ** 2
        elif tau < ti:
            ws = seg["wd"] * ((tau - tb) / td) ** 2.5
        else:
            u = tau - ti
            ws = seg["wd"] * 0.88 * math.exp(-u / (0.11 if seg["jolt"] else 0.5))
            if u < 0.03 and seg["jolt"]:
                env = 140 * math.exp(-u / 0.004) * math.sin(2 * math.pi * 300 * u + 0.6)
                jolt_a = np.array([0.3, 1.0, -0.8]) * env
                jolt_g = np.array([3.0, -2.0, 0.0]) * math.exp(-u / 0.004) * math.sin(2 * math.pi * 300 * u)
        return lv, ws, 0.05, jolt_a, jolt_g

    def _advance(self, t):
        lv_t, ws, trem, ja, jg = self._state(t)
        dt = max(t - self.last_t, 1e-5)
        tau = np.where(lv_t > self.levels, 0.015, 0.07)          # slow release = hysteresis
        self.prev_levels = self.levels.copy()
        self.levels = self.levels + (lv_t - self.levels) * (1 - np.exp(-dt / tau))
        self.theta += ws * dt
        self.last_t = t
        return ws, trem, ja, jg, dt

    def _pressure_row(self, a, dt):
        # A hard squeeze spreads pressure over the whole palm; a swing grip concentrates it.
        # Each hand's total is the same for a given level, only the distribution differs.
        sq = self.cur is not None and self.cur["name"] == "squeeze"
        wl, wt = (self.sq_lead, self.sq_trail) if sq else (self.sw_lead, self.sw_trail)
        d = self.S * (self.levels[0] * wl + self.levels[1] * wt)
        m = d.reshape(self.rows, self.cols)
        x = m.copy()                                            # crosstalk to neighbours
        x[1:] += 0.12 * m[:-1]
        x[:-1] += 0.12 * m[1:]
        x += 0.12 * (np.roll(m, 1, axis=1) + np.roll(m, -1, axis=1))
        release = max(0.0, float(-(self.levels - self.prev_levels).sum() / dt))
        noise = 6 + 60 * min(release / 2.0, 1.0)
        row = self.base.reshape(self.rows, self.cols)[a] + x[a] + self.rng.normal(0, noise, self.cols)
        return np.clip(np.round(row), 0, self.adc_max).astype(int)

    def _imu(self, ws, trem, ja, jg, dt):
        seg = self.cur
        gyro = ws * self.axis + 0.15 * ws * self.shaft + jg + self.bias
        gyro = gyro + self.rng.normal(0, 0.02 + trem * 0.5, 3)
        if seg["name"] == "hands_off":
            grav = self.g_flat
        else:
            grav = _rot(self.g_hold, self.axis, -self.theta)
        dws = (ws - self.prev_ws) / dt
        self.prev_ws = ws
        r = 0.12
        acc = grav + ws * ws * r * self.shaft + dws * r * np.cross(self.axis, self.shaft) + ja
        acc = acc + self.rng.normal(0, 0.05 + trem, 3)
        gyro = np.clip(gyro, -self.clip["gyro_full_scale_rads"], self.clip["gyro_full_scale_rads"])
        acc = np.clip(acc, -self.clip["accel_full_scale_ms2"], self.clip["accel_full_scale_ms2"])
        return acc, gyro

    def _us(self, t):
        return (self.us0 + int(round(t * 1e6))) % 2 ** 32

    def next_frame(self):
        """Lines for one scan, and the device time at which they are complete."""
        t0 = self.t
        vals, imu_lines = [], []
        for a in range(self.rows):
            ws, trem, ja, jg, dt = self._advance(t0 + a * (self.ROW_S + self.IMU_S) + self.ROW_S / 2)
            vals.extend(self._pressure_row(a, dt))
            ti0 = t0 + a * (self.ROW_S + self.IMU_S) + self.ROW_S
            ws, trem, ja, jg, dt = self._advance(ti0 + self.IMU_S / 2)
            acc, gyro = self._imu(ws, trem, ja, jg, dt)
            imu_lines.append(f"T,{self._us(ti0)},{self._us(ti0 + self.IMU_S)}")
            imu_lines.append("I,%.2f,%.2f,%.2f,%.3f,%.3f,%.3f" % (*acc, *gyro))
        t_end = t0 + self.rows * (self.ROW_S + self.IMU_S)
        lines = [f"T,{self._us(t0)},{self._us(t_end)}", "F," + ",".join(str(int(v)) for v in vals)]
        lines += imu_lines
        self.t = t_end + self.GAP_S
        return lines, self.t


def replay_lines(rec, pad_s=0.45):
    """Rebuild the serial lines of a saved swing (exact µs timestamps), padded at the end
    by holding the last values so the detector's window can close."""
    ref = rec["window"]["t_ref_device_us"]
    pr, im = rec["pressure"], rec["imu"]
    us = lambda t: (ref + int(round(t * 1e6))) % 2 ** 32
    events = []
    for ts, te, raw in zip(pr["t_scan_start"], pr["t_scan_end"], pr["raw"]):
        events.append((te, [f"T,{us(ts)},{us(te)}", "F," + ",".join(str(int(v)) for v in raw)]))
    for t, a, g in zip(im["t"], im["accel_ms2"], im["gyro_rads"]):
        events.append((t, [f"T,{us(t)},{us(t)}", "I,%.2f,%.2f,%.2f,%.3f,%.3f,%.3f" % (*a, *g)]))
    if pr["t"]:
        period = float(np.median(np.diff(pr["t_scan_start"]))) if len(pr["t"]) > 1 else 0.02
        ts, te = pr["t_scan_start"][-1], pr["t_scan_end"][-1]
        last_raw, la, lg = pr["raw"][-1], im["accel_ms2"][-1], im["gyro_rads"][-1]
        k = 1
        while k * period < pad_s:
            s0, s1 = ts + k * period, te + k * period
            events.append((s1, [f"T,{us(s0)},{us(s1)}", "F," + ",".join(str(int(v)) for v in last_raw)]))
            n_imu = rec["sensor"]["rows"]           # firmware reads the IMU once per row
            for j in range(n_imu):
                tt = s0 + (j + 1) * (s1 - s0) / n_imu
                events.append((tt, [f"T,{us(tt)},{us(tt)}", "I,%.2f,%.2f,%.2f,%.3f,%.3f,%.3f" % (*la, *lg)]))
            k += 1
    events.sort(key=lambda e: e[0])
    return [(t, ln) for t, lines in events for ln in lines]


# ============================================================================= helpers
def now_iso():
    return datetime.now().astimezone().isoformat(timespec="milliseconds")


def slug(s):
    return re.sub(r"[^a-z0-9]+", "-", (s or "player").lower()).strip("-") or "player"


def rnd(a, nd):
    return np.round(np.asarray(a, float), nd).tolist()


def swing_summary(rec, path):
    m = rec.get("metrics", {})
    return {"id": rec["swing_id"], "number": rec.get("swing_number"), "player": rec.get("player"),
            "recorded_at": rec.get("recorded_at"), "source": rec.get("source"),
            "peak": m.get("peak_total_pct"), "dot": m.get("sweet_spot_dot", "red"),
            "fraction": (m.get("sweet_spot_fraction") or {}).get("total"),
            "steadiness": (m.get("steadiness") or {}).get("score"),
            "calibrated": rec.get("calibration", {}).get("calibrated", False), "path": str(path)}


# ============================================================================== state
class GripApp:
    """Everything outside the web layer: data buffers, detection, calibration, files."""

    def __init__(self, cfg, cfg_path, mode, swings_dir, replay_file=None, save=True):
        self.cfg = cfg
        self.cfg_path = Path(cfg_path)
        self.mode = mode                     # 'live' | 'synthetic' | 'replay'
        self.save_enabled = save
        s = cfg["sensor"]
        self.N = s["rows"] * s["cols"]
        self.parser = LineParser(self.N)
        self.lock = threading.RLock()
        cap = cfg["capture"]
        self.frames = deque(maxlen=int(cap["buffer_s"] * 120))
        self.imu = deque(maxlen=int(cap["buffer_s"] * 1200))
        self.status_lines = deque(maxlen=30)
        self.connected = mode != "live"
        self.conn_error = None
        self.last_rx_host = 0.0
        self.last_imu_host = 0.0             # host time of the last I line
        self.imu_reported = None             # firmware's own IMU status: "ok" / "missing"
        self.dev_wall = None
        self.clip = clip_limits(cfg)
        self.swings_dir = Path(swings_dir)
        self.swings_dir.mkdir(parents=True, exist_ok=True)
        self.index = {}
        self.version = 0
        self.new_counter = 0
        self.latest_id = None
        self.last_consumed = -1e18
        self.events_log = deque(maxlen=50)
        self.detected = []                   # analysis results this session (tests)
        self.source = None
        self.replay_of = None
        self.profile = None
        self.norm = None
        self.det_override = None
        ap = cfg.get("active_player")
        if mode == "live" and ap and ap in cfg.get("players", {}):
            prof = cfg["players"][ap]
            if len(prof.get("baseline") or []) == self.N:
                self.set_profile(prof)
            else:
                self.log(f"Player '{ap}' was calibrated for {len(prof.get('baseline') or [])} nodes, but the "
                         f"grip now has {self.N}. Running uncalibrated; recalibrate this player.")
        if replay_file:
            rec = json.loads(Path(replay_file).read_text())
            self.replay_of = rec["swing_id"]
            self.set_profile(rec["calibration"])
            self.det_override = rec.get("detection_settings")
        self.calib = CalibSession(self)
        self.manual = ManualRecorder(self)
        self.load_index()

    # ------------------------------------------------------------------ profile
    def set_profile(self, profile):
        with self.lock:
            self.profile = profile
            self.norm = Norm(profile, self.cfg)

    def det(self):
        d = dict(self.cfg["detection"])
        if self.profile and self.profile.get("detection"):
            d.update(self.profile["detection"])
        if self.det_override:
            d.update(self.det_override)
        if self.calib.state != "closed" and self.calib.step_name() == "warmup":
            d.update({"impact_min_gyro_rads": min(d["impact_min_gyro_rads"], 6.0),
                      "start_gyro_rads": min(d["start_gyro_rads"], 1.0)})
        return d

    def gyro_bias(self):
        rest = self.profile.get("imu_rest") if self.profile else None
        return np.array(rest["gyro_bias_rads"]) if rest else np.zeros(3)

    # ------------------------------------------------------------------ ingest
    def on_line(self, line, host_t):
        ev = self.parser.feed(line, host_t)
        if ev is None:
            return
        with self.lock:
            self.last_rx_host = time.time()
            if ev[0] == "F":
                self.frames.append((ev[1], ev[2], ev[3]))
                if self.dev_wall is None:
                    self.dev_wall = time.time() - ev[2]
            elif ev[0] == "I":
                self.imu.append((ev[1], ev[2], *ev[3]))
                self.last_imu_host = self.last_rx_host
            else:
                self.on_status(ev[1])

    def on_status(self, text):
        """Firmware '#' lines. '#IMU,ok' / '#IMU,missing' repeat every 5 s, so only a
        change is printed."""
        self.status_lines.append(text)
        if text.startswith(("IMU,", "IMU found", "IMU NOT")):
            state = "ok" if text.startswith(("IMU,ok", "IMU found")) else "missing"
            if state != self.imu_reported:
                self.imu_reported = state
                print("ESP32:", text)
                if state == "missing":
                    self.log("The grip reports NO IMU: swings can't be detected or recorded. " + NO_IMU_HINT)
            return
        print("ESP32:", text)
        self.check_cfg_line(text)

    def imu_missing(self):
        """True when pressure frames arrive but IMU samples don't."""
        now = time.time()
        return now - self.last_rx_host < 1.5 and now - self.last_imu_host > 1.5

    def check_cfg_line(self, text):
        """Firmware sends '#CFG,rows=9,cols=7,...' at boot; F lines of the wrong length
        are otherwise dropped silently."""
        if not text.startswith("CFG,"):
            return
        kv = dict(x.split("=", 1) for x in text[4:].split(",") if "=" in x)
        s = self.cfg["sensor"]
        fw = (int(kv.get("rows", s["rows"])), int(kv.get("cols", s["cols"])))
        if fw != (s["rows"], s["cols"]):
            self.conn_error = f"firmware sends {fw[0]}x{fw[1]}, config expects {s['rows']}x{s['cols']}"
            self.log("MISMATCH: " + self.conn_error + ". Fix sensor.rows/cols in dashboard_config.json "
                     "or ROWS/COLS in tactile_stream.ino.")

    def snapshot(self, last_s=None):
        with self.lock:
            fr, im = list(self.frames), list(self.imu)
        if last_s and im:
            t_cut = im[-1][1] - last_s
            fr = [f for f in fr if f[1] >= t_cut]
            im = [x for x in im if x[1] >= t_cut]
        S = {"ft0": np.array([f[0] for f in fr]), "ft1": np.array([f[1] for f in fr]),
             "raw": np.array([f[2] for f in fr]).reshape(-1, self.N),
             "it": np.array([(x[0] + x[1]) / 2 for x in im]),
             "accel": np.array([x[2:5] for x in im]).reshape(-1, 3),
             "gyro": np.array([x[5:8] for x in im]).reshape(-1, 3)}
        S["ft"] = (S["ft0"] + S["ft1"]) / 2
        return S

    def latest_time(self):
        with self.lock:
            if self.imu:
                return self.imu[-1][1]
            return self.frames[-1][1] if self.frames else None

    # ------------------------------------------------------------------ processing
    def process(self):
        """One processing step: auto-baseline, calibration progress, swing detection."""
        if self.profile is None:
            with self.lock:
                enough = len(self.frames) >= 30
            if enough:
                S = self.snapshot()
                self.set_profile(auto_profile(S["raw"][:30].mean(0), self.cfg))
        self.calib.tick()
        self.manual.tick()
        self.detect()

    def detect(self):
        if self.norm is None or self.manual.state != "idle":
            return
        det = self.det()
        S = self.snapshot(last_s=self.cfg["capture"]["pre_impact_s"] + self.cfg["capture"]["post_impact_s"] + 4)
        if len(S["it"]) < 50:
            return
        bias = self.gyro_bias()
        g = S["gyro"] - bias
        rate = 1.0 / max(np.median(np.diff(S["it"])), 1e-4)
        wmag = moving_average(np.linalg.norm(g, axis=1), max(1, int(round(det["smoothing_s"] * rate))))
        cand = np.where((S["it"] > self.last_consumed) & (wmag > det["impact_min_gyro_rads"]))[0]
        if not cand.size:
            return
        t_first = float(S["it"][cand[0]])
        pre, post = self.cfg["capture"]["pre_impact_s"], self.cfg["capture"]["post_impact_s"]
        now = S["it"][-1]
        if now < t_first + post + 0.35:
            return
        total = self.norm.totals(S["raw"])[0] if len(S["raw"]) else np.zeros(0)
        res = analyze_swing(S["it"], S["gyro"], S["accel"], S["ft"], total, det, self.clip, bias,
                            t_first, pre, post)
        if not res["valid"]:
            self.last_consumed = t_first + 0.6
            self.log(f"Ignored motion: {res['reason']}")
            return
        self.last_consumed = max(res["impact"] + post, t_first + 0.6)
        self.detected.append(res)
        if self.calib.state != "closed":
            if self.calib.step_name() == "warmup" and self.calib.state == "running":
                self.calib.add_warmup(res)
            return
        rec = self.build_record(S, res, det)
        self.store(rec)

    def log(self, msg):
        self.events_log.append((time.time(), msg))
        print(msg)

    # ------------------------------------------------------------------ records
    def build_record(self, S, res, det, window=None, trigger=None):
        """window = (pre_s, post_s) around impact; default the configured capture window."""
        cfg = self.cfg
        pre, post = window or (cfg["capture"]["pre_impact_s"], cfg["capture"]["post_impact_s"])
        imp = res["impact"]
        ref_us = int(round(imp * 1e6))
        rel = lambda t: np.round((np.round(np.asarray(t) * 1e6) - ref_us) / 1e6, 6)
        fm = (S["ft"] >= imp - pre) & (S["ft"] <= imp + post)
        im = (S["it"] >= imp - pre) & (S["it"] <= imp + post)
        raw = S["raw"][fm]
        norm = self.norm
        nodes = norm.nodes(raw)
        tot, lead, trail, share = norm.totals(raw, deadband=0.0)
        t_rel = rel(S["ft"][fm])
        w_lo, w_hi = -pre, post
        ev = {k: (None if res[k] is None else float(rel(res[k]))) for k in
              ("takeaway", "top", "top_start", "top_end", "finish")}
        ev_abs = dict(res, **{k: (ev[k] if ev[k] is not None else None) for k in ev})
        ev_abs["impact"] = 0.0
        phases = build_phases(ev_abs, w_lo, w_hi, det)
        ptot, plead, ptrail, _ = self.series(raw)
        metrics = compute_metrics(t_rel, ptot, plead, ptrail, share, phases, ev["takeaway"], self.profile, cfg)
        prog = np.interp(S["it"][im], res["prog_t"], res["prog"])
        gyro, accel = S["gyro"][im], S["accel"][im]
        wall = (self.dev_wall + imp) if self.dev_wall is not None else time.time()
        number = self.next_number()
        player = (self.profile or {}).get("player") or "Unknown"
        if trigger and trigger.get("mode") == "manual":
            trigger = dict(trigger, start=float(rel(trigger["start"])), stop=float(rel(trigger["stop"])))
        rec = {
            "format": FORMAT_NAME, "format_version": FORMAT_VERSION,
            "swing_id": f"{datetime.fromtimestamp(wall).strftime('%Y%m%dT%H%M%S')}_{slug(player)}_{number:04d}",
            "swing_number": number, "player": player,
            "handedness": (self.profile or {}).get("handedness", cfg["hands"]["handedness"]),
            "recorded_at": datetime.fromtimestamp(wall).astimezone().isoformat(timespec="milliseconds"),
            "source": self.mode if self.mode != "synthetic" else "synthetic",
            "replay_of": self.replay_of,
            "trigger": trigger or {"mode": "auto"},
            "timestamps": "device_us" if self.parser.device_time else "host",
            "sensor": {**{k: cfg["sensor"][k] for k in ("rows", "cols", "a0_at_butt", "b0_on_right",
                                                       "top_width_mm", "bottom_width_mm", "length_mm", "adc_max")},
                       "order": f"row-major: index = a*cols + b (A0B0, A0B1 ... A{cfg['sensor']['rows'] - 1}B{cfg['sensor']['cols'] - 1})",
                       "split_row": cfg["hands"]["split_row"],
                       "lead_nodes": np.where(lead_mask(cfg))[0].tolist()},
            "imu_config": {"accel_range_g": cfg["imu"]["accel_range_g"], "gyro_range_dps": cfg["imu"]["gyro_range_dps"],
                           "odr_hz": cfg["imu"]["odr_hz"], "clip_accel_ms2": round(self.clip["accel_ms2"], 3),
                           "clip_gyro_rads": round(self.clip["gyro_rads"], 4),
                           "axes": "LSM6DSOX chip axes as printed by the firmware"},
            "window": {"pre_impact_s": pre, "post_impact_s": post, "t_ref_device_us": ref_us,
                       "note": "all t are seconds relative to impact; device time = t_ref_device_us + t*1e6"},
            "calibration": self.profile,
            "detection_settings": {k: v for k, v in det.items() if not k.startswith("_")},
            "processing": {k: v for k, v in cfg["noise"].items() if not k.startswith("_")},
            "pressure": {
                "t": t_rel.tolist(), "t_scan_start": rel(S["ft0"][fm]).tolist(),
                "t_scan_end": rel(S["ft1"][fm]).tolist(),
                "raw": raw.astype(int).tolist(), "norm_pct": rnd(nodes, 1),
                "total_pct": rnd(tot, 2), "lead_pct": rnd(lead, 2), "trail_pct": rnd(trail, 2),
                "lead_share": [None if not np.isfinite(x) else round(float(x), 4) for x in share]},
            "imu": {"t": rel(S["it"][im]).tolist(), "accel_ms2": rnd(accel, 2), "gyro_rads": rnd(gyro, 3),
                    "accel_clipped": (np.abs(accel) >= self.clip["accel_ms2"]).astype(int).tolist(),
                    "gyro_clipped": (np.abs(gyro) >= self.clip["gyro_rads"]).astype(int).tolist(),
                    "progress": rnd(prog, 4)},
            "phases": [{"name": p["name"], "start": round(p["start"], 6), "end": round(p["end"], 6)} for p in phases],
            "events": {"takeaway": ev["takeaway"], "address_found": res["address_found"], "top": ev["top"],
                       "impact": {"t": 0.0, "method": res["impact_method"], "cues": res["impact_cues"],
                                  "jolt_ms3": None if res["jolt_ms3"] is None else round(res["jolt_ms3"], 1)},
                       "finish": ev["finish"], "backswing_s": round(res["backswing_s"], 4),
                       "downswing_s": round(res["downswing_s"], 4),
                       "peak_gyro_rads": round(res["peak_gyro_rads"], 3), "gyro_clipped": res["gyro_clipped"],
                       "accel_clipped_near_impact": res["accel_clipped_near_impact"],
                       "swing_axis": res["swing_axis"]},
            "metrics": metrics,
        }
        return rec

    def series(self, raw, profile=None):
        """Total / lead / trail % with the configured noise handling (deadband, moving
        average). Used for plots and metrics; saved files keep the unprocessed values."""
        norm = Norm(profile, self.cfg) if profile is not None else self.norm
        tot, lead, trail, share = norm.totals(np.asarray(raw, float).reshape(-1, self.N))
        n = int(self.cfg["noise"]["moving_average_frames"])
        if n > 1:
            tot, lead, trail = (moving_average(x, n) for x in (tot, lead, trail))
        return tot, lead, trail, share

    def next_number(self):
        nums = [s["number"] or 0 for s in self.index.values()]
        return (max(nums) if nums else 0) + 1

    def store(self, rec):
        path = self.swings_dir / f"{rec['swing_id']}.json"
        if self.save_enabled:
            write_atomic(path, json.dumps(rec, separators=(",", ":")))
        with self.lock:
            self.index[rec["swing_id"]] = swing_summary(rec, path)
            self.cache[rec["swing_id"]] = rec
            self.version += 1
            self.new_counter += 1
            self.latest_id = rec["swing_id"]
        self.log(f"Swing #{rec['swing_number']} saved: impact via {rec['events']['impact']['method']}, "
                 f"sweet spot {rec['metrics']['sweet_spot_fraction']['total']}, dot {rec['metrics']['sweet_spot_dot']}")

    def load_index(self):
        self.cache = {}
        for p in sorted(self.swings_dir.glob("*.json")):
            try:
                rec = json.loads(p.read_text())
                if rec.get("format") == FORMAT_NAME:
                    sz = rec["sensor"]["rows"] * rec["sensor"]["cols"]
                    if sz != self.N:
                        print(f"Skipping {p.name}: recorded with {sz} nodes, the grip now has {self.N}")
                        continue
                    self.index[rec["swing_id"]] = swing_summary(rec, p)
            except Exception as e:
                print(f"Skipping {p.name}: {e}")
        self.version += 1

    def get_swing(self, sid):
        with self.lock:
            if sid in self.cache:
                return self.cache[sid]
            meta = self.index.get(sid)
        if not meta:
            return None
        rec = json.loads(Path(meta["path"]).read_text())
        with self.lock:
            if len(self.cache) > 12:
                self.cache.pop(next(iter(self.cache)))
            self.cache[sid] = rec
        return rec

    def delete_swing(self, sid):
        with self.lock:
            meta = self.index.pop(sid, None)
            self.cache.pop(sid, None)
            self.version += 1
        if meta and Path(meta["path"]).exists():
            trash = self.swings_dir / "deleted"
            trash.mkdir(exist_ok=True)
            os.replace(meta["path"], trash / Path(meta["path"]).name)

    def sorted_swings(self):
        with self.lock:
            return sorted(self.index.values(), key=lambda s: (s["recorded_at"] or "", s["number"] or 0), reverse=True)

    # ------------------------------------------------------------------ live view
    def status(self):
        if self.mode == "synthetic":
            return "replay", "Replay · synthetic grip"
        if self.mode == "replay":
            return "replay", "Replay · " + (self.replay_of or "file")
        fresh = time.time() - self.last_rx_host < 1.5
        if self.connected and fresh:
            if self.imu_missing():
                return "warn", "Live · no IMU data"
            return "live", "Live"
        return "down", "Disconnected" + (f" · {self.conn_error}" if self.conn_error else "")

    def live(self):
        S = self.snapshot(last_s=2.0)
        out = {"status": self.status()[0], "has_data": bool(len(S["raw"])), "calibrated": False}
        if not len(S["raw"]) or self.norm is None:
            return out
        raw = S["raw"][-1]
        tot, lead, trail, share = self.norm.totals(raw)
        fps = (len(S["ft"]) - 1) / (S["ft"][-1] - S["ft"][0]) if len(S["ft"]) > 2 else None
        imu_hz = (len(S["it"]) - 1) / (S["it"][-1] - S["it"][0]) if len(S["it"]) > 2 else None
        wnow = float(np.linalg.norm(S["gyro"][-1] - self.gyro_bias())) if len(S["gyro"]) else None
        out.update({"nodes": rnd(self.norm.nodes(raw), 1), "total": round(float(tot[0]), 1),
                    "lead": round(float(lead[0]), 1), "trail": round(float(trail[0]), 1),
                    "share": None if not np.isfinite(share[0]) else round(float(share[0]), 3),
                    "fps": fps and round(fps, 1), "imu_hz": imu_hz and round(imu_hz, 0), "gyro": wnow,
                    "calibrated": bool(self.profile.get("calibrated")),
                    "player": self.profile.get("player"),
                    "handedness": self.profile.get("handedness") or self.cfg["hands"]["handedness"]})
        return out


# ===================================================================== record button
class ManualRecorder:
    """Record-button capture for swings too slow for automatic detection.
    States: idle -> countdown -> recording -> idle. Recording stops by itself once the
    club has turned at least min_rotation_deg (so picking it up doesn't count) and has
    then been still for stop_still_s; or on Stop; or after max_s."""

    def __init__(self, app):
        self.app = app
        self.state = "idle"
        self.msg = ""
        self.msg_kind = ""
        self.t_click = self.t0 = None
        self.rotation_deg = 0.0
        self.elapsed = 0.0
        self.lock = threading.Lock()         # button (web thread) vs auto-stop (processing thread)

    def settings(self):
        return self.app.cfg["manual"]

    def noise(self):
        rest = self.app.profile.get("imu_rest") if self.app.profile else None
        return rest["gyro_noise_rads"] if rest else 0.05

    def toggle(self):
        with self.lock:
            if self.state == "idle":
                self.start()
            else:
                self.stop("stopped")

    def start(self):
        app = self.app
        if app.calib.state != "closed":
            self.msg, self.msg_kind = "Finish or close calibration first.", "warn"
            return
        if app.latest_time() is None or app.norm is None:
            self.msg, self.msg_kind = "No data from the grip yet.", "warn"
            return
        if app.mode == "live" and app.imu_missing():
            self.msg, self.msg_kind = "No IMU data from the grip, so a swing can't be recorded: " + NO_IMU_HINT + ".", "warn"
            return
        self.t_click = app.latest_time()
        self.state, self.msg, self.msg_kind = "countdown", "", ""
        self.rotation_deg = self.elapsed = 0.0
        src = app.source
        if hasattr(src, "gen"):                  # synthetic demo: make a slow swing
            src.gen.set_scenario("slow")

    def countdown_left(self):
        now = self.app.latest_time() or self.t_click
        return max(0.0, self.settings()["countdown_s"] - (now - self.t_click))

    def tick(self):
        with self.lock:
            self._tick()

    def _tick(self):
        if self.state == "countdown":
            if self.countdown_left() <= 0:
                self.t0 = self.t_click + self.settings()["countdown_s"]
                self.state = "recording"
            return
        if self.state != "recording":
            return
        st = self.settings()
        S = self.app.snapshot(last_s=(self.app.latest_time() or self.t0) - self.t0 + 0.2)
        it = S["it"]
        m = it >= self.t0
        if m.sum() < 5:
            return
        it, g = it[m], S["gyro"][m] - self.app.gyro_bias()
        rate = 1.0 / max(np.median(np.diff(it)), 1e-4)
        w = moving_average(np.linalg.norm(g, axis=1), max(1, int(round(st["smoothing_s"] * rate))))
        self.elapsed = float(it[-1] - self.t0)
        self.rotation_deg = float(np.degrees(np.sum((w[1:] + w[:-1]) / 2 * np.diff(it))))
        moving = np.where(w > st["move_gyro_rads"])[0]
        if self.elapsed >= st["max_s"]:
            self.stop("time limit")
        elif (self.rotation_deg >= st["min_rotation_deg"] and moving.size
              and it[-1] - it[moving[-1]] >= st["stop_still_s"]):
            self.stop("auto")

    def stop(self, why):
        app = self.app
        if self.state == "countdown":
            self.state, self.msg, self.msg_kind = "idle", "Cancelled.", ""
            self.restore_scenario()
            return
        t0, t1 = self.t0, app.latest_time()
        self.state = "idle"
        self.restore_scenario()
        app.last_consumed = max(app.last_consumed, t1)
        self.save_window(t0, t1, why)

    def save_window(self, t0, t1, why):
        """Analyse device-time window t0..t1 as one swing and save it. Returns the record or None."""
        app = self.app
        res, S = self.analyze(t0, t1)
        if not res["valid"]:
            self.msg, self.msg_kind = f"Not saved: {res['reason']}.", "warn"
            app.log(f"Recorded motion ignored: {res['reason']}")
            return None
        st = self.settings()
        lo = max(t0, res["takeaway"] - st["keep_before_takeaway_s"])
        hi = min(t1, (res["finish"] if res["finish"] is not None else t1) + st["keep_after_finish_s"])
        rec = app.build_record(S, res, res["det"], window=(res["impact"] - lo, hi - res["impact"]),
                               trigger={"mode": "manual", "stop_reason": why, "start": t0, "stop": t1,
                                        "settings": {k: v for k, v in st.items() if not k.startswith("_")}})
        app.store(rec)
        self.msg, self.msg_kind = (f"Saved swing #{rec['swing_number']}: peak {res['peak_gyro_rads']:.1f} rad/s, "
                                   f"backswing {res['backswing_s']:.2f} s, downswing {res['downswing_s']:.2f} s."), "ok"
        return rec

    def analyze(self, t0, t1):
        app = self.app
        S = app.snapshot()
        total = app.norm.totals(S["raw"])[0] if len(S["raw"]) else np.zeros(0)
        res = analyze_swing(S["it"], S["gyro"], S["accel"], S["ft"], total, app.det(), app.clip,
                            app.gyro_bias(), None, 0, 0,
                            manual={"t0": t0, "t1": t1, "noise": self.noise(), "settings": self.settings()})
        if res["valid"]:
            app.detected.append(res)
        return res, S

    def restore_scenario(self):
        src = self.app.source
        if hasattr(src, "gen"):
            src.gen.set_scenario("auto")

    def view(self):
        """(button label, button class, status text, status class, tick interval disabled)."""
        if self.state == "countdown":
            return ("Cancel", "btn btn-rec on", f"Get set… {math.ceil(self.countdown_left()):.0f}",
                    "rec-status live", False)
        if self.state == "recording":
            need = self.settings()["min_rotation_deg"]
            hint = "swing now" if self.rotation_deg < need else "hold still at the finish to stop"
            return ("Stop", "btn btn-rec on", f"● Recording {self.elapsed:.1f} s · {hint}",
                    "rec-status live", False)
        return ("Record swing (R)", "btn btn-rec", self.msg, f"rec-status {self.msg_kind}", True)


# ======================================================================= calibration UI
STEPS = [
    ("baseline", "Baseline", "Take your hands off the grip and lay the club down. Don't touch the sensor."),
    ("max", "Max squeeze", "Hold the club with both hands in your normal grip and squeeze as hard as is "
                           "comfortable (not painful). Keep squeezing until the bar fills."),
    ("address", "Address hold", "Take your normal address: club face on the mat, normal grip pressure. "
                                "Stay still until the bar fills."),
    ("warmup", "Warm-up swings", "Make {n} easy swings at about 60% speed. Pause at address before each one."),
]


class CalibSession:
    """Server side of the calibration wizard. States: closed, player, ready, running,
    done, error, summary, saved."""

    def __init__(self, app):
        self.app = app
        self.state = "closed"
        self.step = 0
        self.player, self.hand = "", "right"
        self.res = {}
        self.msg = ""
        self.t_start = None
        self.warm = []
        self.prev_profile = None

    def step_name(self):
        return STEPS[self.step][0] if self.step < len(STEPS) else None

    def duration(self):
        cp = self.app.cfg["calibration_procedure"]
        return {"baseline": cp["baseline_s"], "max": cp["max_squeeze_s"], "address": cp["address_s"]}.get(self.step_name())

    def scenario(self, name):
        src = self.app.source
        if hasattr(src, "gen"):
            src.gen.set_scenario(name)

    def open(self):
        self.state, self.step, self.res, self.warm, self.msg = "player", 0, {}, [], ""
        self.prev_profile = self.app.profile
        self.scenario("address_hold")

    def begin(self, name, hand):
        name = (name or "").strip()
        if not name:
            self.msg = "Enter a player name first."
            return
        self.player, self.hand, self.msg = name, hand or "right", ""
        self.state = "ready"
        self.scenario("address_hold")

    def start(self):
        if self.app.latest_time() is None:
            self.state, self.msg = "error", "No data from the grip. Check the connection."
            return
        self.t_start = self.app.latest_time()
        self.state, self.msg = "running", ""
        self.warm = [] if self.step_name() == "warmup" else self.warm
        self.scenario({"baseline": "hands_off", "max": "squeeze", "address": "address_hold",
                       "warmup": "warmup"}[self.step_name()])
        if self.step_name() == "warmup":
            self.app.last_consumed = self.t_start

    def progress(self):
        if self.state != "running":
            return 0.0
        if self.step_name() == "warmup":
            return len(self.warm) / self.app.cfg["calibration_procedure"]["warmup_swings"]
        now = self.app.latest_time() or self.t_start
        return min(1.0, (now - self.t_start) / self.duration())

    def tick(self):
        if self.state != "running":
            return
        name = self.step_name()
        if name == "warmup":
            if len(self.warm) >= self.app.cfg["calibration_procedure"]["warmup_swings"]:
                self.finish_warmup()
            return
        now = self.app.latest_time()
        if now is None or now < self.t_start + self.duration():
            return
        S = self.app.snapshot()
        t0 = self.t_start + min(self.app.cfg["calibration_procedure"].get("settle_s", 0.5), self.duration() / 2)
        fm = (S["ft"] >= t0) & (S["ft"] <= self.t_start + self.duration())
        im = (S["it"] >= t0) & (S["it"] <= self.t_start + self.duration())
        raw = S["raw"][fm]
        if len(raw) < 10:
            self.state, self.msg = "error", "Too few frames were recorded. Check the connection and retry."
            return
        cfg = self.app.cfg
        self.scenario("address_hold")
        if name == "baseline":
            r = calib_baseline(raw)
            self.res["baseline"] = r
            self.msg = f"Baseline from {r['frames']} frames, noise ±{r['noise_adc']:.1f} ADC per node."
        elif name == "max":
            r = calib_max(raw, self.res["baseline"]["baseline"], cfg)
            if r["total_max_adc"] < 30 * self.app.N:
                self.state, self.msg = "error", "Hardly any pressure was measured. Squeeze harder and retry."
                return
            self.res["max"] = r
            self.msg = (f"{r['responded']} of {self.app.N} nodes responded. "
                        f"Total squeeze {r['total_max_adc']:.0f} ADC above baseline.")
            self.app.set_profile(self.build_profile())
        elif name == "address":
            r, rest = calib_address(raw, S["accel"][im], S["gyro"][im], self.app.norm)
            if rest and rest["gyro_noise_rads"] > cfg["detection"]["still_gyro_rads"]:
                self.state = "error"
                self.msg = "The club was moving. Hold still at address and retry."
                return
            self.res["address"], self.res["imu_rest"] = r, rest
            self.msg = (f"Address pressure: total {r['total_pct']:.0f}%, lead {r['lead_pct']:.0f}%, "
                        f"trail {r['trail_pct']:.0f}%."
                        + (f" IMU still (noise {rest['gyro_noise_rads']:.3f} rad/s)." if rest else " No IMU data."))
            self.app.set_profile(self.build_profile())
        self.state = "done"

    def add_warmup(self, res):
        self.warm.append(res)

    def finish_warmup(self):
        rest = self.res.get("imu_rest")
        tuned, info = tune_from_warmup(self.warm, rest, self.app.cfg["detection"])
        self.res["warmup"] = {"tuned": tuned, "info": info}
        self.msg = (f"{info['swings']} swings: median peak {info['median_peak_gyro_rads']:.1f} rad/s, "
                    f"backswing {info['median_backswing_s']:.2f}s, downswing {info['median_downswing_s']:.2f}s. "
                    f"Thresholds: start {tuned['start_gyro_rads']}, impact ≥ {tuned['impact_min_gyro_rads']} rad/s.")
        self.state = "done"
        self.scenario("address_hold")

    def retry(self):
        self.state, self.msg = "ready", ""
        self.scenario("address_hold")

    def next(self):
        self.step += 1
        self.msg = ""
        self.state = "ready" if self.step < len(STEPS) else "summary"

    def skip(self):
        name = self.step_name()
        if name == "warmup" and self.state == "running" and self.warm:
            self.finish_warmup()
            return
        if name in ("address", "warmup"):
            self.res.pop(name, None)
            self.next()
            self.scenario("address_hold")

    def build_profile(self):
        b, m = self.res["baseline"], self.res.get("max")
        cfg = self.app.cfg
        if m is None:
            p = auto_profile(b["baseline"], cfg, self.player)
        else:
            p = {"player": self.player, "handedness": self.hand, "calibrated": True, "source": "wizard",
                 "created_at": now_iso(),
                 "baseline": rnd(b["baseline"], 2), "max": rnd(m["max"], 2), "span": rnd(m["span"], 2),
                 "total_max_adc": round(m["total_max_adc"], 1), "lead_max_adc": round(m["lead_max_adc"], 1),
                 "trail_max_adc": round(m["trail_max_adc"], 1),
                 "nodes_responded": m["responded"], "baseline_noise_adc": round(b["noise_adc"], 2)}
        a = self.res.get("address")
        p["address"] = {k: round(v, 2) if isinstance(v, float) else v for k, v in a.items()} if a else None
        p["imu_rest"] = self.res.get("imu_rest")
        w = self.res.get("warmup")
        p["detection"] = w["tuned"] if w else None
        p["warmup"] = w["info"] if w else None
        p["procedure"] = {k: v for k, v in cfg["calibration_procedure"].items() if not k.startswith("_")}
        return p

    def save(self):
        prof = self.build_profile()
        cfg = self.app.cfg
        cfg.setdefault("players", {})[self.player] = prof
        cfg["active_player"] = self.player
        if self.app.mode == "live" or self.app.cfg_path.exists():
            disk = json.loads(self.app.cfg_path.read_text()) if self.app.cfg_path.exists() else {}
            disk.setdefault("players", {})[self.player] = prof
            disk["active_player"] = self.player
            write_atomic(self.app.cfg_path, dumps_pretty(disk) + "\n")
        self.app.set_profile(prof)
        self.state = "saved"
        self.msg = f"Saved '{self.player}' to {self.app.cfg_path.name} at {prof['created_at'][:19]}."
        self.scenario("auto")

    def cancel(self):
        if self.state != "saved" and self.prev_profile is not None:
            self.app.set_profile(self.prev_profile)
        self.state = "closed"
        self.scenario("auto")


# ========================================================================== sources
class SerialSource(threading.Thread):
    def __init__(self, app, port):
        super().__init__(daemon=True)
        self.app, self.port = app, port

    def resolve(self):
        if self.port and self.port != "auto":
            return self.port
        from heatmap import find_port
        try:
            return find_port()
        except SystemExit as e:          # several candidates
            self.app.conn_error = str(e).splitlines()[0]
            return None

    def run(self):
        import serial
        while True:
            port = self.resolve()
            if not port:
                self.app.connected = False
                self.app.conn_error = self.app.conn_error or "no grip found"
                time.sleep(2)
                continue
            try:
                with serial.Serial(port, self.app.cfg["serial"]["baud"], timeout=0.5) as ser:
                    self.app.connected, self.app.conn_error = True, None
                    print(f"Reading {port} at {self.app.cfg['serial']['baud']} baud")
                    while True:
                        line = ser.readline()
                        if line:
                            self.app.on_line(line.decode("ascii", "ignore").strip(), time.perf_counter())
            except Exception as e:
                self.app.connected, self.app.conn_error = False, f"{type(e).__name__}: {e}"[:80]
                time.sleep(2)


class SyntheticSource(threading.Thread):
    def __init__(self, app, seed=7):
        super().__init__(daemon=True)
        self.app = app
        self.gen = SyntheticGrip(app.cfg, seed=seed)

    def run(self):
        wall0 = time.perf_counter()
        while True:
            lines, t_done = self.gen.next_frame()
            delay = wall0 + t_done - time.perf_counter()
            if delay > 0:
                time.sleep(delay)
            now = time.perf_counter()
            for ln in lines:
                self.app.on_line(ln, now)


class FileReplaySource(threading.Thread):
    def __init__(self, app, rec):
        super().__init__(daemon=True)
        self.app, self.lines = app, replay_lines(rec)

    def run(self):
        wall0 = time.perf_counter()
        t0 = self.lines[0][0] if self.lines else 0
        for t, ln in self.lines:
            delay = wall0 + (t - t0) - time.perf_counter()
            if delay > 0:
                time.sleep(delay)
            self.app.on_line(ln, time.perf_counter())
        self.app.log("Replay finished.")


def processing_loop(app):
    while True:
        try:
            app.process()
        except Exception as e:  # keep the loop alive; report the problem
            import traceback
            traceback.print_exc()
            app.log(f"Processing error: {e}")
        time.sleep(0.04)


def synthetic_profile(cfg, seed=7):
    """Run the calibration maths on synthetic baseline / squeeze / address data so demo
    swings are normalised the same way a real player's would be."""
    tmp = GripApp(cfg, DEFAULT_CONFIG, "synthetic", swings_dir=HERE / ".synthetic_tmp", save=False)
    gen = SyntheticGrip(cfg, seed=seed)
    parts = {}
    for scen, dur in (("hands_off", 1.5), ("squeeze", 2.0), ("address_hold", 1.5)):
        gen.set_scenario(scen)
        p = LineParser(tmp.N)
        fr, im = [], []
        while True:
            lines, t = gen.next_frame()
            for ln in lines:
                ev = p.feed(ln, 0)
                if ev and ev[0] == "F":
                    fr.append(ev[3])
                elif ev and ev[0] == "I":
                    im.append(ev[3])
            if len(fr) * (gen.rows * (gen.ROW_S + gen.IMU_S) + gen.GAP_S) >= dur:
                break
        parts[scen] = (np.array(fr)[len(fr) // 4:], np.array(im)[len(im) // 4:])
    b = calib_baseline(parts["hands_off"][0])
    m = calib_max(parts["squeeze"][0], b["baseline"], cfg)
    tmp.calib.player, tmp.calib.hand = "Demo golfer", cfg["hands"]["handedness"]
    tmp.calib.res = {"baseline": b, "max": m}
    prof = tmp.calib.build_profile()
    norm = Norm(prof, cfg)
    imu = parts["address_hold"][1]
    a, rest = calib_address(parts["address_hold"][0], imu[:, :3], imu[:, 3:], norm)
    tmp.calib.res.update(address=a, imu_rest=rest)
    prof = tmp.calib.build_profile()
    prof["source"] = "synthetic"
    try:
        (HERE / ".synthetic_tmp").rmdir()
    except OSError:
        pass
    return prof


# ========================================================================= web layer
def ui_config(app):
    cfg = app.cfg
    s = cfg["sensor"]
    cells, centers, _ = build_cells(s["rows"], s["cols"], s["top_width_mm"], s["bottom_width_mm"], s["length_mm"])
    hand = (app.profile or {}).get("handedness") or cfg["hands"]["handedness"]
    split = cfg["hands"]["split_row"]
    lead_name, trail_name = ("Left", "Right") if hand == "right" else ("Right", "Left")
    bands = {ph: {m: band(cfg, ph, m) for m in ("total", "lead", "trail")} for ph in PHASES}
    return {"rows": s["rows"], "cols": s["cols"], "length": s["length_mm"], "top_w": s["top_width_mm"],
            "bottom_w": s["bottom_width_mm"], "cells": cells, "node_index": display_node_index(s),
            "split_row": split, "lead_label": f"Lead · {lead_name} hand", "trail_label": f"Trail · {trail_name} hand",
            "a0_at_butt": s["a0_at_butt"], "b0_on_right": s["b0_on_right"], "handedness": hand,
            "sensitivity": cfg["noise"]["sensitivity_pct"], "smoothing": cfg["noise"]["display_smoothing"],
            "deadband": cfg["noise"]["node_deadband_pct"], "bands": bands, "phase_labels": PHASE_LABELS,
            "mode": app.mode}


def player_payload(app, rec):
    cfg = app.cfg
    pr = rec["pressure"]
    tot, lead, trail, _ = app.series(pr["raw"], rec["calibration"])
    it = np.array(rec["imu"]["t"])
    prog = np.array(rec["imu"]["progress"])
    if len(it) > 900:                       # keep the payload light; progress is smooth
        k = int(math.ceil(len(it) / 900))
        it, prog = it[::k], prog[::k]
    bands = {ph: {m: band(cfg, ph, m) for m in ("total", "lead", "trail")} for ph in PHASES}
    addr = (rec.get("calibration") or {}).get("address")
    return {"id": rec["swing_id"], "number": rec["swing_number"], "player": rec["player"],
            "handedness": rec.get("handedness", "right"), "source": rec.get("source"),
            "calibrated": (rec.get("calibration") or {}).get("calibrated", False),
            "t": pr["t"], "ts": pr["t_scan_start"], "te": pr["t_scan_end"], "nodes": pr["norm_pct"],
            "total": rnd(tot, 2), "lead": rnd(lead, 2), "trail": rnd(trail, 2),
            "share": pr["lead_share"], "prog_t": rnd(it, 5), "prog": rnd(prog, 4),
            "phases": rec["phases"], "events": rec["events"], "metrics": rec["metrics"], "bands": bands,
            "t_min": -rec["window"]["pre_impact_s"], "t_max": rec["window"]["post_impact_s"],
            "address_total": addr["total_pct"] if addr else None}


COL = {"bg": "#0e1013", "panel": "#16191e", "grid": "#2a2f36", "axis": "#474c54", "text": "#eceff3",
       "text2": "#9aa3ad", "total": "#338ced", "lead": "#e76624", "trail": "#00a888", "good": "#0aac23",
       "crit": "#dc3c3d"}


def build_chart(p):
    import plotly.graph_objects as go
    fig = go.Figure()
    if p is None:
        fig.update_layout(**chart_layout())
        fig.add_annotation(text="No swing loaded", x=0.5, y=0.5, xref="paper", yref="paper",
                           showarrow=False, font=dict(color=COL["text2"], size=14))
        return fig
    shapes, ann = [], []
    for i, ph in enumerate(p["phases"]):
        shapes.append(dict(type="rect", xref="x", yref="paper", x0=ph["start"], x1=ph["end"], y0=0, y1=1,
                           fillcolor="rgba(255,255,255,%s)" % ("0.035" if i % 2 else "0.0"), line_width=0,
                           layer="below"))
        bd = p["bands"].get(ph["name"], {}).get("total")
        if bd:
            shapes.append(dict(type="rect", xref="x", yref="y", x0=ph["start"], x1=ph["end"], y0=bd[0], y1=bd[1],
                               fillcolor="rgba(10,172,35,0.10)", line_width=0, layer="below"))
        if ph["end"] - ph["start"] > 0.09:
            ann.append(dict(x=(ph["start"] + ph["end"]) / 2, y=1.0, xref="x", yref="paper", yanchor="bottom",
                            text=PHASE_LABELS[ph["name"]].split(" /")[0].upper(), showarrow=False,
                            font=dict(size=10, color=COL["text2"])))
    shapes.append(dict(type="line", xref="x", yref="paper", x0=0, x1=0, y0=0, y1=1,
                       line=dict(color=COL["text"], width=1.5, dash="dot")))
    ann.append(dict(x=0, y=0.97, xref="x", yref="paper", text="IMPACT", showarrow=False, xanchor="left",
                    xshift=4, font=dict(size=10, color=COL["text"])))
    for key, name in (("total", "Total"), ("lead", "Lead hand"), ("trail", "Trail hand")):
        fig.add_trace(go.Scatter(x=p["t"], y=p[key], name=name, mode="lines",
                                 line=dict(color=COL[key], width=2.5 if key == "total" else 2),
                                 hovertemplate="%{y:.0f}%<extra>" + name + "</extra>"))
        ann.append(dict(x=p["t"][-1], y=p[key][-1], text=name.split()[0], showarrow=False, xanchor="left",
                        xshift=6, font=dict(size=11, color=COL["text2"])))
    fig.update_layout(**chart_layout(), shapes=shapes, annotations=ann)
    fig.update_xaxes(range=[p["t_min"], p["t_max"]])
    return fig


def chart_layout():
    return dict(paper_bgcolor="rgba(0,0,0,0)", plot_bgcolor="rgba(0,0,0,0)", height=230,
                margin=dict(l=52, r=56, t=46, b=34), font=dict(family="system-ui, -apple-system, Segoe UI, sans-serif",
                                                             color=COL["text2"], size=11),
                hovermode="x unified", hoverlabel=dict(bgcolor="#1c2026", bordercolor="#333", font_color=COL["text"]),
                showlegend=True, legend=dict(orientation="h", x=0, y=1.0, yanchor="top", yref="container", font=dict(color=COL["text2"]),
                                             bgcolor="rgba(0,0,0,0)"),
                xaxis=dict(title=dict(text="seconds from impact", font=dict(size=11)), gridcolor=COL["grid"],
                           zeroline=False, linecolor=COL["axis"], ticks="outside", tickcolor=COL["axis"]),
                yaxis=dict(title=dict(text="% of calibrated range", font=dict(size=11)), gridcolor=COL["grid"],
                           zeroline=False, rangemode="tozero", linecolor=COL["axis"]),
                uirevision="keep")


def card(s, selected):
    from dash import html
    t = (s["recorded_at"] or "")[11:19]
    d = (s["recorded_at"] or "")[:10]
    dot_label = {"green": "Mostly in sweet spot", "yellow": "Partly in sweet spot", "red": "Mostly outside"}[s["dot"]]
    frac = "–" if s["fraction"] is None else f"{s['fraction'] * 100:.0f}%"
    return html.Div(className="swing-card" + (" selected" if selected else ""), children=[
        html.Div(id={"type": "swing-card", "index": s["id"]}, className="card-main", n_clicks=0, children=[
            html.Div(className="card-top", children=[
                html.Span(f"#{s['number']}", className="card-num"),
                html.Span(t, className="card-time", title=d),
                html.Span(className=f"dot dot-{s['dot']}", title=f"{dot_label} ({frac})"),
            ]),
            html.Div(className="card-bottom", children=[
                html.Span([html.B(f"{s['peak']:.0f}%" if s["peak"] is not None else "–"), " peak"]),
                html.Span([html.B(frac), " in zone"]),
                html.Span(s["player"] or "", className="card-player"),
            ]),
        ]),
        html.Button("✕", id={"type": "swing-del", "index": s["id"]}, className="card-del", n_clicks=0,
                    title="Delete swing"),
    ])


def render_wizard(app):
    """(modal class, body, primary label, primary disabled, retry style, skip style, fields style, tick off)."""
    from dash import html
    c = app.calib
    hide, show = {"display": "none"}, {}
    if c.state == "closed":
        return "modal hidden", [], "", True, hide, hide, hide, True
    cp = app.cfg["calibration_procedure"]
    if c.state == "player":
        body = [html.H3("Calibrate a player"),
                html.P("Four short steps. Results are saved per player in dashboard_config.json."),
                html.Ol([html.Li(f"{t}: {d.format(n=cp['warmup_swings'])}") for _, t, d in STEPS], className="wiz-steps"),
                html.P(c.msg, className="wiz-msg warn") if c.msg else None]
        return "modal", body, "Start calibration", False, hide, hide, show, True
    if c.state in ("summary", "saved"):
        r = c.res
        rows = []
        if "baseline" in r:
            rows.append(("Baseline", f"{r['baseline']['frames']} frames, noise ±{r['baseline']['noise_adc']:.1f} ADC"))
        if "max" in r:
            rows.append(("Max squeeze", f"{r['max']['responded']}/{app.N} nodes, total {r['max']['total_max_adc']:.0f} ADC"))
        a = r.get("address")
        rows.append(("Address", f"total {a['total_pct']:.0f}%, lead {a['lead_pct']:.0f}%, trail {a['trail_pct']:.0f}%"
                     if a else "skipped"))
        w = r.get("warmup")
        rows.append(("Warm-up", f"{w['info']['swings']} swings, impact threshold {w['tuned']['impact_min_gyro_rads']} rad/s"
                     if w else "skipped (default thresholds)"))
        body = [html.H3(f"{c.player} · {'saved' if c.state == 'saved' else 'review'}"),
                html.Table([html.Tr([html.Td(k, className="k"), html.Td(v)]) for k, v in rows], className="wiz-table"),
                html.P(c.msg, className="wiz-msg ok") if c.msg else None]
        return ("modal", body, "Close" if c.state == "saved" else "Save profile", False, hide, hide, hide, True)
    name, title, desc = STEPS[c.step]
    head = html.Div(f"Step {c.step + 1} of {len(STEPS)}", className="wiz-kicker")
    body = [head, html.H3(title), html.P(desc.format(n=cp["warmup_swings"]))]
    if c.state == "running":
        pct = c.progress() * 100
        live = app.live()
        if name == "warmup":
            body.append(html.P(f"Swings detected: {len(c.warm)} / {cp['warmup_swings']}", className="wiz-big"))
            body.append(html.Ul([html.Li(f"Swing {i + 1}: peak {w['peak_gyro_rads']:.1f} rad/s, "
                                         f"backswing {w['backswing_s']:.2f}s, downswing {w['downswing_s']:.2f}s")
                                 for i, w in enumerate(c.warm)]))
        else:
            readout = ""
            if live.get("has_data") and "total" in live:
                readout = f"Total {live['total']:.0f}% · lead {live['lead']:.0f}% · trail {live['trail']:.0f}%"
                if name == "address" and live.get("gyro") is not None:
                    readout += f" · rotation {live['gyro']:.2f} rad/s"
            body.append(html.P(readout, className="wiz-readout"))
        body.append(html.Div(className="wiz-progress", children=html.Div(style={"width": f"{pct:.0f}%"})))
        return ("modal", body, "Recording…", True, hide,
                show if name == "warmup" else hide, hide, False)
    if c.state == "ready":
        body.append(html.P("Press Start when ready.", className="wiz-hint"))
        return ("modal", body, "Start", False, hide, show if name in ("address", "warmup") else hide, hide, True)
    if c.state == "done":
        body.append(html.P(c.msg, className="wiz-msg ok"))
        return "modal", body, "Next", False, show, hide, hide, True
    body.append(html.P(c.msg, className="wiz-msg warn"))   # error
    return "modal", body, "Start", True, show, show if name in ("address", "warmup") else hide, hide, True


MIN_VERSIONS = {"dash": "4.5.2", "plotly": "5.15"}    # keep in step with requirements.txt


def check_web_versions():
    """Fail early with a clear message on a missing or old Dash / Plotly (e.g. an older
    Anaconda environment). plotly < 5.15 lacks legend.yref, which the chart uses."""
    def ver(s):
        return tuple(int(x) for x in re.findall(r"\d+", s)[:3])
    problems = []
    for name, need in MIN_VERSIONS.items():
        try:
            mod = __import__(name)
        except ImportError:
            problems.append(f"{name} is not installed")
            continue
        if ver(mod.__version__) < ver(need):
            problems.append(f"{name} {mod.__version__} is too old (need >= {need})")
    if problems:
        sys.exit("Can't start the dashboard: " + "; ".join(problems) +
                 ".\nRun:  python -m pip install -U -r requirements.txt   (in the same Python / conda env)")


def make_dash(app):
    import dash
    from dash import ALL, Input, Output, State, ctx, dcc, html, no_update
    from flask import jsonify

    dapp = dash.Dash(__name__, title="Smart Grip · Swing Lab", update_title=None,
                     assets_folder=str(HERE / "assets"))
    server = dapp.server

    @server.route("/api/ui")
    def api_ui():
        return jsonify(ui_config(app))

    @server.route("/api/live")
    def api_live():
        return jsonify(app.live())

    hide = {"display": "none"}
    dapp.layout = lambda: html.Div(className="app", children=[
        html.Aside(className="sidebar", children=[
            html.Div(className="brand", children=[html.Span("SMART GRIP", className="brand-mark"),
                                                  html.Span("swing lab", className="brand-sub")]),
            html.Div(id="conn-status", className="conn"),
            html.Div(id="player-label", className="player-label"),
            html.Div(className="side-actions", children=[
                html.Button("Calibrate", id="btn-calibrate", className="btn btn-accent", n_clicks=0),
                html.Button("Live view", id="btn-live", className="btn", n_clicks=0)]),
            html.Button("Record swing (R)", id="btn-record", className="btn btn-rec", n_clicks=0,
                        title="For slow swings: 3 s countdown, then records until you hold still at the finish"),
            html.Div(id="rec-status", className="rec-status"),
            dcc.Checklist(id="auto-follow", options=[{"label": "Auto-load new swings", "value": "on"}],
                          value=["on"], className="check"),
            html.Div(className="list-head", children=[html.Span("Swings"), html.Span(id="swing-count")]),
            html.Div(id="swing-list", className="swing-list"),
        ]),
        html.Main(className="main", children=[
            html.Div(className="stage", children=[
                html.Section(className="panel golfer-panel", children=[html.Div(id="golfer-host", className="host")]),
                html.Section(className="panel heat-panel", children=[html.Div(id="heat-host", className="host")]),
                html.Section(className="panel gauge-panel", children=[html.Div(id="gauge-host", className="host")]),
            ]),
            html.Section(className="panel timeline", children=[
                html.Div(id="transport-host"),
                html.Div(id="chart-wrap", className="chart-wrap", children=[
                    dcc.Graph(id="pressure-chart", figure=build_chart(None),
                              config={"displayModeBar": False, "responsive": True})]),
            ]),
        ]),
        html.Div(id="wiz-modal", className="modal hidden", children=[html.Div(className="modal-card", children=[
            html.Button("✕", id="wiz-cancel", className="modal-x", n_clicks=0, title="Cancel"),
            html.Div(id="wiz-body"),
            html.Div(id="wiz-fields", style=hide, className="wiz-fields", children=[
                html.Label("Player name"), dcc.Input(id="wiz-name", type="text", placeholder="e.g. Jack", debounce=False),
                html.Label("Handedness"),
                dcc.RadioItems(id="wiz-hand", value=app.cfg["hands"]["handedness"], inline=True, className="radio",
                               options=[{"label": "Right-handed", "value": "right"},
                                        {"label": "Left-handed", "value": "left"}])]),
            html.Div(className="wiz-actions", children=[
                html.Button("Retry", id="wiz-retry", className="btn", n_clicks=0, style=hide),
                html.Button("Skip", id="wiz-skip", className="btn", n_clicks=0, style=hide),
                html.Button("Start", id="wiz-primary", className="btn btn-accent", n_clicks=0)]),
        ])]),
        dcc.Store(id="selected-id"), dcc.Store(id="swing-data"), dcc.Store(id="list-version", data=-1),
        dcc.Store(id="seen-new", data=app.new_counter), dcc.Store(id="latest-new"), dcc.Store(id="follow-id"),
        dcc.Store(id="pending-delete"),
        dcc.Interval(id="poll", interval=1000), dcc.Interval(id="wiz-tick", interval=250, disabled=True),
        dcc.Interval(id="rec-tick", interval=200, disabled=True),
        dcc.ConfirmDialog(id="confirm-delete"),
        html.Div(id="js-sink", style=hide),
    ])

    @dapp.callback(Output("conn-status", "children"), Output("conn-status", "className"),
                   Output("player-label", "children"), Output("list-version", "data"),
                   Output("seen-new", "data"), Output("latest-new", "data"),
                   Input("poll", "n_intervals"), State("list-version", "data"), State("seen-new", "data"))
    def poll(_, ver, seen):
        kind, text = app.status()
        prof = app.profile or {}
        player = [html.Span("Player ", className="muted"), html.B(prof.get("player") or "–")]
        if prof and not prof.get("calibrated"):
            player.append(html.Span(" · uncalibrated", className="warn-text"))
        new = app.new_counter
        latest = app.latest_id if new != seen else no_update
        return ([html.Span(className=f"light light-{kind}"), html.Span(text)], f"conn conn-{kind}", player,
                app.version if app.version != ver else no_update, new, latest)

    @dapp.callback(Output("btn-record", "children"), Output("btn-record", "className"),
                   Output("rec-status", "children"), Output("rec-status", "className"),
                   Output("rec-tick", "disabled"),
                   Input("btn-record", "n_clicks"), Input("rec-tick", "n_intervals"))
    def record(n, _):
        if ctx.triggered_id == "btn-record" and n:
            app.manual.toggle()
        return app.manual.view()

    @dapp.callback(Output("swing-list", "children"), Output("swing-count", "children"),
                   Input("list-version", "data"), Input("selected-id", "data"))
    def render_list(_, sel):
        sw = app.sorted_swings()
        if not sw:
            return [html.Div("No swings yet. Make a swing, or run with --replay.", className="empty")], "0"
        return [card(s, s["id"] == sel) for s in sw], str(len(sw))

    # Auto-load a new swing only when the viewer isn't busy (scrubbing, paused mid-review,
    # or in live view); the browser knows that, so decide there.
    dapp.clientside_callback(
        """function(latest, follow) {
            const nu = window.dash_clientside.no_update;
            if (!latest || !follow || !follow.length) return nu;
            if (window.SwingPlayer && window.SwingPlayer.busy()) return nu;
            return latest;
        }""", Output("follow-id", "data"), Input("latest-new", "data"), State("auto-follow", "value"))

    @dapp.callback(Output("selected-id", "data"),
                   Input({"type": "swing-card", "index": ALL}, "n_clicks"), Input("follow-id", "data"),
                   Input("confirm-delete", "submit_n_clicks"),
                   State("pending-delete", "data"), State("selected-id", "data"))
    def select(_, follow_id, _sub, pending, current):
        trig = ctx.triggered_id
        if trig is None:
            sw = app.sorted_swings()
            return sw[0]["id"] if sw else None
        if trig == "follow-id":
            return follow_id or no_update
        if trig == "confirm-delete":
            if pending:
                app.delete_swing(pending)
            if pending == current:
                sw = app.sorted_swings()
                return sw[0]["id"] if sw else None
            return current
        if isinstance(trig, dict) and ctx.triggered[0]["value"]:
            return trig["index"]
        return no_update

    @dapp.callback(Output("pending-delete", "data"), Output("confirm-delete", "displayed"),
                   Output("confirm-delete", "message"),
                   Input({"type": "swing-del", "index": ALL}, "n_clicks"), prevent_initial_call=True)
    def ask_delete(_):
        trig = ctx.triggered_id
        if not isinstance(trig, dict) or not ctx.triggered[0]["value"]:
            return no_update, no_update, no_update
        s = app.index.get(trig["index"])
        num = s["number"] if s else "?"
        return trig["index"], True, f"Delete swing #{num}? The file moves to {app.swings_dir.name}/deleted/."

    @dapp.callback(Output("swing-data", "data"), Output("pressure-chart", "figure"),
                   Input("selected-id", "data"))
    def load(sid):
        rec = app.get_swing(sid) if sid else None
        if rec is None:
            return None, build_chart(None)
        p = player_payload(app, rec)
        return p, build_chart(p)

    dapp.clientside_callback("function(d){ if (window.SwingPlayer) { window.SwingPlayer.load(d); } return ''; }",
                             Output("js-sink", "children"), Input("swing-data", "data"))

    @dapp.callback(Output("wiz-modal", "className"), Output("wiz-body", "children"),
                   Output("wiz-primary", "children"), Output("wiz-primary", "disabled"),
                   Output("wiz-retry", "style"), Output("wiz-skip", "style"), Output("wiz-fields", "style"),
                   Output("wiz-tick", "disabled"),
                   Input("btn-calibrate", "n_clicks"), Input("wiz-primary", "n_clicks"),
                   Input("wiz-retry", "n_clicks"), Input("wiz-skip", "n_clicks"),
                   Input("wiz-cancel", "n_clicks"), Input("wiz-tick", "n_intervals"),
                   State("wiz-name", "value"), State("wiz-hand", "value"), prevent_initial_call=True)
    def wizard(_o, _p, _r, _s, _c, _t, name, hand):
        c = app.calib
        trig = ctx.triggered_id
        if trig == "btn-calibrate":
            c.open()
        elif trig == "wiz-cancel":
            c.cancel()
        elif trig == "wiz-retry":
            c.retry()
        elif trig == "wiz-skip":
            c.skip()
        elif trig == "wiz-primary":
            if c.state == "player":
                c.begin(name, hand)
            elif c.state == "ready":
                c.start()
            elif c.state == "done":
                c.next()
            elif c.state == "summary":
                c.save()
            elif c.state == "saved":
                c.cancel()
        return render_wizard(app)

    return dapp


# ============================================================================ modes
def run_measure(cfg, port, seconds):
    import serial
    if not port or port == "auto":
        from heatmap import find_port
        port = find_port()
    if not port:
        sys.exit("No grip found. Plug it in or pass --port.")
    n = cfg["sensor"]["rows"] * cfg["sensor"]["cols"]
    p = LineParser(n)
    fr, im, host_f, status = [], [], [], []
    print(f"Measuring {port} at {cfg['serial']['baud']} baud for {seconds:.0f} s ...")
    with serial.Serial(port, cfg["serial"]["baud"], timeout=0.5) as ser:
        ser.reset_input_buffer()
        end = time.perf_counter() + seconds
        while time.perf_counter() < end:
            line = ser.readline().decode("ascii", "ignore").strip()
            hst = time.perf_counter()
            ev = p.feed(line, hst)
            if ev and ev[0] == "F":
                fr.append((ev[1], ev[2]))
                host_f.append(hst)
            elif ev and ev[0] == "I":
                im.append((ev[1], ev[2]))
            elif ev and ev[0] == "S":
                status.append(ev[1])
    print("\nStatus lines:", *status, sep="\n  ") if status else None
    st = p.stats
    print(f"\nLines: F {st['F']}  I {st['I']}  T {st['T']}  status {st['status']}  bad {st['bad']}  "
          f"untimed {st['untimed']}  ({'device µs timestamps' if p.device_time else 'NO T lines: old firmware?'})")
    if len(fr) < 3:
        sys.exit("Too few frames to measure.")
    ft = np.array([(a + b) / 2 for a, b in fr])
    scan = np.array([b - a for a, b in fr]) * 1e3
    d = np.diff(ft) * 1e3
    print(f"Pressure: {(len(ft) - 1) / (ft[-1] - ft[0]):.1f} frames/s  | interval median {np.median(d):.2f} ms, "
          f"p95 {np.percentile(d, 95):.2f} ms, max {d.max():.2f} ms  | scan {np.median(scan):.2f} ms")
    if len(im) > 3:
        it = np.array([(a + b) / 2 for a, b in im])
        di = np.diff(it) * 1e3
        rd = np.array([b - a for a, b in im]) * 1e3
        print(f"IMU:      {(len(it) - 1) / (it[-1] - it[0]):.1f} samples/s | interval median {np.median(di):.2f} ms, "
              f"max {di.max():.2f} ms  | I2C read {np.median(rd):.2f} ms  | {len(im) / max(len(fr), 1):.1f} per frame")
    hd = np.diff(host_f) * 1e3
    print(f"Host arrival jitter (frame-to-frame): median {np.median(hd):.2f} ms, p95 {np.percentile(hd, 95):.2f} ms, "
          f"max {hd.max():.2f} ms  (USB batching; device timestamps are used instead)")


def run_generate(cfg, n, out_dir, seed):
    """Headless: synthesise n swings as fast as possible, detect, save, compare to truth."""
    app = GripApp(cfg, DEFAULT_CONFIG, "synthetic", swings_dir=out_dir)
    app.set_profile(synthetic_profile(cfg, seed))
    gen = SyntheticGrip(cfg, seed=seed)
    app.source = type("S", (), {"gen": gen})()
    start = len(app.detected)
    frames = 0
    while len(app.detected) - start < n and frames < 1_000_000:
        lines, _ = gen.next_frame()
        for ln in lines:
            app.on_line(ln, 0.0)
        frames += 1
        if frames % 5 == 0:
            app.process()
    off = gen.us0 / 1e6
    print(f"\nDetected vs true event times (error = detected - truth)\n"
          f"  {'pattern':<13} {'speed':>5} {'takeaway':>10} {'top':>9} {'impact':>9}  impact method     cues")
    ok = len(app.detected) - start >= n
    for res in app.detected[start:]:
        truth = min(gen.truth, key=lambda tr: abs(tr["impact"] + off - res["impact"]))
        errs = [(res[k] - (truth[k] + off)) * 1e3 for k in ("takeaway", "top", "impact")]
        ok &= abs(errs[0]) < 120 and abs(errs[1]) < 60 and abs(errs[2]) < 12
        print(f"  {truth['pattern']:<13} {truth['speed']:>5.1f} {errs[0]:+8.1f}ms {errs[1]:+7.1f}ms {errs[2]:+7.1f}ms"
              f"  {res['impact_method']:<17} {','.join(res['impact_cues'])}")
    print("\nSaved swings:")
    for s in sorted(app.index.values(), key=lambda s: s["number"]):
        print(f"  #{s['number']:<3} {s['id']}  dot={s['dot']:<6} in-zone={s['fraction']:.2f}  steadiness={s['steadiness']}")
    print("\nDetection errors vs synthetic truth are", "WITHIN tolerance" if ok else "OUT OF tolerance",
          "(takeaway ±120 ms, top ±60 ms, impact ±12 ms)")
    return ok


def run_verify(cfg, path):
    """Headless: stream a saved swing through parser + detection; compare events."""
    rec = json.loads(Path(path).read_text())
    app = GripApp(cfg, DEFAULT_CONFIG, "replay", swings_dir=HERE / ".verify_tmp", replay_file=path, save=False)
    trig = rec.get("trigger") or {"mode": "auto"}
    if trig["mode"] == "manual":                  # Record-button swing: same window, manual analysis
        app.cfg = dict(app.cfg, manual=dict(app.cfg["manual"], **trig.get("settings", {})))
        app.manual.state = "recording"            # keeps auto detection out of the way
        for _, ln in replay_lines(rec):
            app.on_line(ln, 0.0)
        app.manual.state = "idle"
        off = app.snapshot()["it"][0] - rec["imu"]["t"][0]
        app.manual.save_window(trig["start"] + off, trig["stop"] + off, trig.get("stop_reason", "replay"))
    else:
        for i, (_, ln) in enumerate(replay_lines(rec)):
            app.on_line(ln, 0.0)
            if i % 60 == 0:
                app.process()
        app.process()
    try:
        (HERE / ".verify_tmp").rmdir()
    except OSError:
        pass
    if not app.index:
        print(f"{Path(path).name}: NO swing re-detected")
        return False
    new = next(iter(app.cache.values()))
    o, n = rec["events"], new["events"]
    d_us = new["window"]["t_ref_device_us"] - rec["window"]["t_ref_device_us"]
    shift = (((d_us + 2 ** 31) % 2 ** 32) - 2 ** 31) / 1e3      # micros() wraps every 2^32 µs
    rows = [("impact (ms shift)", 0.0, shift)]
    for k in ("takeaway", "top", "finish", "backswing_s", "downswing_s", "peak_gyro_rads"):
        rows.append((k, o.get(k), n.get(k)))
    rows.append(("impact method", o["impact"]["method"], n["impact"]["method"]))
    rows.append(("phases", [p["name"] for p in rec["phases"]], [p["name"] for p in new["phases"]]))
    rows.append(("sweet-spot fraction", rec["metrics"]["sweet_spot_fraction"]["total"],
                 new["metrics"]["sweet_spot_fraction"]["total"]))
    ok = abs(shift) < 1.0
    print(f"\n{Path(path).name}")
    for k, a, b in rows:
        if isinstance(a, float) and isinstance(b, float):
            same = abs(a - b) < 1e-3
        else:
            same = a == b
        ok &= same or k == "impact (ms shift)"
        print(f"  {'OK ' if same or k.startswith('impact (') and abs(shift) < 1 else 'DIFF'} {k:<22} original={a}  replayed={b}")
    print("  RESULT:", "same events" if ok else "events differ")
    return ok


def main():
    ap = argparse.ArgumentParser(description="Smart golf grip swing dashboard")
    ap.add_argument("--config", default=str(DEFAULT_CONFIG), help="config file (default dashboard_config.json)")
    ap.add_argument("--port", help="serial port (overrides the config; default auto-detect)")
    ap.add_argument("--replay", nargs="?", const="synthetic", metavar="FILE.json",
                    help="no hardware: synthetic swings, or stream a saved swing file")
    ap.add_argument("--measure", action="store_true", help="measure frame / IMU rate from the grip and exit")
    ap.add_argument("--seconds", type=float, default=10.0, help="duration for --measure")
    ap.add_argument("--generate", type=int, metavar="N", help="headless: synthesise N swings into the demo folder")
    ap.add_argument("--verify", nargs="+", metavar="FILE.json", help="headless: re-detect saved swings and compare")
    ap.add_argument("--seed", type=int, default=7, help="random seed for synthetic swings")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--http-port", type=int, default=8050)
    ap.add_argument("--no-browser", action="store_true", help="don't open a browser tab")
    args = ap.parse_args()

    if not (args.measure or args.generate or args.verify):
        check_web_versions()
    cfg = load_config(args.config)
    if args.port:
        cfg["serial"]["port"] = args.port
    print("Layout check:", check_heatmap_layout(cfg))
    demo_dir = HERE / cfg["capture"]["demo_swings_dir"]

    if args.measure:
        return run_measure(cfg, cfg["serial"]["port"], args.seconds)
    if args.generate:
        sys.exit(0 if run_generate(cfg, args.generate, demo_dir, args.seed) else 1)
    if args.verify:
        sys.exit(0 if all([run_verify(cfg, f) for f in args.verify]) else 1)

    if args.replay == "synthetic":
        app = GripApp(cfg, args.config, "synthetic", swings_dir=demo_dir)
        app.set_profile(synthetic_profile(cfg, args.seed))
        app.source = SyntheticSource(app, seed=args.seed)
    elif args.replay:
        rec = json.loads(Path(args.replay).read_text())
        app = GripApp(cfg, args.config, "replay", swings_dir=demo_dir, replay_file=args.replay)
        app.source = FileReplaySource(app, rec)
    else:
        app = GripApp(cfg, args.config, "live", swings_dir=HERE / cfg["capture"]["swings_dir"])
        app.source = SerialSource(app, cfg["serial"]["port"])
    app.source.start()
    threading.Thread(target=processing_loop, args=(app,), daemon=True).start()

    dapp = make_dash(app)
    url = f"http://{args.host}:{args.http_port}"
    print(f"Dashboard: {url}  (Ctrl+C to stop)")
    if not args.no_browser:
        threading.Timer(1.2, lambda: webbrowser.open(url)).start()
    import logging
    logging.getLogger("werkzeug").setLevel(logging.WARNING)
    dapp.run(host=args.host, port=args.http_port, debug=False)


if __name__ == "__main__":
    main()
