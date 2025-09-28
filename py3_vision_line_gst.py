#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
JetBot line vision (đen trên nền sáng):
- Lấy ROI đáy ảnh, trích line bằng kết hợp LAB/HSV (chịu phản chiếu).
- Lọc blob: chiều rộng/chiều cao/diện tích/aspect & PHẢI chạm đáy ROI.
- Hysteresis cho /line/valid: chỉ bật khi đủ "hit" (VALID_HI), chỉ tắt khi thấp hơn (VALID_LO).
- /event/intersection: yêu cầu nhiều khung liên tiếp + mật độ & bề ngang đủ lớn.
- Xuất: /line/error ∈ [-1,1], /line/valid (debounced), /event/intersection, /line/debug(JSON).
- Kết nối rosbridge (roslibpy) → không cần cv_bridge.
"""

import os, time, json
from collections import deque
import numpy as np
import cv2
import roslibpy

import gi
gi.require_version('Gst', '1.0')
from gi.repository import Gst

# ============== ENV HELPERS ==============
def _f(name, default): return float(os.getenv(name, str(default)))
def _i(name, default): return   int(os.getenv(name, str(default)))
def _b(name, default): return bool(int(os.getenv(name, '1' if default else '0')))

# ============== CAMERA / ROI =============
W            = _i('W',             640)
H            = _i('H',             480)
FPS          = _i('FPS',           30)
SENSOR_MODE  = _i('SENSOR_MODE',   3)
ROI_TOP_FRAC = _f('ROI_TOP_FRAC',  0.85)   # lấy 15% đáy ảnh (gần bánh → ít nhiễu hơn)
ERR_SIGN     = _f('ERR_SIGN',      1.0)    # đảo nếu lái ngược

# ============== THRESHOLDS (đen / phản chiếu) =============
LAB_L_MAX    = _i('LAB_L_MAX',     118)    # L* thấp = tối
HSV_V_MAX    = _i('HSV_V_MAX',      80)    # V thấp = tối
HSV_S_MAX    = _i('HSV_S_MAX',      90)    # S thấp = ít bão hòa (đen thật)
MORPH_CLOSE  = _i('MORPH_CLOSE',     7)    # bạn đã nâng lên → giảm lỗ
MORPH_OPEN   = _i('MORPH_OPEN',      3)

# ============== RÀNG BUỘC BLOB (tương đối theo W roi) ======
W_MIN_FRAC     = _f('W_MIN_FRAC',   0.010) # >= ~1% bề ngang ROI
W_MAX_FRAC     = _f('W_MAX_FRAC',   0.20)  # <= ~20% bề ngang ROI
AREA_MIN_FRAC  = _f('AREA_MIN_FRAC',0.003)
ASPECT_MIN     = _f('ASPECT_MIN',   1.2)   # h/w
ASPECT_MAX     = _f('ASPECT_MAX',  12.0)
BOTTOM_TOUCH_PX= _i('BOTTOM_TOUCH_PX',  6) # phải chạm đáy ROI (cách đáy ≤ px này)
H_MIN_FRAC     = _f('H_MIN_FRAC',   0.12)  # chiều cao bbox tối thiểu so với H roi
DARK_MIN       = _f('DARK_MIN',     0.45)  # tỷ lệ pixel đen bên trong bbox (đảm bảo đủ “đen”)

# ============== VALID HYSTERESIS ============================
VALID_WIN      = _i('VALID_WIN',        8) # cửa sổ
VALID_HI       = _i('VALID_HI',         6) # bật valid khi tổng hit >= VALID_HI
VALID_LO       = _i('VALID_LO',         2) # tắt valid khi tổng hit <= VALID_LO

# ============== INTERSECTION (debounce nhiều khung) =========
INTERSECT_DEBOUNCE = _f('INTERSECT_DEBOUNCE', 1.2)  # tối thiểu giữa 2 lần publish
IX_SCAN_TOP_FRAC   = _f('IX_SCAN_TOP_FRAC',   0.35) # quét phần TRÊN của ROI
IX_COL_FRAC        = _f('IX_COL_FRAC',        0.88) # cột "đầy" >88% chiều cao zone
IX_WIDE_FRAC       = _f('IX_WIDE_FRAC',       0.40) # bề ngang cột “đầy” >40%
IX_AREA_MIN        = _f('IX_AREA_MIN',        0.24) # mật độ đen tối thiểu trong zone
IX_WIN             = _i('IX_WIN',             5)    # cửa sổ intersection nhiều khung
IX_MIN_HITS        = _i('IX_MIN_HITS',        3)    # cần ≥ 3/5 khung "raw True" mới báo

# ============== DEBUG ================================
PRINT_DBG          = _b('PRINT_DBG', True)

# ============== GStreamer ============================
Gst.init(None)

def build_pipelines():
    base = (
        "nvarguscamerasrc sensor-mode=%d ! "
        "video/x-raw(memory:NVMM), width=1640, height=1232, framerate=%d/1, format=NV12 ! " 
        % (SENSOR_MODE, FPS)
    )
    tail = (
        "nvvidconv ! video/x-raw, width=%d, height=%d, format=BGRx ! "
        "videoconvert ! video/x-raw, format=BGR ! "
        "appsink name=sink emit-signals=true max-buffers=1 drop=true sync=false"
        % (W, H)
    )
    return [base + tail]

def pull_bgr(sink, timeout_ms=220):
    sample = sink.emit("try-pull-sample", Gst.MSECOND*timeout_ms)
    if sample is None: return None
    buf  = sample.get_buffer()
    caps = sample.get_caps()
    w = caps.get_structure(0).get_value('width')
    h = caps.get_structure(0).get_value('height')
    ok, mapinfo = buf.map(Gst.MapFlags.READ)
    if not ok: return None
    try:
        arr = np.frombuffer(mapinfo.data, dtype=np.uint8)
        return arr.reshape((h, w, 3)).copy()
    finally:
        buf.unmap(mapinfo)

# ============== IMAGE PROCESSING ======================
def mask_black(bgr_roi):
    lab = cv2.cvtColor(bgr_roi, cv2.COLOR_BGR2LAB)
    hsv = cv2.cvtColor(bgr_roi, cv2.COLOR_BGR2HSV)
    L  = lab[:, :, 0]
    S  = hsv[:, :, 1]
    V  = hsv[:, :, 2]
    mL  = (L <= LAB_L_MAX)
    mVS = (V <= HSV_V_MAX) & (S <= HSV_S_MAX)
    m   = (mL | mVS).astype(np.uint8) * 255
    if MORPH_CLOSE > 0:
        m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((MORPH_CLOSE, MORPH_CLOSE), np.uint8))
    if MORPH_OPEN > 0:
        m = cv2.morphologyEx(m, cv2.MORPH_OPEN,  np.ones((MORPH_OPEN,  MORPH_OPEN),  np.uint8))
    return m

def find_contours(bw):
    tmp = cv2.findContours(bw, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    return tmp[0] if len(tmp)==2 else tmp[1]

def pick_line_blob(bw):
    cnts = find_contours(bw)
    if not cnts: return None
    Hroi, Wroi = bw.shape[:2]
    area_min = AREA_MIN_FRAC * (Hroi * Wroi)
    wmin = max(3.0, W_MIN_FRAC * Wroi)
    wmax = W_MAX_FRAC * Wroi
    hmin = H_MIN_FRAC * Hroi

    best, best_score = None, -1.0
    for c in cnts:
        x, y, w, h = cv2.boundingRect(c)
        if w < wmin or w > wmax:     continue
        if h < hmin:                 continue
        if w*h < area_min:           continue
        if h <= 0:                   continue
        aspect = float(h)/max(1.0, float(w))
        if aspect < ASPECT_MIN or aspect > ASPECT_MAX: continue
        # bắt buộc chạm đáy ROI
        if (y + h) < (Hroi - BOTTOM_TOUCH_PX): continue

        # đen đủ dày bên trong bbox
        mask = np.zeros_like(bw)
        cv2.rectangle(mask, (x,y), (x+w,y+h), 255, -1)
        dark_ratio = (bw[mask>0] > 0).mean()
        if dark_ratio < DARK_MIN: continue

        center_bias = 1.0 - abs((x + 0.5*w)/Wroi - 0.5)
        score = dark_ratio * (0.5 + 0.5*center_bias)
        if score > best_score:
            best_score = score
            best = (x, y, w, h, dark_ratio, aspect, (w*h)/(Hroi*Wroi))
    return best

def line_error_from_blob(blob, roi_w):
    x,y,w,h, dark_ratio, aspect, area_norm = blob
    cx = x + 0.5*w
    e  = ((cx/float(roi_w)) - 0.5) * 2.0
    dbg = dict(
        valid=True,
        roi_top_frac=float(ROI_TOP_FRAC),
        dark_ratio=float(dark_ratio),
        bbox=[int(x), int(y), int(w), int(h)],
        aspect=float(aspect),
        area_norm=float(area_norm),
        cx_norm=float(cx/float(roi_w)),
        err=float(ERR_SIGN*e)
    )
    return float(ERR_SIGN * e), dbg

def detect_intersection_raw(bw):
    """Tín hiệu THÔ một khung: zone trên ROI có dải đen dày & phủ ngang đủ rộng."""
    h = bw.shape[0]
    cut = int(h * (1.0 - IX_SCAN_TOP_FRAC))
    zone = bw[:cut, :] if cut > 0 else bw
    if zone.size == 0:
        return False
    col = np.sum(zone > 0, axis=0)
    tall = col > (IX_COL_FRAC * zone.shape[0])
    wide_ok = tall.sum() > (IX_WIDE_FRAC * zone.shape[1])
    area_ok = (zone > 0).mean() > IX_AREA_MIN
    return bool(wide_ok and area_ok)

# ============== MAIN ======================
def main():
    # ROS bridge
    ros = roslibpy.Ros('localhost', 9090); ros.run()
    pub_err = roslibpy.Topic(ros, '/line/error',  'std_msgs/Float32');  pub_err.advertise()
    pub_vld = roslibpy.Topic(ros, '/line/valid',  'std_msgs/Bool');     pub_vld.advertise()
    pub_ix  = roslibpy.Topic(ros, '/event/intersection', 'std_msgs/Bool'); pub_ix.advertise()
    pub_dbg = roslibpy.Topic(ros, '/line/debug',  'std_msgs/String');   pub_dbg.advertise()

    # GStreamer
    pipe = None; last_exc = None
    for s in build_pipelines():
        try:
            pipe = Gst.parse_launch(s); break
        except Exception as e:
            last_exc = e
    if pipe is None: raise RuntimeError('GStreamer pipeline parse failed: %r' % last_exc)
    sink = pipe.get_by_name('sink')
    pipe.set_state(Gst.State.PLAYING)
    if PRINT_DBG:
        print('[VISION] Camera: mode=%d → %dx%d@%d' % (SENSOR_MODE, W, H, FPS))

    # Debounce / Hysteresis
    vwin = deque(maxlen=VALID_WIN)  # cửa sổ bit valid_raw
    valid_state = False             # trạng thái valid sau hysteresis
    last_v_print = None

    ix_win = deque(maxlen=IX_WIN)   # cửa sổ bit intersection_raw
    last_ix_pub_t = 0.0

    try:
        while ros.is_connected:
            bgr = pull_bgr(sink, timeout_ms=220)
            if bgr is None:
                time.sleep(0.01); continue

            H0, W0 = bgr.shape[:2]
            y0 = int(H0 * ROI_TOP_FRAC)
            roi = bgr[y0:H0, :]

            bw = mask_black(roi)
            blob = pick_line_blob(bw)

            # --- VALID (hysteresis) & ERROR ---
            dbg_payload = {'valid': False, 'roi_top_frac': ROI_TOP_FRAC}
            if blob is None:
                vwin.append(0)
                # giữ error = 0 khi mất line
                pub_err.publish({'data': 0.0})
            else:
                e, dbg = line_error_from_blob(blob, roi.shape[1])
                vwin.append(1)
                dbg_payload = dbg
                pub_err.publish({'data': float(e)})

            hits = sum(vwin)
            if not valid_state and hits >= VALID_HI:
                valid_state = True
            elif valid_state and hits <= VALID_LO:
                valid_state = False
            # publish valid
            pub_vld.publish({'data': bool(valid_state)})

            # --- INTERSECTION (multi-frame) ---
            raw_ix = detect_intersection_raw(bw)
            ix_win.append(1 if raw_ix else 0)
            now = time.time()
            if (now - last_ix_pub_t) > INTERSECT_DEBOUNCE:
                if sum(ix_win) >= IX_MIN_HITS and valid_state:
                    pub_ix.publish({'data': True})
                    last_ix_pub_t = now

            # --- DEBUG ---
            dbg_payload['valid_hyst'] = bool(valid_state)
            dbg_payload['valid_hits'] = int(hits)
            dbg_payload['valid_win']  = int(VALID_WIN)
            pub_dbg.publish({'data': json.dumps(dbg_payload)})

            if PRINT_DBG:
                if last_v_print is None or valid_state != last_v_print:
                    print('[MONITOR] [LINE] valid=%s (hits=%d/%d)' % ('True' if valid_state else 'False', hits, VALID_WIN))
                    last_v_print = valid_state

            time.sleep(0.003)

    finally:
        try: pipe.set_state(Gst.State.NULL)
        except: pass
        for t in (pub_err, pub_vld, pub_ix, pub_dbg):
            try: t.unadvertise()
            except: pass
        try: ros.terminate()
        except: pass

if __name__ == '__main__':
    main()