#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
hud.py ― 센서 상태 화면(HUD) [broon]  (2026-11-26 사용자 지정 — white1 · white2 one.launch.py 가 함께 띄운다)
════════════════════════════════════════════════════════════════════════════════
    ros2 run broon hud                              단일 판 (white1 one.launch.py — use_hud:=false 로 끈다)
    ros2 run broon hud --ros-args -p dual:=true     듀얼 판 (white2 one.launch.py — 2026-11-30)

★구독만 한다★ — 아무것도 내지 않으니 제어에 끼어들지 않는다. 창을 닫으면 hud 노드만 끝난다.

화면 (사용자 지정 2026-11-26)
    [GPS]      (주행)      (조향)
    ─────────────────────────────
    ROS 토픽 값 (작은 글씨)

  GPS   ★단일 판(white1 — 전방 안테나 한 대)★
        RTK 연결 상태를 색 띠로 — RTK Fixed 초록 · RTK Float 노랑 · DGNSS · 단독 · 측위없음 빨강 · 수신기 · 노드 없음 회색.
        그 아래 hAcc · 위성 수 · 보정(RTCM) 경과 시간 · NTRIP 상태(/gps_status 의 NTRIP 조각).
        gps 노드는 측위가 없으면 /gps_pvt 를 아예 내지 않는다(gps.py _on_pvt) → /gps_pvt 가 PVT_FRESH_S 넘게 없으면
        /gps_status(1 Hz)로 '측위없음' · '찾는 중' · 'ID 미지정' · '데이터 없음' 을 가른다.
        ★듀얼 판(dual:=true — white2, 2026-11-30 사용자 지정 'GPS 칸 안에 전방 · 후방')★ 같은 칸을 위아래로 나눈다 :
        전방 띠 · 후방 띠(색은 위와 같다, 후방 = /gps_pvt_rear), 그 아래 hAcc · 위성(전방 / 후방) · 보정 경과 시간 ·
        ★간격★(/gps_dual — 같은 측위 시각 두 안테나 거리, antenna_base_m ± base_tol_m 이면 초록 · 벗어나면 빨강 —
        driving 이 그때 듀얼 헤딩을 버린다) · ★자세★(/ego_state 의 자세 방식 — 듀얼 초록 · 전방만 · 후방만 노랑 ·
        헤딩 전 회색) · NTRIP. 창 크기는 단일 판과 같고 아래 토픽 줄만 두 줄 늘었다.
  주행  세로 막대 −92 ~ +92 펄스 (위 = 전진). ★굵은 파랑 = 명령(/cmd_vel 펄스)★ · ★얇은 주황 = 우노 실측(/enc_pot[2])★.
  조향  반원 계기 −21 ~ +21° (− 좌 · + 우). ★굵은 파랑 바늘 = 명령(/cmd_vel 조향)★ · ★얇은 주황 바늘 = 실측(/enc_pot[3])★.
        보기 좋게 눈금을 넓혔다 — 화면 바늘 각(±70°)이 바퀴 각(±21°)과 같지는 않다.
  '명령' = 아두이노(broon/arduino)로 들어가는 값 (사용자 지정 — 명령은 굵게, 실측은 다른 색으로 얇게) :
    · /cmd_vel 의 마지막 올바른 값. arduino 는 받는 즉시 우노로 한 줄 보내고 되풀이하지 않는다. 우노는 2 초(CMD_TIMEOUT_MS)
      동안 새 줄이 없으면 구동만 PWM 0 으로 세운다(조향은 유지) → /cmd_vel 이 CMD_TIMEOUT_S 넘게 없고 펄스가 0 이 아니면
      주행 막대를 흐리게 그리고 '시한 정지' 를 띄운다.
    · 길이 · 범위가 틀린 /cmd_vel 은 arduino 가 버리므로 막대에도 넣지 않는다(아래 토픽 줄에만 '버림' 으로).
    · E-STOP(/estop 1) 동안은 arduino 가 /cmd_vel 을 막고 '0 0' 을 보낸다 → 명령을 0 · 0 으로 그리고 빨간 E-STOP 을 띄운다.
  실측(/enc_pot)이 FB_STALE_S 넘게 없으면(우노 · arduino 노드 없음) 얇은 표시를 그리지 않는다.
  아래 토픽 줄은 막힘 · 버림과 상관없이 받은 값 그대로다.

구독
  /gps_pvt (Float64MultiArray — gpsdev 의 10칸 규약) · /gps_status (String) · /cmd_vel (Int32MultiArray) ·
  /enc_pot (Float64MultiArray 4칸) · /estop (Int32, 래치) · /joy318 (Int32) · /arduino_status (String)
  듀얼 판만 : /gps_pvt_rear (10칸) · /gps_dual (14칸 — [13] 간격) · /ego_state ([2] 헤딩 · [6] 자세 방식)
파라미터 : dual (기본 false) · antenna_base_m (0.73 — 2026-12-02 휠베이스와 같게) · base_tol_m (0.2) — 간격 색 기준(white2 런치가 driving 과 같은 값을 넘긴다)

창 크기는 처음 배치로 고정한다 — 글자 길이가 바뀌어도 창이 늘었다 줄었다 하지 않게(joy 창과 같다, 2026-11-23 사용자 지적).
화면(DISPLAY)이 없으면 경고만 하고 끝난다.
⚠️ 미검증 — 문법 검사 · 빌드 · 가짜 값으로 창 모양만 봤다(ROS 없이). 실제 GPS · 우노와 함께 띄워 본 적이 없다.
   듀얼 판(2026-11-30)도 같다 — 가짜 값의 계산 · 창 모양만.
"""

import math
import os
import signal
import threading
import time

import rclpy
import rclpy.executors
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Float64MultiArray, Int32, Int32MultiArray, String

from broon import boards
from broon.boards import CMD_TOPIC, ENC_POT_TOPIC, ESTOP_TOPIC, JOY318_TOPIC
from broon.gpsdev import (GPS_DUAL_FIELDS, GPS_DUAL_TOPIC, GPS_PVT_FIELDS, GPS_PVT_REAR_TOPIC, GPS_PVT_TOPIC,
                          Q_DGPS, Q_FIXED, Q_FLOAT, Q_LABEL, Q_NONE, Q_SPS)

GPS_STATUS_TOPIC = '/gps_status'
ARDUINO_STATUS_TOPIC = '/arduino_status'
EGO_TOPIC = '/ego_state'     # white2 driving — [2] 헤딩 [deg] · [6] 자세 방식 (pose.py MODE_*)

PVT_FRESH_S = 1.0            # /gps_pvt(10 Hz)가 이만큼 없으면 /gps_status 로 상태를 가린다 (측위없음이면 아예 안 온다)
STATUS_FRESH_S = 3.0         # /gps_status · /arduino_status (1 Hz) 가 이만큼 없으면 그 노드가 없는 것으로 본다
CMD_TIMEOUT_S = 2.0          # 우노 broon_1119 의 CMD_TIMEOUT_MS — 새 줄이 이만큼 없으면 우노가 구동을 세운다
FB_STALE_S = 0.5             # /enc_pot(20 Hz)가 이만큼 없으면 실측을 그리지 않는다 (joy 와 같다)
JOY318_FRESH_S = 0.5         # /joy318(0.1 s 마다)이 이만큼 없으면 조이스틱 · 휴대폰 OFF
RTCM_OLD_S = 5.0             # 보정(RTCM)이 이보다 오래됐으면 노랑
GUI_HZ = 20

# ── 화면 ──
PANEL_H = 300
GPS_W, DRV_W, STR_W = 250, 170, 300
BG = "#1e1e1e"
PAD_BG = "#2b2b2b"
LINE = "#4a4a4a"
TEXT = "#dddddd"
DIM = "#9e9e9e"
CMD_COLOR = "#4fc3f7"        # 명령 — 굵게 (joy 창의 /cmd_vel 글자색과 같다)
CMD_DIM = "#285e73"          # 명령이 끊겨 우노가 시한 정지했을 때 · 조향 부채꼴
MEAS_COLOR = "#ff8a3d"       # 우노 실측 — 얇게
OK_COLOR = "#66bb6a"
FLOAT_COLOR = "#ffca28"
WARN_COLOR = "#ffb74d"
BAD_COLOR = "#ef5350"
IDLE_COLOR = "#3a3a3a"
DARK_TEXT = "#1e1e1e"
FONT = "Consolas"

Q_FILL = {Q_FIXED: (OK_COLOR, DARK_TEXT), Q_FLOAT: (FLOAT_COLOR, DARK_TEXT),
          Q_DGPS: (BAD_COLOR, "#ffffff"), Q_SPS: (BAD_COLOR, "#ffffff"), Q_NONE: (BAD_COLOR, "#ffffff")}
GRAY_FILL = (IDLE_COLOR, TEXT)
NTRIP_KO = {"off": ("끔", DIM), "wait_pos": ("위치 기다림", WARN_COLOR), "connecting": ("접속 중", WARN_COLOR),
            "retry": ("재시도", WARN_COLOR), "fatal": ("실패", BAD_COLOR)}
# white2 pose.py 의 MODE_NONE · FRONT · REAR · DUAL (0 ~ 3)
EGO_MODE_VIEW = {0: ("헤딩 전", DIM), 1: ("전방만", WARN_COLOR), 2: ("후방만", WARN_COLOR), 3: ("듀얼", OK_COLOR)}
DUAL_ROLES = (("전방", 'pvt', 'pvt_t'), ("후방", 'pvt2', 'pvt2_t'))     # (gps_status 의 이름, snapshot 키)


# ── 값 → 화면에 그릴 것 (ROS · tkinter 없이 계산만) ─────────────────────────────
def age_text(age):
    return f"{age:.1f} s 전" if age < 10 else f"{age:.0f} s 전"


def signed(v, digits=0):
    """+75 · −12.4 · 0 (0 에는 부호를 붙이지 않는다)."""
    text = f"{v:+.{digits}f}"
    return text[1:] if float(text) == 0 else text


def split_gps_status(text):
    """/gps_status 한 줄 → (GPS 조각, NTRIP 조각). gps.py publish_status 가 ' | ' 로 잇는다(단일이면 'GPS …' 하나 + 'NTRIP …')."""
    gps_part, ntrip_part = "", ""
    for part in text.split(" | "):
        if part.startswith("NTRIP"):
            ntrip_part = part
        elif not gps_part:
            gps_part = part
    return gps_part, ntrip_part


def ntrip_view(ntrip_part):
    """NTRIP 조각 → (글자, 색). gps.py 는 수신 중이면 'NTRIP 수신 …KB', 아니면 'NTRIP <ntrip.status> <detail>'."""
    if not ntrip_part:
        return "---", DIM
    words = ntrip_part.split()
    if len(words) >= 2 and words[1] == "수신":
        return "수신 중", OK_COLOR
    return NTRIP_KO.get(words[1] if len(words) >= 2 else "", (" ".join(words[1:])[:12] or "---", WARN_COLOR))


def gps_view(s, now):
    """→ dict(badge, fill, fg, detail, rows=[(이름, 값, 색) × 4])."""
    pvt_ok = s['pvt'] is not None and now - s['pvt_t'] <= PVT_FRESH_S
    status_ok = bool(s['gps_status']) and now - s['gps_status_t'] <= STATUS_FRESH_S
    gps_part, ntrip_part = split_gps_status(s['gps_status']) if status_ok else ("", "")
    ntrip = ntrip_view(ntrip_part)
    if pvt_ok:
        pvt = s['pvt']
        q = int(pvt[2]) if math.isfinite(pvt[2]) else Q_NONE
        fill, fg = Q_FILL.get(q, GRAY_FILL)
        hacc, sv, rtcm = pvt[3], pvt[6], pvt[8]
        if not math.isfinite(rtcm):
            rtcm_row = ("없음", WARN_COLOR)
        else:
            rtcm_row = (age_text(rtcm), WARN_COLOR if rtcm > RTCM_OLD_S else OK_COLOR)
        rows = [("hAcc", f"{hacc * 100:.1f} cm" if hacc < 1.0 else f"{hacc:.2f} m", TEXT),
                ("위성", f"{int(sv)}" if math.isfinite(sv) else "---", TEXT),
                ("보정", *rtcm_row),
                ("NTRIP", *ntrip)]
        return dict(badge=Q_LABEL.get(q, "?"), fill=fill, fg=fg, detail="", rows=rows)
    rows = [("hAcc", "---", DIM), ("위성", "---", DIM), ("보정", "---", DIM), ("NTRIP", *ntrip)]
    if not status_ok:
        return dict(badge="gps 노드 없음", fill=GRAY_FILL[0], fg=GRAY_FILL[1],
                    detail="/gps_pvt · /gps_status 가 안 온다", rows=rows)
    if "측위없음" in gps_part:
        badge, (fill, fg) = "측위없음", Q_FILL[Q_NONE]
    elif "찾는 중" in gps_part:
        badge, (fill, fg) = "수신기 찾는 중", GRAY_FILL
    elif "ID 미지정" in gps_part:
        badge, (fill, fg) = "ID 미지정", GRAY_FILL
    else:
        badge, (fill, fg) = "데이터 없음", GRAY_FILL
    return dict(badge=badge, fill=fill, fg=fg, detail=gps_part[:34], rows=rows)


def split_dual_status(text):
    """듀얼 /gps_status 한 줄 → {'전방': 조각, '후방': 조각, 'NTRIP': 조각} (gps.py publish_status — 이름이 앞에 온다)."""
    out = {}
    for part in text.split(" | "):
        for key in ("전방", "후방", "NTRIP"):
            if part.startswith(key) and key not in out:
                out[key] = part
    return out


def dual_badge(pvt, pvt_ok, part, status_ok):
    """한 수신기의 띠 → (글자, 바탕색, 글자색). 측위가 오면 품질, 안 오면 /gps_status 조각으로 가른다."""
    if pvt_ok:
        q = int(pvt[2]) if math.isfinite(pvt[2]) else Q_NONE
        return (Q_LABEL.get(q, "?"), *Q_FILL.get(q, GRAY_FILL))
    if not status_ok:
        return ("노드 없음", *GRAY_FILL)
    if "측위없음" in part:
        return ("측위없음", *Q_FILL[Q_NONE])
    if "찾는 중" in part:
        return ("찾는 중", *GRAY_FILL)
    if "ID 미지정" in part:
        return ("ID 미지정", *GRAY_FILL)
    return ("데이터 없음", *GRAY_FILL)


def gps_view_dual(s, now):
    """듀얼 판 → dict(sides=[dict(role, badge, fill, fg) × 2], rows=[(이름, 값, 색) × 6])."""
    status_ok = bool(s['gps_status']) and now - s['gps_status_t'] <= STATUS_FRESH_S
    parts = split_dual_status(s['gps_status']) if status_ok else {}
    sides, fresh = [], []
    for role, key, key_t in DUAL_ROLES:
        pvt = s[key]
        ok = pvt is not None and now - s[key_t] <= PVT_FRESH_S
        badge, fill, fg = dual_badge(pvt, ok, parts.get(role, ""), status_ok)
        sides.append(dict(role=role, badge=badge, fill=fill, fg=fg))
        fresh.append(pvt if ok else None)

    def pair(fmt):
        return " / ".join(fmt(p) if p is not None else "---" for p in fresh)

    def hacc(p):
        return f"{p[3] * 100:.1f}cm" if p[3] < 1.0 else f"{p[3]:.1f}m"

    any_pvt = any(p is not None for p in fresh)
    rows = [("hAcc", pair(hacc), TEXT if any_pvt else DIM),
            ("위성", pair(lambda p: f"{int(p[6])}" if math.isfinite(p[6]) else "---"), TEXT if any_pvt else DIM)]
    ages = [p[8] for p in fresh if p is not None]      # 두 수신기는 같은 NTRIP 한 줄기를 받는다 — 경과 시간도 같다
    if not ages:
        rows.append(("보정", "---", DIM))
    elif not math.isfinite(ages[0]):
        rows.append(("보정", "없음", WARN_COLOR))
    else:
        rows.append(("보정", age_text(ages[0]), WARN_COLOR if ages[0] > RTCM_OLD_S else OK_COLOR))
    base = s['base']
    if base is None or now - s['base_t'] > PVT_FRESH_S or not math.isfinite(base):
        rows.append(("간격", "---", DIM))
    else:
        good = abs(base - s['base_m']) <= s['base_tol']
        rows.append(("간격", f"{base:.3f} m", OK_COLOR if good else BAD_COLOR))
    ego = s['ego']
    if ego is None or now - s['ego_t'] > PVT_FRESH_S:
        rows.append(("자세", "--- (driving?)", DIM))
    else:
        mode = int(ego[6]) if len(ego) > 6 and math.isfinite(ego[6]) else 0
        rows.append(("자세", *EGO_MODE_VIEW.get(mode, ("?", DIM))))
    rows.append(("NTRIP", *ntrip_view(parts.get("NTRIP", ""))))
    return dict(sides=sides, rows=rows)


def drive_view(s, now):
    """→ dict(cmd=(펄스, 조향) 또는 None, pulse_dim, drv_note, str_note, meas=(펄스, 조향각) 또는 None).
    note = (글자, 색)."""
    meas = None
    if s['enc'] is not None and now - s['enc_t'] <= FB_STALE_S:
        meas = (s['enc'][2], s['enc'][3])
    if s['estop'] == 1:
        note = ("E-STOP — 0 0", BAD_COLOR)
        return dict(cmd=(0, 0), pulse_dim=False, drv_note=note, str_note=note, meas=meas)
    cmd = s['cmd']
    if cmd is None:
        note = ("/cmd_vel 없음", DIM)
        return dict(cmd=None, pulse_dim=False, drv_note=note, str_note=note, meas=meas)
    timed_out = now - s['cmd_t'] > CMD_TIMEOUT_S and cmd[0] != 0
    drv_note = ("시한 정지 (2 s)", WARN_COLOR) if timed_out else ("", DIM)
    return dict(cmd=cmd, pulse_dim=timed_out, drv_note=drv_note, str_note=("", DIM), meas=meas)


def topic_lines(s, now):
    """아래 작은 글씨 — 받은 토픽 값 그대로 (막힘 · 버림과 상관없이)."""
    def ago(t):
        return f"   ({age_text(now - t)})"

    def pvt_line(topic, pvt, t):
        if pvt is None:
            return f"{topic:<16}--- (안 옴 — 측위가 없으면 gps 노드가 내지 않는다)"
        return (f"{topic:<16}lat {pvt[0]:.7f} lon {pvt[1]:.7f} q {pvt[2]:.0f} hAcc {pvt[3]:.3f}m "
                f"{pvt[4]:.2f}m/s sv {pvt[6]:.0f} rtcm {pvt[8]:.1f}s" + ago(t))

    lines = [pvt_line("/gps_pvt", s['pvt'], s['pvt_t'])]
    if s['dual']:
        lines.append(pvt_line("/gps_pvt_rear", s['pvt2'], s['pvt2_t']))
        base = "---" if s['base'] is None else (f"간격 {s['base']:.3f} m (설정 {s['base_m']:.2f} ± {s['base_tol']:.2f})"
                                                + ago(s['base_t']))
        ego = s['ego']
        if ego is None:
            ego_text = "---"
        else:
            mode = int(ego[6]) if len(ego) > 6 and math.isfinite(ego[6]) else 0
            head = f"{ego[2]:+.1f}°" if math.isfinite(ego[2]) else "---"
            ego_text = f"자세 {EGO_MODE_VIEW.get(mode, ('?',))[0]} · 헤딩 {head}" + ago(s['ego_t'])
        lines.append(f"/gps_dual       {base}        /ego_state  {ego_text}")
    lines.append("/gps_status     " + (s['gps_status'] + ago(s['gps_status_t']) if s['gps_status'] else "---"))
    if s['cmd_raw'] is None:
        lines.append("/cmd_vel        ---")
    else:
        raw = "[" + ", ".join(f"{v:+d}" for v in s['cmd_raw']) + "]"
        bad = "" if boards.valid_cmd(s['cmd_raw']) else "   ★길이 · 범위 밖 — arduino 가 버림★"
        lines.append(f"/cmd_vel        {raw}{ago(s['cmd_raw_t'])}{bad}")
    if s['enc'] is None:
        lines.append("/enc_pot        ---")
    else:
        e = s['enc']
        lines.append(f"/enc_pot        [{e[0]:+.0f}, {e[1]:+.0f}, {e[2]:+.0f}, {e[3]:+.1f}]"
                     f"   (받은 펄스 · 받은 조향 · 실측 펄스 · 실측 조향){ago(s['enc_t'])}")
    estop = {None: "--- (estop 노드 없음 · 아직 못 받음)", 0: "0 (해제)", 1: "1 (★E-STOP★)"}.get(s['estop'], str(s['estop']))
    j318 = (f"1 (조이스틱 · 휴대폰 ON){ago(s['joy318_t'])}" if now - s['joy318_t'] <= JOY318_FRESH_S else "— (OFF)")
    lines.append(f"/estop          {estop}        /joy318  {j318}")
    lines.append("/arduino_status " + (s['ard_status'] + ago(s['ard_status_t']) if s['ard_status'] else "---"))
    return lines


TOPIC_LINES = 6             # 단일 판 — 듀얼 판은 두 줄 더 (/gps_pvt_rear · /gps_dual · /ego_state)
TOPIC_LINES_DUAL = 8


# ══════════════════════════════════════════════════════════════════════════════
class HudNode(Node):
    def __init__(self):
        super().__init__('hud')
        self.declare_parameter('dual', False)
        self.declare_parameter('antenna_base_m', 0.73)
        self.declare_parameter('base_tol_m', 0.2)
        self.dual = bool(self.get_parameter('dual').value)
        self.base_m = float(self.get_parameter('antenna_base_m').value)
        self.base_tol = float(self.get_parameter('base_tol_m').value)
        self.lock = threading.Lock()
        self.stop_evt = threading.Event()
        self.pvt, self.pvt_t = None, 0.0
        self.pvt2, self.pvt2_t = None, 0.0             # 후방 (듀얼 판)
        self.base, self.base_t = None, 0.0             # /gps_dual[13] 두 안테나 거리
        self.ego, self.ego_t = None, 0.0               # /ego_state
        self.gps_status, self.gps_status_t = "", 0.0
        self.cmd, self.cmd_t = None, 0.0               # 마지막 '올바른' /cmd_vel (arduino 가 넘기는 것)
        self.cmd_raw, self.cmd_raw_t = None, 0.0       # 마지막으로 받은 /cmd_vel 그대로
        self.enc, self.enc_t = None, 0.0
        self.estop = None                              # None = 아직 못 받음
        self.joy318_t = 0.0
        self.ard_status, self.ard_status_t = "", 0.0
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Float64MultiArray, GPS_PVT_TOPIC, self.cb_pvt, 20)
        self.create_subscription(String, GPS_STATUS_TOPIC, self.cb_gps_status, 10)
        self.create_subscription(Int32MultiArray, CMD_TOPIC, self.cb_cmd, 50)
        self.create_subscription(Float64MultiArray, ENC_POT_TOPIC, self.cb_enc, 20)
        self.create_subscription(Int32, ESTOP_TOPIC, self.cb_estop, latched)
        self.create_subscription(Int32, JOY318_TOPIC, self.cb_joy318, 10)
        self.create_subscription(String, ARDUINO_STATUS_TOPIC, self.cb_ard_status, 10)
        if self.dual:
            self.create_subscription(Float64MultiArray, GPS_PVT_REAR_TOPIC, self.cb_pvt2, 20)
            self.create_subscription(Float64MultiArray, GPS_DUAL_TOPIC, self.cb_dual, 20)
            self.create_subscription(Float64MultiArray, EGO_TOPIC, self.cb_ego, 20)
        self.get_logger().info(
            f"HUD — GPS{' 듀얼(전방 · 후방, 간격 기준 %.2f ± %.2f m)' % (self.base_m, self.base_tol) if self.dual else ''}"
            f" · 주행 · 조향 (구독만 한다)")

    def cb_pvt(self, msg):
        if len(msg.data) < GPS_PVT_FIELDS:
            return
        with self.lock:
            self.pvt, self.pvt_t = list(msg.data), time.time()

    def cb_pvt2(self, msg):
        if len(msg.data) < GPS_PVT_FIELDS:
            return
        with self.lock:
            self.pvt2, self.pvt2_t = list(msg.data), time.time()

    def cb_dual(self, msg):
        if len(msg.data) < GPS_DUAL_FIELDS:
            return
        with self.lock:
            self.base, self.base_t = float(msg.data[13]), time.time()

    def cb_ego(self, msg):
        if len(msg.data) < 7:
            return
        with self.lock:
            self.ego, self.ego_t = list(msg.data), time.time()

    def cb_gps_status(self, msg):
        with self.lock:
            self.gps_status, self.gps_status_t = msg.data, time.time()

    def cb_cmd(self, msg):
        now = time.time()
        data = list(msg.data)
        with self.lock:
            self.cmd_raw, self.cmd_raw_t = data, now
            ok = boards.valid_cmd(data)
            if ok is not None:
                self.cmd, self.cmd_t = ok, now

    def cb_enc(self, msg):
        if len(msg.data) < 4:
            return
        with self.lock:
            self.enc, self.enc_t = list(msg.data[:4]), time.time()

    def cb_estop(self, msg):
        with self.lock:
            self.estop = int(msg.data)

    def cb_joy318(self, _msg):
        with self.lock:
            self.joy318_t = time.time()

    def cb_ard_status(self, msg):
        with self.lock:
            self.ard_status, self.ard_status_t = msg.data, time.time()

    def snapshot(self):
        with self.lock:
            return dict(pvt=self.pvt, pvt_t=self.pvt_t, gps_status=self.gps_status, gps_status_t=self.gps_status_t,
                        cmd=self.cmd, cmd_t=self.cmd_t, cmd_raw=self.cmd_raw, cmd_raw_t=self.cmd_raw_t,
                        enc=self.enc, enc_t=self.enc_t, estop=self.estop, joy318_t=self.joy318_t,
                        ard_status=self.ard_status, ard_status_t=self.ard_status_t,
                        dual=self.dual, pvt2=self.pvt2, pvt2_t=self.pvt2_t, base=self.base, base_t=self.base_t,
                        ego=self.ego, ego_t=self.ego_t, base_m=self.base_m, base_tol=self.base_tol)


# ══════════════════════════════════════════════════════════════════════════════
class HudWindow:
    """src.snapshot() 으로 값을 받아 그린다 (HudNode — 또는 시험용 가짜)."""

    # 주행 막대
    BAR_CX, BAR_HW = 100, 28
    BAR_TOP, BAR_BOT = 56, 236
    # 조향 계기
    DIAL_CX, DIAL_CY, DIAL_R = 150, 200, 110
    DIAL_SPAN = 70.0                       # ±STEER_MAX → 화면 ±70°
    VALUE_Y, MEAS_Y = 262, 284

    def __init__(self, root, src, on_close):
        import tkinter as tk
        self.root, self.src, self.on_close = root, src, on_close
        self.dual = bool(src.snapshot().get('dual'))
        root.title("broon HUD — GPS 듀얼 · 주행 · 조향" if self.dual else "broon HUD — GPS · 주행 · 조향")
        root.configure(bg=BG)

        top = tk.Frame(root, bg=BG)
        top.pack(padx=16, pady=(14, 6))
        self.cv_gps = self._card(tk, top, GPS_W, 0)
        self.cv_drv = self._card(tk, top, DRV_W, 1)
        self.cv_str = self._card(tk, top, STR_W, 2)
        tk.Frame(root, bg=LINE, height=1).pack(fill=tk.X, padx=16, pady=(6, 4))
        bottom = tk.Frame(root, bg=BG)
        bottom.pack(fill=tk.X, padx=16, pady=(0, 12))
        self.topic_labels = []
        for _ in range(TOPIC_LINES_DUAL if self.dual else TOPIC_LINES):
            label = tk.Label(bottom, text="", bg=BG, fg=DIM, font=(FONT, 9), anchor="w")
            label.pack(fill=tk.X)
            self.topic_labels.append(label)
        self._static_gps()
        self._static_drive()
        self._static_steer()
        root.protocol("WM_DELETE_WINDOW", self.on_close)
        # ★창 크기를 처음 배치로 고정★ — 토픽 줄 길이가 바뀌어도 창이 움직이지 않는다. 넘치는 글자는 오른쪽이 잘린다
        root.update_idletasks()
        w, h = root.winfo_reqwidth(), root.winfo_reqheight()
        root.geometry(f"{w}x{h}")
        root.minsize(w, h)
        self._update()

    @staticmethod
    def _card(tk, parent, width, column):
        cv = tk.Canvas(parent, width=width, height=PANEL_H, bg=PAD_BG, highlightthickness=1, highlightbackground=LINE)
        cv.grid(row=0, column=column, padx=(0 if column == 0 else 12, 0))
        return cv

    # ── 고정 그림 ──
    def _static_gps(self):
        self.cv_gps.create_text(GPS_W / 2, 18, text="GPS 듀얼" if self.dual else "GPS", fill=TEXT, font=(FONT, 16, "bold"))

    def _static_drive(self):
        c, cx, hw = self.cv_drv, self.BAR_CX, self.BAR_HW
        c.create_text(DRV_W / 2, 18, text="주행", fill=TEXT, font=(FONT, 16, "bold"))
        c.create_rectangle(cx - hw - 2, self.BAR_TOP - 2, cx + hw + 2, self.BAR_BOT + 2, fill=BG, outline=LINE)
        pmax = boards.PULSE_MAX
        for v in (pmax, pmax // 2, 0, -(pmax // 2), -pmax):
            y = self._pulse_y(v)
            c.create_line(cx - hw - 8, y, cx - hw - 2, y, fill=LINE)
            c.create_text(cx - hw - 11, y, text=f"{v:+d}" if v else "0", anchor="e", fill=DIM, font=(FONT, 9))
        c.create_text(cx + hw + 12, self.BAR_TOP + 8, text="전", fill=DIM, font=(FONT, 10))
        c.create_text(cx + hw + 12, self.BAR_BOT - 8, text="후", fill=DIM, font=(FONT, 10))

    def _static_steer(self):
        c, cx, cy, r = self.cv_str, self.DIAL_CX, self.DIAL_CY, self.DIAL_R
        c.create_text(STR_W / 2, 18, text="조향", fill=TEXT, font=(FONT, 16, "bold"))
        c.create_arc(cx - r, cy - r, cx + r, cy + r, start=90 - self.DIAL_SPAN, extent=2 * self.DIAL_SPAN,
                     style="pieslice", fill=BG, outline=LINE)
        smax = boards.STEER_MAX
        for v in range(-smax, smax + 1, 7):
            a = math.radians(self._steer_angle(v))
            c.create_line(cx + (r - 10) * math.cos(a), cy - (r - 10) * math.sin(a),
                          cx + r * math.cos(a), cy - r * math.sin(a), fill=TEXT if v == 0 else DIM, width=2)
            c.create_text(cx + (r + 15) * math.cos(a), cy - (r + 15) * math.sin(a),
                          text=f"{v:+d}" if v else "0", fill=DIM, font=(FONT, 9))
        c.create_text(cx - r, cy + 16, text="◀ 좌", anchor="w", fill=DIM, font=(FONT, 10))
        c.create_text(cx + r, cy + 16, text="우 ▶", anchor="e", fill=DIM, font=(FONT, 10))

    def _pulse_y(self, v):
        mid = (self.BAR_TOP + self.BAR_BOT) / 2
        half = (self.BAR_BOT - self.BAR_TOP) / 2
        v = max(-boards.PULSE_MAX, min(boards.PULSE_MAX, v))
        return mid - v / boards.PULSE_MAX * half

    def _steer_angle(self, deg):
        """조향 [도, + 우] → tk 각도 [도, 3 시 0 · 반시계 +]. 0° = 12 시, 우 = 시계 방향."""
        deg = max(-boards.STEER_MAX, min(boards.STEER_MAX, deg))
        return 90.0 - deg / boards.STEER_MAX * self.DIAL_SPAN

    # ── 움직이는 그림 ──
    def _draw_gps(self, g):
        c = self.cv_gps
        c.delete("dyn")
        c.create_rectangle(14, 44, GPS_W - 14, 108, fill=g['fill'], outline="", tags="dyn")
        c.create_text(GPS_W / 2, 76, text=g['badge'], fill=g['fg'], font=(FONT, 21, "bold"), tags="dyn")
        c.create_text(GPS_W / 2, 124, text=g['detail'], fill=DIM, font=(FONT, 9), tags="dyn")
        for i, (name, value, color) in enumerate(g['rows']):
            y = 160 + i * 34
            c.create_text(22, y, text=name, anchor="w", fill=DIM, font=(FONT, 12), tags="dyn")
            c.create_text(GPS_W - 22, y, text=value, anchor="e", fill=color, font=(FONT, 13, "bold"), tags="dyn")

    def _draw_gps_dual(self, g):
        """듀얼 판 — 전방 · 후방 띠 두 개 + 여섯 줄 (같은 칸 크기)."""
        c = self.cv_gps
        c.delete("dyn")
        for i, sd in enumerate(g['sides']):
            y0 = 36 + i * 46
            c.create_rectangle(14, y0, GPS_W - 14, y0 + 40, fill=sd['fill'], outline="", tags="dyn")
            c.create_text(26, y0 + 20, text=sd['role'], anchor="w", fill=sd['fg'], font=(FONT, 13, "bold"), tags="dyn")
            c.create_text(GPS_W - 26, y0 + 20, text=sd['badge'], anchor="e", fill=sd['fg'], font=(FONT, 15, "bold"),
                          tags="dyn")
        for i, (name, value, color) in enumerate(g['rows']):
            y = 148 + i * 26
            c.create_text(22, y, text=name, anchor="w", fill=DIM, font=(FONT, 11), tags="dyn")
            c.create_text(GPS_W - 22, y, text=value, anchor="e", fill=color, font=(FONT, 12, "bold"), tags="dyn")

    def _draw_drive(self, d):
        c, cx, hw = self.cv_drv, self.BAR_CX, self.BAR_HW
        c.delete("dyn")
        c.create_text(DRV_W / 2, 38, text=d['drv_note'][0], fill=d['drv_note'][1], font=(FONT, 10, "bold"), tags="dyn")
        y0 = self._pulse_y(0)
        if d['cmd'] is not None and d['cmd'][0] != 0:
            yc = self._pulse_y(d['cmd'][0])
            c.create_rectangle(cx - hw, min(y0, yc), cx + hw, max(y0, yc),
                               fill=CMD_DIM if d['pulse_dim'] else CMD_COLOR, outline="", tags="dyn")
        if d['meas'] is not None:
            ym = self._pulse_y(d['meas'][0])
            c.create_rectangle(cx - 3, min(y0, ym), cx + 3, max(y0, ym), fill=MEAS_COLOR, outline="", tags="dyn")
            c.create_line(cx - hw - 4, ym, cx + hw + 4, ym, fill=MEAS_COLOR, width=2, tags="dyn")
        c.create_line(cx - hw - 4, y0, cx + hw + 4, y0, fill=TEXT, tags="dyn")
        cmd_text = f"명령 {signed(d['cmd'][0])}" if d['cmd'] is not None else "명령 ---"
        meas_text = f"실측 {signed(d['meas'][0])}" if d['meas'] is not None else "실측 ---"
        c.create_text(DRV_W / 2, self.VALUE_Y, text=cmd_text, fill=CMD_DIM if d['pulse_dim'] else CMD_COLOR,
                      font=(FONT, 14, "bold"), tags="dyn")
        c.create_text(DRV_W / 2, self.MEAS_Y, text=meas_text, fill=MEAS_COLOR, font=(FONT, 11), tags="dyn")

    def _draw_steer(self, d):
        c, cx, cy, r = self.cv_str, self.DIAL_CX, self.DIAL_CY, self.DIAL_R
        c.delete("dyn")
        c.create_text(STR_W / 2, 38, text=d['str_note'][0], fill=d['str_note'][1], font=(FONT, 10, "bold"), tags="dyn")
        if d['cmd'] is not None:
            a = self._steer_angle(d['cmd'][1])
            if d['cmd'][1] != 0:
                c.create_arc(cx - r + 12, cy - r + 12, cx + r - 12, cy + r - 12, start=min(90.0, a),
                             extent=abs(90.0 - a), style="pieslice", fill=CMD_DIM, outline="", tags="dyn")
            ar = math.radians(a)
            c.create_line(cx, cy, cx + (r - 14) * math.cos(ar), cy - (r - 14) * math.sin(ar),
                          fill=CMD_COLOR, width=8, capstyle="round", tags="dyn")
        if d['meas'] is not None:
            am = math.radians(self._steer_angle(d['meas'][1]))
            c.create_line(cx, cy, cx + (r - 2) * math.cos(am), cy - (r - 2) * math.sin(am),
                          fill=MEAS_COLOR, width=3, capstyle="round", tags="dyn")
        c.create_oval(cx - 8, cy - 8, cx + 8, cy + 8, fill=TEXT, outline="", tags="dyn")
        cmd_text = f"명령 {signed(d['cmd'][1])}°" if d['cmd'] is not None else "명령 ---"
        meas_text = f"실측 {signed(d['meas'][1], 1)}°" if d['meas'] is not None else "실측 ---"
        c.create_text(STR_W / 2, self.VALUE_Y, text=cmd_text, fill=CMD_COLOR, font=(FONT, 14, "bold"), tags="dyn")
        c.create_text(STR_W / 2, self.MEAS_Y, text=meas_text, fill=MEAS_COLOR, font=(FONT, 11), tags="dyn")

    def _update(self):
        s, now = self.src.snapshot(), time.time()
        if self.dual:
            self._draw_gps_dual(gps_view_dual(s, now))
        else:
            self._draw_gps(gps_view(s, now))
        d = drive_view(s, now)
        self._draw_drive(d)
        self._draw_steer(d)
        for label, text in zip(self.topic_labels, topic_lines(s, now)):
            label.config(text=text)
        if not self.src.stop_evt.is_set():
            self.root.after(round(1000 / GUI_HZ), self._update)


def main(args=None):
    rclpy.init(args=args)
    node = HudNode()
    if not os.environ.get('DISPLAY') and not os.environ.get('WAYLAND_DISPLAY'):
        node.get_logger().warning("화면(DISPLAY)이 없다 — hud 를 끝낸다")
        node.destroy_node()
        rclpy.shutdown()
        return
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    stop = node.stop_evt

    def spin():
        try:
            executor.spin()
        except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
            pass
        stop.set()

    threading.Thread(target=spin, daemon=True).start()
    try:
        import tkinter as tk
        root = tk.Tk()

        def close():
            stop.set()
            root.destroy()

        HudWindow(root, node, close)

        def watch():                     # Ctrl-C · launch 종료로 spin 이 끝나면 창도 닫는다
            if stop.is_set():
                root.destroy()
            else:
                root.after(200, watch)
        root.after(200, watch)
        signal.signal(signal.SIGINT, lambda *_: stop.set())
        root.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        stop.set()
        executor.shutdown(timeout_sec=0.5)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
