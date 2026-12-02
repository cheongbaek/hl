#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
wireless.py ― 휴대폰 무선 조종 (broon 앱 ↔ joy 노드) : Wi-Fi 핫스팟 · UDP 규약 [broon]  (2026-11-23)
════════════════════════════════════════════════════════════════════════════════
ROS 를 import 하지 않는다. joy 노드가 쓴다.
2026-11-23 실기(사용자 PC · S25 Ultra) : 도우미로 손으로 켠 핫스팟(5 GHz 36ch)에 앱 v1.3 이 붙어 DHCP 10.42.0.x 를 받고
  "BRN1,…" 을 25.0 Hz · 빠짐 0 · 최대 간격 97 ms 로 보냈다. ⚠️ joy 노드와 함께(답 · 조종 · 켜고 끄기)는 아직 — 사용자가 직접 시험한다.

흐름 (2026-11-23 사용자 지정, 2026-12-01 두 모드로 나눔 — 사용자 지정)
  · ★Wi-Fi 모드(joy 인자 hotspot:=true, 런치 use_hotspot — 기본)★ : joy 노드가 켜지는 즉시 핫스팟(AP)을 만들고, 끝나면 내린다.
    ★휴대폰만 조종한다 — 실물 조이스틱 포트는 열지 않고 joy 창도 띄우지 않는다★ (상태는 콘솔에 1 초마다 한 줄).
    도중에 내려가 있으면(CHECK_S 마다 본다) 다시 만들고, 실패하면 RETRY_S 뒤 다시.
    ★외장 무선랜이 없으면 핫스팟을 켜지 않고(도우미도 부르지 않고) 기다린다 → 꽂혀 잡히는 순간 그것으로 만든다★
    (2026-12-02 사용자 지정 — 아래 '핫스팟' 의 waiting).
  · Wi-Fi 비활성화 모드(hotspot:=false) : 실물 조이스틱 + 창만. 핫스팟 · UDP 없음.
  · 휴대폰 broon 앱 : Wi-Fi 단추 → AP_SSID 를 찾아 붙는다(Android WifiNetworkSpecifier) → AP_IP:UDP_PORT 로 명령.
    앱의 터치 모드 · 조이스틱 모드(휴대폰에 조이스틱 아두이노를 OTG 로 꽂음) 둘 다 같은 규약으로 보낸다.
  · 휴대폰 ON = 실물 조이스틱 SWA ON 과 같다 — /joy318 을 낸다(자율주행 정지 · 출발 거절).
  · SSID · 비밀번호는 코드에 둔다(사용자 지정 — ★공개 리포에 보인다★).

핫스팟 — ★USB 외장 무선랜(외장 안테나)에만 띄운다 · 내장 Wi-Fi 는 건드리지 않는다★ (2026-12-01 사용자 지정)
  도우미가 sysfs 경로가 USB 인 무선 장치만 고른다(지금 RTL8822BU wlx1cbfce563fe2). 내장 무선칩(Intel AX211, wlo1)의
  Wi-Fi 인터넷 · 원격 E-STOP 은 그대로다.
  ★외장 무선랜이 없으면 만들지 않고 기다린다★ (2026-12-02 사용자 지정, 그 전에는 RETRY_S 30 s 마다 도우미를 불러 봤다) —
  joy 가 EXT_POLL_S(1 s)마다 같은 기준(sysfs 의 /sys/class/net/<장치>/device 가 USB 인 무선 장치, external_wifi)으로
  보기만 한다(root · 외부 명령 없이). 꽂혀 잡히면 NetworkManager 가 그 장치를 쓸 수 있게 될 때까지(unavailable 이
  풀릴 때까지, 최대 EXT_READY_WAIT_S) 기다렸다가 곧바로 도우미 up 을 부른다. 켜진 뒤 빠지면 곧바로 다시 기다린다.
  (2026-11-23 ~ 11-30 은 내장칩을 핫스팟 전용으로 써서 켜진 동안 Wi-Fi 인터넷이 끊겼다. 같은 칩에 가상 AP 를 더 만드는
   처음 설계는 AX211 이 managed 를 하나만 허락해(EBUSY) 안 됐다.)
  만들기 · 지우기는 root 가 필요하다 → 도우미 /usr/local/sbin/broon-ap (src/broon/hotspot/broon-ap)를 `sudo -n` 으로 부른다.
  ★처음 한 번 · 도우미를 고칠 때 · 외장 랜카드를 바꿀 때 사용자가★  sudo bash ~/hl_ws/src/broon/hotspot/setup_hotspot.sh
      (iw 설치 · 도우미 설치 · sudoers 한 줄 · ufw 가 켜져 있으면 외장 무선랜의 DHCP · DNS · UDP_PORT 허용).
  규격 : WPA2-PSK (RSN · CCMP). 대역은 도우미가 고른다 — ★2.4 GHz 6 먼저★ → 5 GHz 36 → 149 (2026-12-01 : 외장 랜카드의 5 GHz 36ch
  AP 에는 휴대폰이 붙지 못했다 — 국가 설정 00). 그 랜카드가 AP 를 못 띄우는 채널(no IR · disabled · radar)은 건너뛴다.
  주소 : PC = AP_IP(10.42.0.1/24, NetworkManager 공유 모드) · 휴대폰은 DHCP 로 10.42.0.x. 인터넷은 나눠 주지 않는다(앱이 안 쓴다).

UDP 규약 — ASCII, 데이터그램 하나 = 줄 하나 (끝 줄바꿈은 있어도 없어도 된다). PC 는 AP_IP 에만 묶는다(바깥 인터넷 쪽에서는 안 받는다).
  휴대폰 → PC  "BRN1,<seq>,<on>,<pulse>,<steer>"
      seq   0 부터 늘어나는 정수. 같은 휴대폰에서 앞 것보다 작거나 같으면 버린다(뒤바뀐 데이터그램).
      on    1 · 0 (앱의 ON/OFF).   pulse −92 ~ 92 · steer −21 ~ 21 (− 좌) 정수 — 우노에 가는 값 그대로.
      ★OFF 거나 스틱이 가운데여도 PHONE_SEND_HZ(25 Hz)로 계속 보낸다★ — PHONE_TIMEOUT_S(0.3 s) 동안 없으면 끊긴 것으로 보고 "0 0" 마무리.
  PC → 휴대폰  받은 줄마다 "BRN1S,<seq>,<state>,<estop>,<ref>,<ang>,<meas>,<meas_ang>"
      seq = 받은 그대로.  estop 0 · 1.  뒤 넷 = 우노 되먹임(/enc_pot) — 0.5 s 넘게 없으면 네 칸 모두 빈칸.
      state  READY  휴대폰이 조종할 수 있다 · 지금 OFF
             ACTIVE 휴대폰 명령을 /cmd_vel 로 낸다 (ON)
             JOY    (2026-12-01 부터 내지 않는다 — Wi-Fi 모드는 실물 조이스틱을 쓰지 않는다. 앱 호환으로 규약에만 남긴다)
             ARM    처음 붙었거나 실물 조이스틱에서 넘어왔다 — on=0 을 한 번 받아야 ON 을 받는다
             BUSY   다른 휴대폰이 쥐고 있다 (마지막 줄 뒤 PHONE_HOLD_S 동안)
"""

import ipaddress
import os
import socket
import subprocess
import threading
import time

# ── 네트워크 (도우미 broon-ap · setup_hotspot.sh 와 같아야 한다) ──
AP_SSID = 'BRN-hl-l1QLctI38mzu'          # 2026-11-23 무작위 — 앱(E:\vibe\broon)에도 같은 값
AP_PSK = 'NIn3bZcZRTmymMDigW3i8UVc'      # WPA2 비밀번호 (사용자 지정: 코드에 둔다)
AP_IP = '10.42.0.1'                      # broon-ap 의 AP_ADDR
AP_NET = ipaddress.ip_network('10.42.0.0/24')
UDP_PORT = 47318                         # setup_hotspot.sh 의 ufw 허용 포트와 같다

# ── 핫스팟 도우미 ──
HELPER = '/usr/local/sbin/broon-ap'
SETUP_HINT = 'sudo bash ~/hl_ws/src/broon/hotspot/setup_hotspot.sh'
UP_TIMEOUT_S = 100.0                     # 도우미 'up' 최대 (후보 대역 셋, 하나마다 nmcli 가 최대 30 s)
DOWN_TIMEOUT_S = 15.0
RETRY_S = 30.0                           # 실패하면 이만큼 뒤에 다시
CHECK_S = 15.0                           # 켜진 뒤 이 간격으로 살아 있나 본다
EXT_POLL_S = 1.0                         # 외장 무선랜을 기다리는 동안 · 켜진 동안 빠졌나 이 간격으로 본다 (sysfs 만)
EXT_READY_WAIT_S = 15.0                  # 꽂힌 뒤 NetworkManager 가 그 장치를 쓸 수 있게 될 때까지 기다리는 최대
EXT_RACE_RETRY_S = 2.0                   # 꽂힌 직후 도우미가 아직 못 봐서 실패했으면 이만큼 뒤 다시 (RETRY_S 대신)
OLD_IFACE = 'broonap0'                   # 처음 설계의 가상 인터페이스 (broon-ap 의 OLD_IFACE) — 고르지 않는다

# ── 휴대폰 링크 ──
PROTO = 'BRN1'
REPLY = 'BRN1S'
PHONE_SEND_HZ = 25                       # 앱이 보내는 빈도 (앱 쪽 약속)
PHONE_TIMEOUT_S = 0.3                    # 이만큼 줄이 없으면 휴대폰이 끊긴 것
PHONE_HOLD_S = 2.0                       # 다른 휴대폰이 끼어들려면 지금 휴대폰이 이만큼 조용해야 한다
STATES = ('READY', 'ACTIVE', 'JOY', 'ARM', 'BUSY')


def parse_phone(text, pulse_max, steer_max):
    """휴대폰 줄 → (seq, on, pulse, steer) 또는 None. 정수가 아니거나 범위 밖이면 None."""
    parts = text.strip().split(',')
    if len(parts) != 5 or parts[0] != PROTO:
        return None
    try:
        seq, on, pulse, steer = (int(p) for p in parts[1:])
    except ValueError:
        return None
    if seq < 0 or on not in (0, 1) or not (-pulse_max <= pulse <= pulse_max) or not (-steer_max <= steer <= steer_max):
        return None
    return seq, on, pulse, steer


def format_reply(seq, state, estop, fb):
    """PC → 휴대폰 한 줄. fb = (ref, ang, meas, meas_ang) 또는 None(빈칸)."""
    tail = (f"{int(fb[0])},{int(fb[1])},{int(fb[2])},{fb[3]:.1f}" if fb is not None else ",,,")
    return f"{REPLY},{seq},{state},{1 if estop else 0},{tail}"


def external_wifi():
    """USB 로 붙은 무선 장치 이름(이름순 첫 것) 또는 None — ★sysfs 만 본다★ (root · 외부 명령 없음, 매 초 불러도 된다).
    도우미 broon-ap 의 wifi_dev 와 같은 기준 : /sys/class/net/<장치> 가 무선이고 device 가 …/usb… 아래. 내장(PCI)은 고르지 않는다."""
    base = '/sys/class/net'
    try:
        names = sorted(os.listdir(base))
    except OSError:
        return None
    for d in names:
        if d == OLD_IFACE:
            continue
        p = os.path.join(base, d)
        if not (os.path.isdir(os.path.join(p, 'wireless')) or os.path.exists(os.path.join(p, 'phy80211'))):
            continue
        if '/usb' in os.path.realpath(os.path.join(p, 'device')):
            return d
    return None


def device_present(dev):
    """그 네트워크 장치가 아직 붙어 있나 (sysfs)."""
    return os.path.exists(os.path.join('/sys/class/net', dev))


def nm_device_state(dev):
    """NetworkManager 가 본 그 장치의 상태 문자열 (disconnected · connected · unavailable …), 목록에 없으면 None,
    nmcli 를 못 쓰면 '?' (그때는 기다리지 않고 도우미에 맡긴다). 읽기만 한다 — root 가 필요 없다."""
    try:
        r = subprocess.run(['nmcli', '-t', '-f', 'DEVICE,TYPE,STATE', 'device', 'status'],
                           capture_output=True, text=True, timeout=5.0)
    except (OSError, subprocess.TimeoutExpired):
        return '?'
    if r.returncode != 0:
        return '?'
    for line in r.stdout.splitlines():
        parts = line.split(':')
        if len(parts) >= 3 and parts[0] == dev:
            return parts[2] if parts[1] == 'wifi' else None
    return None


class Hotspot:
    """도우미(broon-ap)를 `sudo -n` 으로 불러 핫스팟을 올리고 내린다. 부르는 일은 스레드에서 — 호출자를 막지 않는다.

    state : off(안 만듦) · waiting(외장 무선랜이 없다 — EXT_POLL_S 마다 보다가 잡히면 곧바로 starting) · starting · on ·
            failed(다음 시도는 RETRY_S 뒤 — 그사이 외장 무선랜이 빠지면 waiting) · stopping
    """

    def __init__(self, log_info, log_warn):
        self.log_info, self.log_warn = log_info, log_warn
        self.lock = threading.Lock()
        self.state = 'off'
        self.detail = ''                 # 화면용 한 줄 (대역 · 채널 · 실패 이유)
        self.next_try = 0.0
        self.next_check = 0.0
        self.next_poll = 0.0             # 외장 무선랜을 다음에 볼 때 (EXT_POLL_S)
        self.dev = None                  # 핫스팟을 띄운 외장 무선랜 장치 이름
        self.touched = False             # 한 번이라도 up 을 불렀다 → 끝낼 때 down
        self.closing = False

    @staticmethod
    def _run(args, timeout):
        try:
            r = subprocess.run(['sudo', '-n', HELPER, *args], capture_output=True, text=True, timeout=timeout)
        except FileNotFoundError as e:
            return 127, str(e)
        except subprocess.TimeoutExpired:
            return 124, f"{timeout:.0f}s 안에 안 끝났다"
        return r.returncode, (r.stdout + r.stderr).strip()

    @staticmethod
    def _why(code, out):
        low = out.lower()
        if 'password is required' in low or 'a terminal is required' in low or 'not allowed' in low or code == 127:
            return f"도우미를 쓸 수 없다 — 처음 한 번 {SETUP_HINT}"
        last = out.splitlines()[-1] if out else f"종료 코드 {code}"
        return last[:160]

    def request_up(self, now):
        """올리기 시작했으면 True. 이미 올라가는 중 · 켜짐 · 재시도 대기 · 외장 무선랜 대기면 False.
        joy 가 tick 마다 부른다 — 외장 무선랜은 EXT_POLL_S 마다 sysfs 로만 본다(도우미는 잡혔을 때만 부른다)."""
        with self.lock:
            if self.closing or self.state in ('starting', 'stopping') or now < self.next_poll:
                return False
            self.next_poll = now + EXT_POLL_S
            state, used = self.state, self.dev
        if state == 'on':
            # 켜진 동안 외장 무선랜이 빠졌으면 곧바로 기다리기로 (CHECK_S 를 기다리지 않는다)
            if used and not device_present(used):
                with self.lock:
                    if self.state == 'on' and not self.closing:
                        self.state, self.dev = 'waiting', None
                        self.detail = "외장 USB 무선랜이 빠졌다 — 다시 꽂으면 바로 켠다"
                        self.log_warn(f"📶 외장 무선랜 {used} 이 빠졌다 — 핫스팟이 꺼졌다. 다시 꽂히는 즉시 만든다")
            return False
        dev = external_wifi()
        with self.lock:
            if self.closing or self.state != state:
                return False
            if dev is None:
                if self.state != 'waiting':
                    self.state = 'waiting'
                    self.detail = "외장 USB 무선랜 기다리는 중 — 꽂으면 바로 켠다"
                    self.log_info("📶 외장 USB 무선랜이 없다 — 핫스팟을 켜지 않고 기다린다 (꽂혀 잡히는 즉시 만든다 · "
                                  "내장 Wi-Fi 는 쓰지 않는다)")
                return False
            if self.state == 'failed' and now < self.next_try:
                return False
            was_waiting = self.state == 'waiting'
            self.state, self.touched = 'starting', True
            self.detail = f"만드는 중 — {AP_SSID} ({dev})"
        if was_waiting:
            self.log_info(f"📶 외장 USB 무선랜 {dev} 이 잡혔다 — 곧바로 핫스팟을 만든다")
        threading.Thread(target=self._up, args=(dev,), daemon=True).start()
        return True

    def _wait_nm(self, dev):
        """꽂힌 직후에는 NetworkManager 가 장치를 아직 못 쓴다(목록에 없거나 unavailable) — 쓸 수 있게 될 때까지
        최대 EXT_READY_WAIT_S 기다린다. 기다리는 중 빠지거나 끝내는 중이면 False."""
        t_end = time.monotonic() + EXT_READY_WAIT_S
        while True:
            st = nm_device_state(dev)
            if st == '?' or (st is not None and not st.startswith(('unavailable', 'unmanaged'))):
                return True
            with self.lock:
                if self.closing:
                    return False
            if not device_present(dev) or time.monotonic() >= t_end:
                return True              # 판단은 도우미에 맡긴다 (실패하면 아래에서 다시)
            time.sleep(0.3)

    def _up(self, dev):
        if not self._wait_nm(dev):
            return
        code, out = self._run(['up', AP_SSID, AP_PSK], UP_TIMEOUT_S)
        ok_line = next((ln for ln in out.splitlines() if ln.startswith('OK ')), None)
        with self.lock:
            if self.closing:
                return
            if code == 0 and ok_line:
                _, band, ch, dev = (ok_line.split() + ['?', '?', '?'])[:4]
                self.state, self.dev = 'on', dev
                # 화면 한 줄에 들어가게 짧게 (joy 창은 크기가 고정이다)
                self.detail = f"켜짐 · {AP_SSID} · {'5 GHz' if band == 'a' else '2.4 GHz'} {ch}ch · {AP_IP}:{UDP_PORT}"
                self.next_check = time.monotonic() + CHECK_S
                self.log_info(f"📶 핫스팟 {self.detail} (외장 무선랜 {dev} — 내장 Wi-Fi 접속은 그대로)")
            else:
                self.state, self.dev = 'failed', None
                self.detail = self._why(code, out)
                # 꽂힌 직후 도우미가 아직 장치를 못 본 것이면 곧 다시 (빠졌으면 다음 tick 에 waiting 으로)
                wait = EXT_RACE_RETRY_S if '외장 USB 무선랜이 없다' in out else RETRY_S
                self.next_try = time.monotonic() + wait
                self.log_warn(f"📶 핫스팟을 못 만들었다 — {self.detail} ({wait:.0f}s 뒤 다시)")

    def maybe_check(self, now):
        """켜진 동안 CHECK_S 마다 살아 있나 본다 — 내려가 있으면 off 로 (joy 가 다음 tick 에 다시 올린다)."""
        with self.lock:
            if self.closing or self.state != 'on' or now < self.next_check:
                return
            self.next_check = now + CHECK_S
        threading.Thread(target=self._check, daemon=True).start()

    def _check(self):
        code, out = self._run(['status'], DOWN_TIMEOUT_S)
        with self.lock:
            if self.closing or self.state != 'on':
                return
            if code != 0:
                self.state, self.dev, self.detail = 'off', None, f"내려가 있다 ({self._why(code, out)})"
                self.log_warn(f"📶 핫스팟이 내려갔다 — {out[-120:] if out else code}")

    def down(self):
        """끝낼 때 (막는다, 최대 DOWN_TIMEOUT_S). 한 번도 올린 적이 없으면 아무것도 안 한다.
        올리는 중('up' 이 아직 도는 중)이어도 된다 — 도우미의 down 이 그 up 을 먼저 멈추고 연결을 지운다."""
        with self.lock:
            self.closing = True
            if not self.touched:
                return
            self.state = 'stopping'
        code, out = self._run(['down'], DOWN_TIMEOUT_S)
        with self.lock:
            self.state = 'off'
            self.detail = '내림' if code == 0 else f"내리기 실패 — {self._why(code, out)} (손으로: sudo {HELPER} down)"
        (self.log_info if code == 0 else self.log_warn)(f"📶 핫스팟 {self.detail}")

    def describe(self):
        with self.lock:
            return self.state, self.detail


def clear_stale(log_info, log_warn):
    """hotspot:=false 로 켤 때 — 지난번 joy 가 강제로 끝나(SIGKILL 등) 남은 핫스팟이 있으면 내린다 (스레드에서, 막지 않는다).
    도우미가 없거나(setup 전) 꺼져 있으면 아무것도 안 한다."""
    def run():
        code, _ = Hotspot._run(['status'], DOWN_TIMEOUT_S)
        if code != 0:
            return
        code, out = Hotspot._run(['down'], DOWN_TIMEOUT_S)
        if code == 0:
            log_info("📶 지난번에 남은 핫스팟을 내렸다 (hotspot:=false)")
        else:
            log_warn(f"📶 남은 핫스팟을 못 내렸다 — {Hotspot._why(code, out)} (손으로: sudo {HELPER} down)")
    threading.Thread(target=run, daemon=True).start()


class UdpLink:
    """AP_IP:UDP_PORT 에서 휴대폰 줄을 받는다 (스레드). AP 가 아직 없으면 1 s 마다 다시 묶어 본다.
    on_line(text, addr) 이 답할 줄(str)을 돌려주면 보낸 쪽으로 돌려보낸다. AP_NET 밖에서 온 것은 버린다."""

    def __init__(self, on_line, stop_evt, log_info, log_warn):
        self.on_line = on_line
        self.stop_evt = stop_evt
        self.log_info, self.log_warn = log_info, log_warn
        self.bound = False
        self.rx_n = 0
        self.bad_n = 0                   # 형식 · 출처가 틀려 버린 것
        self.sock = None

    def start(self):
        threading.Thread(target=self._run, daemon=True).start()

    def _bind(self):
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            s.bind((AP_IP, UDP_PORT))    # ★AP 주소에만★ — 바깥(인터넷 쪽) 주소로 온 줄은 받지 않는다
        except OSError:
            s.close()
            return None
        s.settimeout(0.5)
        return s

    def _run(self):
        while not self.stop_evt.is_set():
            if self.sock is None:
                self.sock = self._bind()
                if self.sock is None:
                    self.stop_evt.wait(1.0)  # AP 가 아직 없다 (주소가 안 생겼다)
                    continue
                self.bound = True
                self.log_info(f"📱 휴대폰 UDP 받기 시작 {AP_IP}:{UDP_PORT}")
            try:
                data, addr = self.sock.recvfrom(512)
            except socket.timeout:
                continue
            except OSError as e:
                if self.stop_evt.is_set():
                    break                    # 끝내는 중 — close() 가 소켓을 닫았다
                self.log_warn(f"휴대폰 UDP 오류 — 다시 묶는다: {e}")
                self._close()
                self.stop_evt.wait(1.0)
                continue
            try:
                if ipaddress.ip_address(addr[0]) not in AP_NET:
                    self.bad_n += 1
                    continue
            except ValueError:
                self.bad_n += 1
                continue
            self.rx_n += 1
            reply = self.on_line(data.decode('ascii', errors='ignore'), addr)
            if reply is None:
                continue
            try:
                self.sock.sendto(reply.encode('ascii'), addr)
            except OSError:
                pass                         # 휴대폰이 막 떠났다 — 다음 줄에서 다시

    def _close(self):
        if self.sock is not None:
            try:
                self.sock.close()
            except OSError:
                pass
        self.sock, self.bound = None, False

    def close(self):
        self._close()
