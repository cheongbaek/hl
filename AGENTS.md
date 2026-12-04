# AGENTS.md — hl_ws (HL FMA 1/5 대회 · 헤네스 브룬 T870 자율주행)

이 저장소(노트북의 `~/hl_ws` = GitHub `cheongbaek/hl`)에서 작업하는 에이전트가 **매번 먼저 읽는 문서**다.
`CLAUDE.md` 는 이 파일을 가리키기만 한다.

- **A부** — 지금 코드의 구조 · 하드웨어 · 사용자가 정한 것 · 아직 실차로 확인 못 한 것. 작업하면서 **계속 고쳐 쓴다.**
- **B부** — 대회 규정 · 코스 · 차량 조사(2026-09~10 정리). 그 뒤 정해진 것은 A부가 정본이다 — 어긋나면 A부를 따른다.

---

# A부. 작업 안내

## A0. 작업 규칙

- 사용자와는 **한국어**. 코드 주석 · 머리말도 한국어로, 기존 파일과 같은 말투로 쓴다(짧은 평서문, `★강조★`, 근거와 날짜를 적는다).
- **설계 갈림길은 코드를 쓰기 전에 묶어서 사용자에게 묻는다** — 어느 코드를 계승할지, 단위 · 통신 규약, 하드웨어 배치.
  추측으로 고르지 않는다. (실제로 물어보니 차의 아두이노 스케치 · 안테나 간격이 예상과 달랐다.)
- **각 파일 머리말(docstring)이 그 파일 동작의 정본이다.** 동작을 바꾸면 머리말도 같이 고친다.
- **실차로 확인하지 않은 것은 '미검증' 이라고 적는다.** 확인되면 A5 목록에서 지운다. 시뮬레이션 결과를 실차 결과처럼 적지 않는다.
- 빌드 : `cd ~/hl_ws && colcon build` — **symlink 설치가 아니다.** 소스를 고치면 다시 빌드해야 반영된다. ROS 2 Humble, Ubuntu 22.04.
- 커밋 · 푸시는 **사용자가 말할 때만.** 브랜치는 `main` (2026-11-11 사용자 지시로 만들었다. GitHub 기본 브랜치 설정은 예전 `claude/friendly-fermi-yns0jt` 그대로다).
- **★공개 리포다★** — 주행 경로 · 주행 기록 CSV(`src/*/gps_data`, `src/*/ros2bag`)는 `.gitignore` 로 막아 두었다.
  좌표가 든 파일을 새로 올리기 전에 사용자에게 확인한다. (`tool/` 의 시험 기록 CSV 와 `tool/info.md` 의 NTRIP 접속 정보는 전부터 올라가 있다.)
- 루트의 `white/`(레거시)는 사용자 지시(2026-11-11)로 **그대로 둔다** — 고치거나 지우지 않는다(A1).
- `src/white1/white1/pose.py` 와 `src/white2/white2/pose.py` 는 **같은 파일**이다. 한쪽을 고치면 다른 쪽에 복사한다.
- **아두이노 스케치는 ino 파일만 쓴다 — 에이전트가 보드에 올리지 않는다**(2026-11-12 사용자 지시). 사용자가 VS Code 에서 관리하고
  Arduino IDE 에 복사 · 붙여넣기 해서 올린다 → 'ino 이름 = 폴더 이름' 규칙은 신경 쓰지 않는다.
  (R4 코어는 `~/.arduino15/packages/arduino/hardware/renesas_uno/1.6.0` 에 있다 — 핀 · 타이머 대응은 그 `variants/MINIMA` 에서 본다. `arduino-cli` 는 PATH 에 없다.)
- ★**에이전트의 시험은 이 PC 의 내장 Wi-Fi(wlo1 — 이 PC 의 인터넷 · 원격 세션)를 건드리지 않는다**★ (2026-11-30 · 12-01 사용자 지시).
  핫스팟(Wi-Fi 모드)을 시험할 때는 ★USB 외장 무선랜으로만★ 한다 — 2026-12-01 부터 도우미 broon-ap 는 USB 무선 장치에만 핫스팟을 띄운다.
  ★먼저 설치본이 새 도우미인지 볼 것★ : `diff src/broon/hotspot/broon-ap /usr/local/sbin/broon-ap` 가 다르면(옛 도우미는 첫 Wi-Fi 장치 =
  내장 칩을 썼다) 사용자가 `sudo bash ~/hl_ws/src/broon/hotspot/setup_hotspot.sh` 를 다시 돌리기 전에는 Wi-Fi 모드를 띄우지 않는다
  (그때는 `use_hotspot:=false` · `w1_off` · `w2_off` · `-p hotspot:=false`). 기본값이 true 라 인자를 빼먹으면 Wi-Fi 모드로 뜬다.
  (ROS 실행 시험은 원래 사용자가 한다 — 2026-11-23. 실제 포트를 여는 arduino · gps 노드는 에이전트가 띄우지 않는다.)

## A1. 저장소 구조

```
hl_ws/                         ROS 2 워크스페이스 겸 리포 루트
├── AGENTS.md · CLAUDE.md
├── src/                       ROS 2 패키지 (colcon 이 빌드하는 것은 여기뿐)
│   ├── broon/                 ★하드웨어★ — 차를 움직이는 것은 broon 만으로 된다 (2026-11-19 개편, 사용자 지정)
│   │                            arduino(판별 · 구동 우노 브리지) · joy(조이스틱 → /cmd_vel + 화면) · record(기록 CSV) ·
│   │                            estop(원격 E-STOP — domichat) · gps · gps_setting · check · kill · hud(센서 상태 창 — white1 · white2 런치가 띄운다),
│   │                            launch/broon.launch.py(= joy · arduino · record · estop), ros2bag/(기록)
│   ├── white/                 단일 GPS(뒷차축 위) + IMU + 아두이노 Mega(문자열 규약)          [2026-11-09]
│   ├── white1/                ★자율주행 알고리즘★ — 단일 GPS(전방 안테나), IMU 없음, 하드웨어는 broon [2026-11-11, 11-19 개편]
│   │                            driving · mapping · prompt · pose · paths, launch/one.launch.py
│   └── white2/                ★자율주행 알고리즘★ — 듀얼 GPS(전방 + 후방 안테나), IMU 없음, 하드웨어는 broon
│                                [2026-11-11, ★11-30 broon 규약으로 다시 만듦 — white1 과 비교 시험★] 헤딩 · 위치만 white1 과 다르다.
│                                driving · mapping · prompt · pose · paths, launch/one.launch.py (record.py 는 옛 판 — 런치가 안 띄운다)
├── tool/                      ROS 가 아닌 도구 · 시험 기록 (2026-11-11 루트에서 옮겼다)
│   ├── gps_mapper.py          단일 GPS 매핑 · 고정점 검증 기록 GUI (Windows · Ubuntu)
│   ├── gps_mapper_dual.py     GPS 2대 동시 기록 — ★옛 CSV 양식 그대로★ (gps_mapper.py 와 같은 폴더에 둬야 돈다)
│   ├── reminding.py           고정점 검증 기록 분석 GUI (새 양식의 point_*.csv 만 읽는다)
│   ├── gpstest.py             F9P + NTRIP 측정 스크립트
│   ├── joy.py                 조이스틱 '메가'(joy.ino) → 구동 '우노'(arduino_code/dualtest_1118.ino) 중계 + 화면 (2026-11-18, mad PC 의 joy_gold.py 를 고침).
│   │                            "J," 줄을 보내는 아두이노 = 조이스틱, 나머지 = 구동. L 세로 → 펄스 ±92, R 가로 → 조향 ±21°(정수), 바뀌면 곧바로 + 0.2 s 마다 우노로.
│   │                            OFF · 보정 중 · 끊김 · 닫기 → "0 0". 우노 출력을 "U,펄스,각" 으로 메가 LCD 에 넘긴다. --joy/--drive 로 포트 지정, --nogui
│   ├── joy.ino                조이스틱 '메가' 2560 (2026-11-18, mad PC 의 joy4.ino 를 고침) — 4 ms(250 Hz)마다 "J,x1,y1,k1,x2,y2,k2,swa,swb,on".
│   │                            SWA = ON/OFF(켜면 OFF), SWB = 타이머(짧게 시작·일시정지·재개, 1 초 길게 0) — 둘 다 보드 안에서. I2C LCD 16×2(0x27/0x3F)
│   │                            "00:00:00     OFF" / "REF:+35 -12 00km"(속도계 00 고정). ★라이브러리 "LiquidCrystal I2C"(Frank de Brabander) 필요★
│   ├── joy_nolcd.ino          joy.ino 에서 LCD 관련(I2C LCD · 'U' 줄 해석 · SWB 타이머)을 모두 뺀 판 (2026-11-19, LCD 교체 전까지).
│   │                            핀 · 250 Hz · "J,…,on" 줄 · J,RESET · SWA ON/OFF 는 같다 → PC 쪽 그대로. 라이브러리 없음. 컴파일만 했다
│   ├── joy_nano.ino           joy_nolcd.ino 를 나노(ATmega328P)로 — ★핀만 다르다★ (2026-11-19). L A4 · A5 · D8, R A6 · A7 · D5, SWA D7 · SWB D6.
│   │                            우리 나노는 FTDI FT232R(0403:6001, /dev/ttyUSB*). 실물로 줄 250 Hz · broon 판별 · joy 영점까지 확인
│   ├── arduino_code.ino       white 용 Mega 펌웨어 초안(white_fw) — ★보드에 올린 적 없다★
│   ├── arduino_code/          UNO R4 Minima 시험 스케치 (2026-11-12) — 모터 1개 PWM 손 입력 + 엔코더 계측
│   │                            pulsetest_interrupt_1112.ino : 2 · 3번 핀 인터럽트(CHANGE)로 A · B 상 에지 수를 1 s 마다 따로 (11-16 바꿈)
│   │                            pulsetest_count_1112.ino     : 카운터 클릭(LS7366R, SPI)으로 0.1 s 마다 펄스 수
│   │                            analog_input.ino             : 가변저항(A0) analogRead 값을 딜레이 없이 그대로 (mad-code dc_0701_potential.ino 에서)
│   │                            master_test_input.ino        : 시리얼 명령으로 0 ~ 13 · A0 ~ A5 핀 하나씩 출력(HIGH · LOW · PWM) · 읽기(풀업 0/1 · 아날로그)
│   │                            steer_test_1116.ino          : 조향 PID 튜닝 (2026-11-16) — 드라이버 PWM 10 · DIR 8, 가변저항 A0, 게인 · 목표각을 시리얼로.
│   │                                                           레거시에서는 가변저항 값만 가져왔다(드라이버가 다른 모델). 출력은 "명령각 실제각 -21 21"(뒤 둘은 눈금 고정용 직선) 뿐
│   │                            pulse_test_1118.ino          : 구동 속도 PID 튜닝 (2026-11-18) — 핀은 pulsetest_interrupt 와 같다(PWM 5 · DIR 6 · 엔코더 2 · 3).
│   │                                                           REF · 측정 = '최근 100 ms A+B 에지 수'(10 ms 마다 이동창), REF 부호 = 방향, PWM 0 ~ 상한.
│   │                                                           레거시 구동 PID 엔 와인드업 방지가 없어 조건부 적분으로 바꿨다. 출력은 "REF 측정 PWM"(PWM 음수 = 역방향) 뿐. 기본 Kp 3 · Ki 30 · Kd 0
│   │                                                           |PWM| 이 줄 때만 변화율 제한 `r`(기본 1000 PWM/s, 막힌 동안 I 멈춤) — 이 드라이버는 낮은 PWM 이면 제동이 걸려
│   │                                                           감속 충격이 났다(11-18). REF 0 은 그 제한대로 서고 `s` 는 바로 선다. 1000 으로 실차 감속 시험 OK(사용자) → dualtest 에도 옮겼다
│   │                            dualtest_1118.ino            : 주행 · 조향 동시 제어 (2026-11-18) — pulse_test_1118 + steer_test_1116 을 합쳤다(핀 · PID · 게인 그대로, 게인 명령 없음).
│   │                                                           입력 "목표펄스 목표조향각"(둘 다 정수만 — 소수점이 든 줄은 통째로 버린다, 예 35 -20, |펄스| ≤ 92 · 각 ±21 로 자른다, s = 둘 다 정지),
│   │                                                           출력 "목표펄스 목표조향각 실제펄스 실제조향각" 뿐. 실차에서 방향 · 부호 정상(11-18 사용자).
│   │                                                           주행에 pulse_test 의 하강 제한 1000 PWM/s 를 고정값(`DRV_DN_RATE`)으로 넣었다 — 목표 펄스 0 은 그대로 서고 s 는 바로
│   │                            broon_1119.ino               : 전방 · 후방 구동 + 조향 (2026-11-19) — dualtest_1118 에 후방 구동 드라이버를 더했다.
│   │                                                           ★핀 (2026-11-30 사용자 배치) : 전방 PWM 5 · DIR 4, 후방 PWM 6 · DIR 7, 조향 PWM 9 · DIR 8, 엔코더 2 · 3, 가변저항 A0★
│   │                                                           (dualtest 는 전방 DIR 6 · 조향 PWM 10 이었다). PWM 5 · 6 · 9 = GPT2 · GPT0 · GPT7 로 서로 다른 타이머,
│   │                                                           DIR 4 · 7 · 8 은 짝 PWM 과 같은 타이머의 다른 채널 핀이지만 GPIO 로만 쓴다(analogWrite 는 자기 핀만 바꾼다 — 머리말).
│   │                                                           후방은 엔코더 없이 전방 PID 출력과 같은 DIR 수준 · 같은 PWM. 입출력 형식은 dualtest 그대로(joy.py 그대로 쓴다).
│   │                                                           명령 시한 `CMD_TIMEOUT_MS`(기본 2000) : 올바른 줄이 그동안 없으면 구동 둘을 바로 PWM 0(하강 제한 없이), 조향은 마지막 목표각 유지.
│   │                                                           버린 줄은 시한을 늘리지 않고, 다음 올바른 줄이 오면 다시 달린다.
│   │                            pulsetest_quad_1118.ino      : A · B 위상차 계측 (2026-11-18) — 핀 · PWM 입력은 pulsetest_interrupt 와 같다.
│   │                                                           RISING 인터럽트 + micros, A 상승마다 "(B↑ − 앞 A↑) / A 주기 × 360" 을 곧바로 한 줄(−179.9 ~ 180.0, 부호 = 방향).
│   │                                                           카운터 클릭 x4 가 되는지 보려고 만들었다 — LS7366R 은 90° 가 '이상값', 조건은 에지 간격 t4 > t3 (5 V 26 ns)
│   │                            legacy_white.ino             : ★백업★ Mega 종합 주행 펌웨어 '하네스 T8 PID Control Vr.1'
│   │                                                           (`~/Arduino/arduino_backup/arduino_backup.ino` 2026-05-13 을 그대로 복사, 고치지 않는다)
│   ├── info.md                장비 · NTRIP 접속 정보 · GPS 칩 고유 ID
│   └── gps_data/ · gps_check_data/ · gps_data_single/     시험 기록 (대부분 옛 양식)
├── white/                     ★레거시★ gold 의 T870 시절 패키지 복사본(2026-09-30). 손대지 않는다
└── build/ · install/ · log/   colcon 산출물 (git 무시)
```

- **레거시 `white/` 는 리포에만 있고 이 노트북의 작업 폴더에는 없다** — git sparse-checkout 으로 빼 두었다
  (`git sparse-checkout list` → `/*`, `!/white/`). 워크스페이스 안에 같은 이름의 패키지가 둘이면 colcon 이
  "Duplicate package names" 로 멈추기 때문이다. 다른 곳에 새로 clone 하면 `white/` 가 풀리므로 같은 설정을 하거나
  `white/COLCON_IGNORE` 없이 빌드하지 말 것.
- 경로 CSV 는 패키지마다 `src/<패키지>/gps_data`. 주행 기록은 white1 · white2 모두 ★`src/broon/ros2bag`★ 한 곳(broon/record — 수동 `rec_*` ·
  자율 `route_*`, white2 는 2026-11-30 부터). white 는 아직 `src/white/ros2bag`.

## A2. 패키지 · 실행

| 패키지 | 구성 | 헤딩 | 아두이노 |
|---|---|---|---|
| `white` | GPS 1대(뒷차축 위) + IMU(iAHRS) | 직진 초기화 → 자이로 적분 + GPS 로 보정 | Mega, 문자열 `C,틱,조향` 115200 bps, 바퀴 속도 수신 |
| `white1` | GPS 1대(★전방★ — 뒷차축에서 `antenna_base_m` 앞) | 직진 초기화 → 전방 안테나 궤적으로 뒷차축 · 헤딩 추적 | `broon/arduino` — `/cmd_vel` [펄스, 조향] 정수 |
| `white2` | GPS 2대(전방 + ★후방 = 뒷차축 위★) | 매 측위 후방 → 전방 방향(둘 다 Float 이상 · 간격 정상). 서서 확정(둘 다 Fixed). 아니면 믿을 쪽 하나로 | `broon/arduino` — `/cmd_vel` [펄스, 조향] 정수 (2026-11-30 부터) |
| `broon` | 하드웨어 노드 · 도구 (arduino · joy · record · gps · gps_setting · check · kill) | — | — |

```bash
ros2 run broon gps_setting              # 전방 · 후방에 어느 GPS(칩 ID)를 달았는지 — GUI, [저장] 을 눌러야 반영
ros2 run broon check [--dual] [--no-joy]    # 런치 전 장치 점검 — GPS · 구동 아두이노 · 조이스틱
ros2 launch broon broon.launch.py       # 손으로 몰기 + 수동 기록 (joy · arduino · record) — GPS 는 별도 ros2 run broon gps
ros2 run broon record                   # 수동 기록만 — 아무 키 · Ctrl+C 로 저장하고 끝 (rec_<연도월일>_<시분초>.csv)
ros2 run broon kill [--dry-run]         # 남은 ROS2 를 한 번에 정리 (gold nxde kill 과 같은 기능)
ros2 run broon estop                    # 원격 E-STOP 만 (두 런치가 함께 띄운다 — use_estop:=false 로 끈다). 웹 domiman.duckdns.org/estop
ros2 launch white1 one.launch.py        # 자율주행 (gps · arduino · joy · hud · driving · mapping · record · estop) — 별 터미널에서 ros2 run white1 prompt (축약어 w1p)
                                        #   use_hotspot:=false 휴대폰 무선 조종(핫스팟) 없이 · use_hud:=false HUD 창 없이
ros2 run broon hud                      # HUD 만 — GPS RTK 상태 · 주행 · 조향(명령 굵게 · 우노 실측 얇게) · 토픽 값 (구독만)
ros2 launch white2 one.launch.py        # 듀얼 GPS 자율주행 — white1 과 같은 구성(gps dual · arduino · joy · hud 듀얼 판 · driving · mapping ·
                                        #   record · estop), 같은 인자 + dual_min_quality · base_tol_m · rear_antenna_offset_m. 별 터미널에서 ros2 run white2 prompt (축약어 w2p)
ros2 launch white  one_launch.py        #                      ros2 run white  prompt   (IMU · Mega 구성. 점검은 ros2 run white check)
```

- **bashrc 축약어** (2026-11-26 사용자 지정 — `~/.bashrc` 끝 'hl_ws 축약어' 묶음). 새 터미널에서는 `hlsb` 를 먼저 한다.
  `sb` = ★지금 폴더의★ `source install/setup.bash`(워크스페이스로 옮긴 뒤 쓴다 — gold_ws 에서도 같게) ·
  `hlsb` = cd ~/hl_ws 뒤 `source install/setup.bash` (2026-11-30 — 옛 `sbhl` 은 없앴다) · `hl` = cd ~/hl_ws · `w1` / `w1_off` = white1 one.launch.py `use_hotspot:=true` / `false` ·
  `w2` / `w2_off` = white2 one.launch.py 같은 인자(2026-11-30 부터 white2 도 joy 를 띄워 효과가 있다) ·
  ★`w1_slow` / `w2_slow`★ = `w1` / `w2` + `max_pulse:=20` (2026-12-02 — 느린 자율주행, 속도 상한 20 펄스. 상한을 바꾸려면 bashrc 의 그 숫자를
  고치거나 `w1 max_pulse:=15` 처럼 손으로 준다) ·
  `w1p` / `w2p` = 별 터미널의 `ros2 run white1 prompt` / `ros2 run white2 prompt` ·
  `gps` = ros2 run broon gps_setting · `fuck` = ros2 run broon kill (남은 ROS2 정리, 2026-11-30) · `ccw1` · `ccw2` · `ccbr` = cd ~/hl_ws 뒤 `colcon build --packages-select` white1 · white2 · broon ·
  `ccb` = cd ~/hl_ws 뒤 전체 `colcon build` · ★`ehdna`(한글 자판 '도움') = 이 축약어 목록을 보여 준다★(2026-11-30 — bashrc 묶음의 alias 줄을
  그대로 읽어 보이므로 축약어를 더해도 따로 고칠 것이 없다. ★bash 내장 기능만★(read · [[ =~ ]] · printf) — ROS · 외부 명령을 쓰지 않는다).
  이름을 바꾸거나 더하면 여기와 bashrc 를 같이 고친다.
  ★축약어는 bashrc 와 이 문서에만 둔다★(2026-11-30 사용자 지시) — ROS 코드(런치 · 노드의 출력 문구 · 머리말)에 축약어 이름을 넣지 않는다.
  축약어를 바꿀 때마다 ROS 파일을 고치고 다시 빌드하게 되기 때문이다. 축약어 안내가 필요하면 bashrc 안에서(echo · ehdna) 한다.
- **HUD** (`broon/hud`, 2026-11-26 — 정본은 `hud.py` 머리말) : 창 `[GPS] (주행) (조향)` + 아래 토픽 값(작은 글씨). ★white1 용 단일 GPS 판★ —
  GPS 칸은 전방 한 대의 RTK 상태(Fixed 초록 · Float 노랑 · 그 밑 빨강 · 수신기 · 노드 없음 회색) · hAcc · 위성 · 보정 경과 시간 · NTRIP.
  주행(−92 ~ 92 세로 막대) · 조향(−21 ~ 21° 반원 계기) = ★명령(/cmd_vel)은 굵은 파랑, 우노 실측(/enc_pot 뒤 둘)은 얇은 주황★.
  E-STOP 이면 명령을 0 · 0 으로(arduino 가 막고 '0 0' 을 보낸다), /cmd_vel 이 2 s 넘게 없으면 주행 막대를 흐리게(우노 시한 정지).
  구독만 하고 아무것도 내지 않는다.
  ★듀얼 판★(`-p dual:=true` — white2 런치, 2026-11-30 사용자 지정 'GPS 칸 안에 전방 · 후방') : GPS 칸을 전방 · 후방 두 띠 +
  hAcc · 위성(전방 / 후방) · 보정 경과 시간 · 간격(/gps_dual — antenna_base_m ± base_tol_m 안이면 초록, 밖이면 빨강) ·
  자세(/ego_state — 듀얼 초록 · 전방만 · 후방만 노랑) · NTRIP 으로. 창 크기는 같고 아래 토픽 줄만 두 줄 늘었다.
- 노드 구성 : `gps` · `arduino` · `driving` · `mapping` · `record` + 별 터미널의 `prompt` (white1 · white2 는 여기에 `broon/joy` · `broon/hud`).
  white1 · white2 는 gps · arduino · joy · hud · record · estop 을 `package='broon'` 으로 띄운다(gold 리포의 white1 이 nxde 의 arduino 를
  띄우는 것과 같은 구조). white2 는 gps 를 `dual:=true` 로. white 는 자기 gps · arduino · record.
- 경로추종 제어는 셋 다 **black_ws22 `driving.py` v6.7.3** (순수추종 + PID, 휠베이스 0.73 m, 기준점 = 뒷차축) 그대로다. 상태기계는 gold white1.
- `prompt` 메뉴 : 1) 매핑 2) 주행 3) 경로 목록. ★2) 주행은 GUI 파일 선택 창(tkinter)으로 CSV 를 고른다★ (white1 · white2, 2026-11-30
  사용자 지정) — 처음 열리는 폴더 = 자기 경로 폴더(`src/white1/gps_data` · `src/white2/gps_data`), 다른 폴더(서로의 지도)도 고를 수 있고
  ★전체 경로★ 를 /drive_cmd 로 driving 에 넘긴다(driving 은 폴더 밖 파일이면 알린다). 화면 · tkinter 가 없으면 예전 번호 목록.
  주행 기록은 `broon/record`(mode:=drive)가 자율주행 구간마다 `src/broon/ros2bag/route_<매핑>_<연도월일>_<시분초>.csv` 로 남긴다
  (white 는 옛 `<경로>-<시각>.csv`).
- **경로 CSV 의 뜻이 패키지마다 다르다** — white : 뒷차축 위 안테나 = 뒷차축.
  ★white1 (2026-11-19 부터) · white2 (2026-11-30 부터) : 전방 안테나가 지나간 GPS 궤적 그대로★ — driving 이 경로를 고를 때 뒷차축 궤적으로
  바꾼다(`driving.antenna_path_to_rear`, 견인 기하 — 두 패키지에 같은 함수. white2 는 거리 = antenna_base_m + rear_antenna_offset_m).
  그래서 ★white1 · white2 지도를 서로 바꿔 달릴 수 있다★(비교 시험 — 폴더는 각자, 사용자 지정). 11-11 판 white1 mapping · 11-30 전 white2 mapping
  (뒷차축 · 후방 안테나를 적은 것)이 만든 파일은 지금 driving 으로 달리면 안테나 거리만큼 한 번 더 옮겨진다 — 그런 파일은 없었다(두 gps_data 비어 있었음).

### white1 · white2 가 white 와 다른 점 (사용자 지정 2026-11-11)

- **IMU · 바퀴 속도를 쓰지 않는다.** 헤딩은 GPS 만으로(`pose.py`), 속도는 GPS 지면속도로 본다.
- **출발은 '출발 등급' 에서만** = RTK Fixed, 또는 ★RTK Float 이면서 hAcc ≤ 0.20 m★ (2026-12-02 사용자 지정 — 그 전엔 Fixed 만.
  값은 두 driving.py 상단 `START_FLOAT_MAX_HACC_M`). white2 는 둘 다 출발 등급 + 안테나 간격 정상. 아니면 출발을 거절한다.
  white1 의 헤딩 잡는 직진 구간도 출발 등급 점만 쓴다 — hAcc 가 σ 의 하한이라 Float 0.20 m 면 약 3.8 m 굴러야 확정된다.
  **주행 중에는 Float 여도 계속 간다.** Float 미만(단독 · DGNSS) · 두절이면 서서 기다렸다 그 자리에서 재개한다.
- white2 : ★헤딩 = 같은 측위 시각의 후방 → 전방 방향(매 측위)★ — 둘 다 `dual_min_quality`(기본 Float, 2026-11-30 사용자 지정 — 그 전엔 Fixed)
  이상이고 간격이 `antenna_base_m ± base_tol_m` 일 때. 첫 헤딩(출발)은 둘 다 출발 등급에서만. 한쪽이 Float 미만 · 두절 · 오고정(간격이 틀림)이면
  **믿을 수 있는 쪽 하나로** 간다 — 그쪽에서 헤딩 방향으로 안테나 간격만큼 떨어진 곳이 다른 안테나 자리다(사용자 표현 "1 m 보간").
- ★white1 (2026-11-19 부터) · white2 (2026-11-30 부터)★ 명령은 우노 규약 그대로 **펄스 · 도 정수** — `/cmd_vel`(Int32MultiArray) =
  [펄스 0 ~ 92, 조향 −21 ~ 21 (− 좌 · + 우)]. 안의 계산은 black 그대로 m/s · 도(+ 좌)이고 `send()` 에서 바꾼다.
  펄스 = m/s × `pulse_per_mps`(45 — ★11-26 기록 실측은 ≈ 36.5★, A5. 비교 시험이 끝날 때까지 둘 다 45, 사용자 결정 2026-11-30).
  속도 인자 `cruise_pulse` 75 · `min_pulse` 50 · `heading_pulse` 50 (white1 만 — 옛 6 · 4 · 4 km/h). 조향 보정은 중립(트림 0 · 게인 1.0 · 상한 21°).
  ★`max_pulse`★ (2026-12-02) = 속도 상한 — 주면 순항 · 최저 · (white1) 헤딩 직진을 모두 그 밑으로 누른다. 기본 0 = 따로 없음.
  12-02 가짜 GPS 시험(white1, max_pulse 20) : /cmd_vel 최대 20 펄스. ★20 펄스로 실제 우노가 움직이는지는 아직★.
  ★white2 의 경로추종 제어 · 튜닝값 · 조향 보정 · 조이스틱 개입 · E-STOP 은 white1 과 값까지 같다★(비교 시험 — 다른 것은 위치 · 헤딩 · 출발 방식뿐.
  white2 는 선 채로 헤딩을 잡고 0 에서 램프로 출발, white1 은 50 펄스로 곧게 굴러가며 잡는다).
- ★조이스틱(white1)★ — SWA ON 이면 broon/joy 가 `/cmd_vel` 을 내고 `/joy318`(Int32 1)을 0.1 s 마다 낸다. SWA OFF 면 스틱을 무시한다.
  driving 은 `/joy318` 을 들으면 자율주행을 멈추고 `/cmd_vel` 을 그친다 → IDLE. ON 인 동안은 출발을 거절한다.
  → 자율주행은 SWA OFF 에서만 돌고, 조이스틱이 자율을 멈추는 때는 ON 으로 바꾸는 순간뿐이다(사용자 지정 2026-11-19).

## A3. 하드웨어 · 규약

| 항목 | 값 |
|---|---|
| 차량 | 헤네스 브룬 T870 (B부 4절). 휠베이스 **0.73 m**(레거시 코드 값 — 제어가 이 값을 쓴다) |
| GPS | u-blox ZED-F9P × 2 + NGII VRS NTRIP(접속 정보 `tool/info.md`). USB 로는 둘이 똑같아 **칩 고유 ID 로만** 가른다 |
| GPS 배치 | ★**2026-11-30 부터 2번 `55408a3e9f` = 전방, 1번 `54401a3a98` = 후방**★ (사용자가 의도해 바꿨다 — 그 전 11-11 ~ 은 1번 = 전방) — `src/broon/config/gps_setting.json` 이 정본 (`ros2 run broon gps_setting` 으로 바꾼다). ⚠️ `broon/gpsdev.py` 의 `DEFAULT_SETTING`(설정 파일이 없을 때만 쓴다)은 아직 옛 배치(1번 = 전방)다 |
| 안테나 자리 | white : 뒷차축 위 / white1 : 전방(뒷차축 앞 `antenna_base_m`) / white2 : 전방 + 후방(뒷차축 위), 간격 `antenna_base_m` — white1 0.73(12-02) · ★white2 0.97(2026-12-04 지금 배치의 Fixed 실측)★ |
| 안테나 간격 | **1.0 m** (사용자 지정 2026-11-11). ⚠️ 휠베이스 0.73 m 와 다르다 — 안테나가 정확히 두 차축 위라면 같아야 한다. **실측 필요**(A5) |
| IMU | iAHRS (CP210x) — `white` 만 쓴다 |
| 아두이노 (새) | 구동 **UNO R4 Minima** = `tool/arduino_code/broon_1119.ino`(전방 · 후방 구동 + 조향), 조이스틱 **Nano(FTDI)** = `tool/joy_nano.ino` 또는 **Mega 2560** = `tool/joy_nolcd.ino` (LCD 판 `tool/joy.ino` 는 broon 과 안 맞는다 — 2026-11-19 LCD 제거). 규약 아래 절 |
| 아두이노 (지금 차) | Mega 2560, **115200 bps 로 도는 v6 계열 스케치**(2026-11-09 포트를 직접 들어 확인. 원본 소스는 어디에도 없다). `~/Arduino/arduino_backup`(Vr.1, 57600)이 아니다 |
| 조향 가변저항 | Mega **A15**. Vr.1 코드값(`legacy_white.ino`) : `analogRead − 512` 를 **−460 ~ 423** 으로 자른다 = ADC **52 ~ 935** (5 V 기준 0.25 ~ 4.57 V) ↔ **−19° ~ +19°** 직선. 0° 는 ADC 493.5 (512 가 아니다), 1° ≈ 23 카운트. 한계에 닿으면 조향 모터를 양방향 다 끈다. ★코드값일 뿐 실측 아니다★ (2026-11-12 확인) |
| 조향 (새 R4) | 모터 드라이버 **Cytron MD20A, PWM 10 · DIR 8** (steer_test_1116 · dualtest_1118 — ★broon_1119 는 2026-11-30 부터 PWM 9 · DIR 8★) (레거시 Mega 와 다른 모델). MD20A 는 DIR Low → MA 출력 High(데이터시트 표 3), 이 차는 MA 버튼 = 우 · MB = 좌 → **DIR LOW = 우**. PWM Low = 브레이크. 가변저항 **A0** : **좌 끝 ADC 954 (실측 2026-11-16)** · 우 끝 ADC 52 (Vr.1 값, 미실측) → **값이 클수록 좌** (레거시 코드는 52 쪽을 LEFT 로 불렀다 — 이름이 반대). 이를 **−21° ~ +21° (− 좌 · + 우)** 로 잇는다 — 실제 바퀴 각은 나중에 실측해 고친다 (사용자 지정 2026-11-16, `steer_test_1116.ino`). 기구 끝에서는 모터가 헛돌 뿐이라 **소프트웨어 끝 보호는 넣지 않는다** (사용자 지시). 조향 PID 실차 시험(2026-11-16) : 넘침 없음(감쇠 충분), 움직이기 시작하는 PWM ≈ 10(가운데) ~ 25(±18°), Kp 8 · Ki 10 은 I 가 다음 동작으로 넘어가 복귀가 느림 → 기본값 Kp 12 · Ki 20 · Kd 0 (모형 시뮬레이션 제안, 실차 확인 전) |
| 제어 PC | MSI Katana 노트북, Ubuntu 22.04, ROS 2 Humble |

### 아두이노 규약 (2026-11-19 — 정본은 `src/broon/broon/boards.py` 머리말)

- **판별** : 보드 종류와 상관없이 `J,` 로 시작하는 줄을 보내는 아두이노 = 조이스틱, 나머지 아두이노 = 구동(사용자 지정).
  `broon/arduino` 가 판별하고 조이스틱 포트는 `/joy_port`(래치)로 `broon/joy` 에 넘긴다(메가 · 나노는 포트를 열 때마다 리셋된다 — 두 번).
  후보 USB VID : Arduino 2341 · CH340 1A86 · arduino.org 2A03, 그리고 **FTDI 0403 은 조이스틱으로만**(`J,` 를 안 보내면 구동 후보에서도 뺀다 —
  FTDI 를 쓰는 다른 장치에 구동 명령을 쓰지 않게. 2026-11-19 나노가 FTDI 라 판별 못 하던 것을 고침).
- **PC → 구동 우노** : `"<펄스> <조향>\n"` 두 정수(소수점이 든 줄은 우노가 버린다). `broon/arduino` 는 `/cmd_vel` 을 받는 즉시 한 줄 보내고
  ★스스로 되풀이하지 않는다★ — 명령을 내는 노드가 죽으면 우노의 명령 시한(2 초, 구동 PWM 0 · 조향 유지)이 세운다.
- **구동 우노 → PC** : 50 ms 마다 `"<받은 펄스> <받은 조향> <실측 펄스> <실측 조향각>"` → `/enc_pot`(Float64MultiArray 4칸).
- **조이스틱 보드 → PC** : 4 ms 마다 `J,x1,y1,k1,x2,y2,k2,swa,swb,on`, 부팅 끝에 `J,RESET`. **PC → 조이스틱 보드 : 없다**
  (2026-11-19 broon 에서 LCD 를 빼며 `U,<펄스>,<조향>` 줄도 없앴다 — 보드에 쓰지 않으니 메가 부트로더가 막히던 문제도 사라졌다).
- 토픽 : `/cmd_vel`(Int32MultiArray [펄스, 조향] — joy · driving 이 내고 arduino 가 받는다. 길이 · 범위가 틀리면 버린다) ·
  `/enc_pot` · `/joy318`(Int32 1) · `/joy_port` · `/arduino_status`.
- 2026-11-11 의 4바이트 바이너리 규약(0xAA · km/h · + 좌)은 버렸다. white2 는 아직 그 시절 토픽(`/cmd_vel_raw`)을 낸다.
- 리모컨은 ROS 가 판정하지 않는다(2026-11-09 사용자 결정). 조이스틱은 위 `/joy318` 로만 자율주행에 끼어든다.
- **재연결** (2026-11-23, gold `nxde/arduino.py` 의 `_link_loop` · `_drop_board` 방식) : `broon/arduino` 의 worker 스레드가 처음 찾기와 재연결을 함께 맡는다.
  구동 우노는 읽기 · 쓰기 예외(USB 빠짐) 때 놓고 3 s 마다 다시 찾는다(같은 이름 · 다른 이름 모두). 끊긴 동안 온 `/cmd_vel` 은 버리고,
  다시 붙어도 옛 명령을 되보내지 않는다. E-STOP 중이면 붙자마자 `s` · `0 0`. 조이스틱은 arduino 가 3 s 마다 포트 목록만 보고
  사라지면 `/joy_port` 를 '' 로 → 새 포트를 판별해 다시 알린다. `broon/joy` 는 끊기면 OFF("0 0" 마무리) 뒤 1 s 마다 다시 연다.
  ★재연결 때 영점은 다시 잡지 않는다★ — 연 뒤 첫 데이터 줄보다 먼저 온 `J,RESET` 은 '포트 열기 리셋'으로 넘기고, 줄이 흐르는 중에 온
  `J,RESET`(리셋 버튼)만 다시 잡는다. 연 뒤 보드 줄이 오기 전에는 아무것도 내지 않는다(끊기기 전 스틱 · ON 값이 남지 않게).
  `boards.probe` 는 모든 포트가 가려지면 바로 끝낸다(조이스틱을 이미 알 때 3.5 s 를 다 기다리지 않는다 — 재연결 ~3 s).
- **휴대폰 무선 조종 — 두 모드** (2026-11-23, ★2026-12-01 두 모드로 나눔★ — 정본은 `src/broon/broon/wireless.py` · `joy.py` 머리말)
  · ★Wi-Fi 모드★(joy 인자 `hotspot` · launch `use_hotspot`, 기본 true — `w1` · `w2`) : joy 가 켜지는 즉시 핫스팟 `BRN-hl-l1QLctI38mzu`
    (WPA2-PSK CCMP, 비밀번호는 코드에 — 사용자 지정)를 만들고 끝나면 내린다. ★휴대폰만 조종 — 실물 조이스틱 포트를 열지 않고(joy 는
    `/joy_port` 를 안 듣고, arduino 는 구동 우노만 찾는다 — 판별 중 걸린 "J," 보드는 닫고 '쓰지 않는다'), 조이스틱 창도 띄우지 않는다★
    (상태는 콘솔 1 초마다 한 줄). 도중에 내려가면 다시 만든다.
  · Wi-Fi 비활성화 모드(`use_hotspot:=false` — `w1_off` · `w2_off`) : 실물 조이스틱 + 창만. 핫스팟 · UDP 없음, 지난번에 남은 핫스팟은 내린다.
  · ★핫스팟은 USB 외장 무선랜(외장 안테나)에만★ — 도우미 `src/broon/hotspot/broon-ap` 가 sysfs 경로가 USB 인 무선 장치만 고른다
    (지금 RTL8822BU `wlx1cbfce563fe2`, rtw_8822bu). ★내장 Wi-Fi(Intel AX211 `wlo1` — 이 PC 의 인터넷 · 원격 E-STOP)는 고르지 않는다★ —
    ★외장 무선랜이 없으면 핫스팟을 켜지 않고(도우미도 부르지 않고) 기다리다가, 꽂혀 잡히는 순간 그것으로 만든다★(2026-12-02 사용자 지정 —
    joy 가 1 s 마다 sysfs 만 보고, 잡히면 NetworkManager 가 그 장치를 쓸 수 있게 될 때까지 최대 15 s 기다렸다 곧바로 up. 켜진 뒤 빠지면
    곧바로 다시 기다린다. 그 전에는 30 s 마다 도우미를 불러 봤다. 가짜 도우미 · 가짜 장치로만 시험 — ★실제 꽂기 시험은 아직★).
    대역 ★2.4 GHz 6 먼저★ → 5 GHz 36 → 149, 그 랜카드가 AP 를 못 띄우는 채널(iw 의
    no IR · disabled · radar)은 건너뛴다(곧바로 켜지게). 국가 설정이 00 이라 외장 랜카드의 5 GHz 는 주변 AP 신호를 본 뒤에만 열려
    ★때에 따라 다르다★. ★2026-12-01 실측 : 5 GHz 36ch AP 는 떴지만 휴대폰(S25 Ultra)이 48 s 동안 못 붙었고, 2.4 GHz 6ch 에는 곧바로
    붙어 DHCP 10.42.0.228 을 받았다 → 2.4 GHz 를 먼저 쓴다★ (그 전 순서 5 GHz 먼저는 내장 Intel 칩 시절 것).
    NetworkManager AP · 공유 10.42.0.1/24. (2026-11-23 ~ 11-30 은 내장칩을 핫스팟 전용으로 써서 켜진 동안 Wi-Fi 인터넷이 끊겼다.
    같은 AX211 에 가상 AP 를 더 만드는 처음 설계는 managed 1 개 제한(EBUSY)으로 실패했다.)
  · root 가 필요해 도우미를 `sudo -n` 으로 부른다 — ★처음 한 번 · 도우미를 고칠 때 · 외장 랜카드를 바꿀 때
    `sudo bash ~/hl_ws/src/broon/hotspot/setup_hotspot.sh`★ (iw 설치 · /usr/local/sbin/broon-ap · sudoers 한 줄 ·
    ufw 가 켜져 있으면 외장 무선랜의 DHCP · DNS · UDP 47318 허용, 내장 무선에 넣었던 옛 규칙은 지움). 이 PC 는 ufw 가 켜져 있다.
  · 휴대폰 앱(터치 · 조이스틱 모드 — 조이스틱 모드 = 휴대폰에 조이스틱 아두이노를 OTG 로 꽂음) → `10.42.0.1:47318` UDP
    `BRN1,seq,on,pulse,steer`(25 Hz, 0.3 s 끊기면 정지) / 답 `BRN1S,seq,state,estop,되먹임 4` (state JOY 는 12-01 부터 내지 않는다).
    휴대폰 ON = SWA ON(`/joy318`), 처음 붙으면 OFF 를 한 번 받아야 ON(ARM).
  · joy 창(비활성화 모드만) : 창 크기는 처음 배치로 고정, 정보는 짧은 줄로(/cmd_vel · /joy318 · /enc_pot · 상태) — 글자 길이로 창이
    움직이지 않게 (2026-11-23 사용자 지적). 휴대폰 값 표시(보라색 패드) · 핫스팟 · 휴대폰 줄은 12-01 에 지웠다(Wi-Fi 모드는 창이 없다).

### 원격 E-STOP (2026-11-19 — 정본은 `src/broon/broon/estop.py` 머리말)

- `broon/estop` 이 domichat 서버(domiman.duckdns.org:47821, TLS 1.2 · 지문 고정 `~/.broon_estop_server_fp.json`)에 계정 `broon_hl_ws` 로
  붙어 방 `domi_fishing_broon`(비밀번호 제한방, 낚시방 비밀번호 규칙)을 만들거나 들어가 구독한다. 계정 · 비밀번호는 estop.py 상수(공개해도 된다 — 사용자).
- 방에서 `STOP` → `/estop`(Int32 래치) 1 + 방에 `STOP`, `GO` → 0 + `GO`, `STATUS` → 지금 상태를 답한다. 자기 말은 무시, 들어올 때 상태를 한 번 알린다.
  켜면 GO. ★채팅이 끊겨도 /estop 은 마지막 상태를 유지한다★(끊김 = 정지가 아니다 — 사용자가 정하지 않았다).
- `/estop` 1 이면 : arduino → 우노에 `s`(구동 · 조향 PWM 즉시 0) 뒤 `0 0`(조향 0°), 해제까지 `/cmd_vel` 을 막고 `0 0` 을 0.5 s 마다.
  driving → 자율주행 종료(DRIVE_DONE → IDLE), 1 인 동안 출발 거절. record → 세 방식 모두 `estop` 열. joy 화면에 표시.
- 웹 `domiman.duckdns.org/estop`(비밀번호 1234, 'web' 계정이 방을 전담)은 xeon 세션이 만든다 — 사양은 그 세션 C:\web 문서.

## A4. CSV 양식

- **매핑(경로) CSV** : `lat,lon,alt,dir,mod,olt,oon,oat` 8열(2026-11 양식). 정본은 궤적 사이트 쪽(xeon PC `C:\web\apps\gps\CLAUDE.md`).
  `dir` 0 전진 · 1 후진, `mod` 구역 단어(`;` 로 여럿, 마지막 줄 `return` = 순환). 숫자는 고정소수점만, 따옴표 없음, UTF-8, LF.
  **옛 17열(`latitude,longitude,…`)은 읽지 않는다**(레거시 호환 없음). 매핑 파일에는 RTK 품질을 넣지 않는다(사용자 결정).
  ★white1 mapping (2026-11-19)★ : 전방 안테나 GPS 궤적 그대로 0.25 m 마다, `dir` = `/cmd_vel` 펄스 부호(+ 0 · − 1), 헤딩을 잡지 않는다.
  이름 `map_<일련번호>.csv` — 끝낼 때 prompt 가 묻는다(그냥 Enter = `map_<연도월일>_<시분초>.csv`, 421 = `map_421.csv`, 영문 · 숫자 · `._-`).
- **고정점 검증 CSV**(`tool/gps_mapper.py` 검증 모드) : 위 8열 + `rtk`(3 Float · 4 Fixed) · `gps_sigma_m` · `t_rel`.
- **주행 기록 CSV**(`record`) : 20 Hz 스냅샷, `fix_lat` · `fix_lon` 열로 사이트가 주행 기록임을 알아본다. 열 목록은 각 `record.py` 머리말.
  ★`lat` · `lon` 열을 두지 말 것★(사이트가 매핑으로 읽는다), 문자열에 `<` 를 쓰지 말 것(서버 올리기가 거절한다) — xeon 세션 2026-11-19.
  broon/record (2026-11-19) : `vehicle`=broon 열로 사이트가 hl 차량 상수(축거 0.73 · 조향 ±21 · 펄스 그대로)를 고른다.
  명령 `cmd_pulse` · `cmd_steer_deg`(PC) / 우노가 받은 `ref_pulse` · `ref_steer_deg` / 실측 `meas_pulse` · `steer_measured_deg`.
  후방 GPS(듀얼일 때) `fix_lat2` · `fix_lon2` · `gps_quality2` · `gps_sigma_m2` … → 사이트 왼쪽 '듀얼 GPS 궤적 비교' 단추(기본 전방만).
  `ego_mode` (white1 0 헤딩 전 · 1 전방 / white2 0 없음 · 1 전방만 · 2 후방만 · 3 듀얼) · `ego_base_m`(2026-11-30 — white2 만, 같은 측위 시각
  두 안테나 간격 실측. white1 은 빈칸). 듀얼 헤딩 실력은 직선 구간의 `ego_heading_deg` 와 `gps_course_deg`(진행방위)를 견주어 본다.
- 궤적 사이트 : `https://domiman.duckdns.org/gps/` (`#csvgz=` 링크를 받는다). 옛 `cheongbaek.github.io/find_wc` 는 내려갔다.
- `driving` 은 `mod` 의 `return`(순환 주행)만 구현했다. 구역 단어는 알리기만 하고 동작은 없다. 후진(`dir` 1)은 지원하지 않는다(알리고 전진으로 따른다).

## A5. ★미검증 · 실측이 필요한 것★

2026-11-11 기준. **white1 · white2 · broon 은 실차 · 실제 수신기로 돌려 본 적이 없다** — 가상 차량 시뮬레이션과 가상 시리얼 포트로만 확인했다.

- [ ] **안테나 간격 · 자리** : `antenna_base_m` ★2026-12-02 white1 · white2 모두 기본 1.0 → 0.73(= 휠베이스, 사용자 지정)★.
      근거 — ssss2222 듀얼 기록(11-30 D1 ~ D3)의 전방 궤적에 white1 계산(현 방향 보정)을 다시 돌려 두 안테나 헤딩과 견주면 늦음이 0 이 되는
      d 가 0.72 ~ 0.76 m 였고 횡가속(0 ~ 1.3 m/s²)과 무관했다 = 미끄럼이 아니라 장착 위치. 그때 잰 두 안테나 간격은 중앙값 0.904 m 였다 →
      전방 안테나 ≈ 앞차축 위, 후방 안테나는 뒷차축보다 ~16 cm 뒤였던 것으로 본다. white2 는 ★후방 안테나를 뒷차축 위로 옮겨 간격도 0.73 이
      된다는 전제★(사용자 선택 '기본값만 0.73', `rear_antenna_offset_m` 0 그대로) — 옮기지 않으면 실제 0.90 과 0.17 차이라 ±0.2 검사를 겨우
      통과하고 뒷차축 자리가 16 cm 틀린다. 출발 때 알려 주는 실측 평균 · 줄자(전방 안테나 → 뒷차축 중심)로 확인할 것.
      ★2026-12-04 : 후방 안테나는 옮기지 않았다 — white2 를 네 번 실행해 둘 다 Fixed 간격이 0.93 ~ 1.03 m(가운데 ≈ 0.97)라 설정 0.73 ± 0.20
      을 벗어나 출발이 세 번 거절됐다(듀얼 헤딩도 못 씀). → white2 `antenna_base_m` 0.97(사용자 지정 '지금 Fixed 간격이 맞다'),
      `rear_antenna_offset_m` 0 그대로(사용자 선택 '후방 안테나 = 뒷차축' — 그래서 white2 는 전방 안테나 → 뒷차축 0.97, white1 은 0.73 으로
      기준점이 다르다). 12-02 기록의 같은 시각 · 둘 다 Fixed 간격은 0.87 ~ 0.92 m 로 오늘보다 조금 짧았다(원인 미확인)★.
- [ ] **휠베이스** 0.73 m 가 지금 차에 맞는지(레거시 코드 값). 안테나가 두 차축 바로 위라면 간격과 같아야 한다.
- [ ] **broon 개편(2026-11-19)** : arduino · joy · record · check · kill 과 white1 driving · mapping · prompt 를 가짜 시리얼 포트(가짜 메가 · 우노)와
      가상 차량(자전거 모형 + 가짜 GPS)으로만 돌려 봤다 — 판별 0.5 s, SWA OFF 무시 · ON 순간 "0 0" · 스틱 0 이면 0.5 s 뒤 조용,
      잘못된 /cmd_vel 버림, 매핑 → map_421 저장 · 같은 번호 거절, 주행 안테나 ↔ 매핑 궤적 평균 0.16 ~ 0.19 m(환산값을 ±20 % 틀려도),
      /joy318 즉시 IDLE · ON 중 출발 거절, rec_ · route_ 기록. ★실제 메가 · 우노 · GPS 로는 아직 안 돌렸다★.
      2026-11-19 실물 메가 첫 시험 : '영점 보정 중' 이 안 끝나고 LCD 가 흰 블록 — joy 가 포트를 열자마자(메가 리셋 → 부트로더)
      LCD 줄(U)을 20 Hz 로 써서 메가 2560 부트로더(stk500v2)가 스케치로 못 넘어갔다. → 메가 줄이 0.05 s 안에 왔을 때만 쓰게 고쳤다
      (tool/joy.py 도). 리셋 감지(J,RESET) 때 영점은 기다리지 않고 바로 다시 잡는다(사용자 지정). 고친 판은 실물로 다시 확인할 것.
      2026-11-19 오후 : broon 에서 LCD 를 뺐다(joy 는 보드에 아무것도 안 쓴다, 화면의 'LCD 둘째 줄' 도 뺐다). 조이스틱을 나노(FTDI)로 바꿈 →
      boards 가 FTDI 를 후보로 보지 않아 판별 실패 → FTDI 를 조이스틱 전용 후보로 넣었다. 실물 나노 + R4 로 판별(joy=ttyUSB0 · 구동=ttyACM0),
      joy 노드 단독(256 줄/s · J,RESET · 영점)까지 확인. 열고 J,RESET 까지 ~1.7 s 라 '줄이 안 온다' 경고를 2.5 s 로 늦췄다.
      ★arduino 노드와 함께 · SWA ON 발행 · 실차는 아직★.
      2026-11-23 재연결(위 '아두이노 규약') : 가짜 포트로만 확인 — 우노 뺌 감지 0.01 s, 같은 이름 2.3 s · 다른 이름 2.7 s 에 다시 붙음, 끊긴 동안 명령 버림,
      다시 붙은 우노가 처음 받은 줄 `s` · `0 0`(E-STOP 중), 조이스틱 포트 사라짐 2.8 s · 새 이름 3.3 s, joy 는 ON · 스틱 민 채 빠져도 "0 0" 만 내고
      다시 열어 영점 그대로(밀린 스틱이 13 펄스로 계산됨), 리셋 버튼은 다시 잡음. ★실물 USB 뽑기 · 꽂기는 아직★.
- [ ] **휴대폰 무선 조종 두 모드 · 외장 무선랜(2026-12-01)** : 처음엔 설치본 도우미가 옛 것이라(setup 을 다시 안 돌림) 사용자 시험에서
      핫스팟이 내장 wlo1 에 떴고 휴대폰이 못 붙었다 → 사용자 허락으로 에이전트가 setup_hotspot.sh 를 돌림(새 도우미 · ufw 를 wlx 로).
      확인한 것 : 도우미 up → wlx1cbfce563fe2 · 2.4 GHz 6ch · 1.2 s, 그동안 wlo1 은 Wi_KNUT 그대로 · 인터넷 정상.
      joy Wi-Fi 모드(실제 도우미, 격리 도메인) + PC 에서 10.42.0.1:47318 로 BRN1 → ARM → READY → ACTIVE · /cmd_vel [20, 3],
      0.3 s 끊김 → OFF, joy 끝 → 핫스팟 내려감 · wlo1 그대로. 격리 시험 : Wi-Fi 모드는 /joy_port · 시리얼 스레드 없음,
      arduino 는 구동만 찾고 J 보드 무시. ★남은 것★ — 실제 휴대폰(앱 1.4 — 조이스틱 모드도 Wi-Fi, yskim PC E:\vibe\broon\broon.apk)
      · 휴대폰에 OTG 로 꽂은 조이스틱 보드 · 우노 · 실차.
- [ ] **휴대폰 무선 조종(2026-11-23)** : 확인한 것 — setup_hotspot.sh 설치, 도우미로 손으로 켠 핫스팟(wlo1 · 5 GHz 36ch)에
      앱 v1.3(S25 Ultra)이 붙어 DHCP 10.42.0.228 · UDP "BRN1" 25.0 Hz 빠짐 0 · 최대 간격 97 ms, 그동안 유선 테더링 인터넷 정상.
      joy 와 함께 : 사용자가 직접 시험해 ★값 송수신 정상★ (2026-11-23, 구동 우노 없이). 남은 것 — 실물 조이스틱을 꽂으면 JOY 로 바뀌는지 ·
      앱을 끄면 0.3 s 안에 서는지 · joy 를 끝내면(Ctrl-C · launch 종료) 핫스팟이 내려가고 Wi-Fi 가 다시 붙는지 · 우노를 붙여 실제로 움직이는지 ·
      joy 창의 휴대폰 값 표시 · 고정 크기(같은 날 고침, 아직 안 봄). 대회장에서 PC 인터넷 · 원격 E-STOP 을 무엇으로 받는지 정할 것
      (핫스팟이 무선칩을 쓰므로 USB 테더링 · LTE · 유선). 이 PC 에서 agent 는 ROS 실행 시험을 하지 않는다(사용자 지정).
- [ ] **HUD(`broon/hud`, 2026-11-26)** : 문법 검사 · 빌드 · ROS 없이 가짜 값으로 창 모양(Fixed 주행 · 수신기 찾는 중 + E-STOP · Float + 시한 정지)만 봤다.
      실제 gps · arduino · 우노와 함께 띄워 본 적이 없다 — 값이 제때 바뀌는지, joy 창과 겹쳐 뜨는 자리, white1 `use_hotspot:=false` 로 핫스팟이 안 생기는지.
- [ ] `pulse_per_mps`(1 m/s = 45 펄스) 는 추정 — ★2026-11-30 white1 자율주행 기록 13개(11-26, route_*) 분석 : 1 m/s ≈ 36.5 펄스★
      (RTK Fixed · 실측 펄스가 0.5 s 동안 ±4 안 · |조향| < 3° 표본 1006개, 원점 통과 맞춤 0.0985 km/h/펄스 ≈ ★1 펄스 0.1 km/h · 10 펄스 1 km/h★,
      직선 맞춤 km/h = 0.103·펄스 − 0.28, 55 ~ 79 펄스 구간마다 0.097 ~ 0.100, 주행별 중앙값 35.1 ~ 37.9). 50 · 75 · 92 펄스 ≈ 4.9 · 7.4 · 9.1 km/h.
      45 라서 driving 의 m/s 계산보다 실제가 ~20 % 빠르다(목표 평균 1.29 · GPS 평균 1.55 m/s) — m/s 로 정한 상한(곡선 · 이탈 회복 · 종점 접근)이
      그만큼 빠르게 나가고, white1 은 헤딩 → 추종 넘어갈 때 램프 시작값(GPS 1.37 m/s × 45 = 62 펄스)이 직진 50 펄스보다 커서 매번 +12 ~ +20 펄스 계단이 생긴다.
      ★white1 · white2 비교 시험이 끝날 때까지 둘 다 45 그대로, 그 뒤 함께 고친다(사용자 결정 2026-11-30)★.
      조향 트림 · 게인(지금 중립) : 같은 기록에서 직선 구간 CTE I항 평균 0.00° · CTE 평균 −0.01 m — 트림이 필요하다는 근거는 없다(표본 320개뿐).
- [ ] 조향 눈금 : 가변저항 ±21° 가 실제 바퀴각인지 (driving 의 순수추종은 이 값을 바퀴각으로 본다).
- [ ] 조이스틱 개입 : SWA ON 순간 "0 0" 마무리와 driving 의 마지막 명령이 겹칠 때 차가 곧 서는지(가상에서는 경합 0개).
- [ ] **white2 11-30 판(broon 규약으로 다시 만듦)** : 문법 검사(pyflakes) · 빌드 · 런치 해석, 그리고 ROS 를 띄우지 않은 순수 계산만 했다 —
      경로 변환이 white1 과 같은지(ssss.csv 277점 일치), DualPose 규칙(첫 헤딩은 둘 다 Fixed, 이후 Float 도 듀얼, 간격 1.35 → 한쪽, dual_min_quality 4 = 옛 동작),
      rclpy Node 를 흉내 낸 가상 차량 폐루프(ssss.csv, 실제 환산 36.5 · 잡음 1.2 cm) : 늘 Fixed → 경로 거리 평균 0.15 m · 최대 0.37 m, 헤딩 오차 평균 1.3° ·
      최대 6.4°, 도착 → IDLE / 전방 Float 2 s 는 듀얼 그대로 · 후방 0.5 m 오고정 1 s 는 '전방만' 으로 넘어갔다 복귀 / 경로 선택(이름 · 전체 경로 · 폴더 밖).
      ★실제 GPS 두 대 · 우노 · 조이스틱 · 실차로는 아직★ — 선 채로 1 초 헤딩 확정, 0 에서 램프 출발(저속 몇 펄스는 우노가 못 움직인다 — 11-26 기록 4 ~ 6 펄스),
      HUD 듀얼 판 값, 기록의 fix_lat2 · ego_base_m.
- [ ] 원격 E-STOP(2026-11-19) : 가짜 domichat 서버로 방 만들기 · STOP/GO/STATUS · 되먹임 없음 · 재접속 뒤 상태 알림 · 우노 's' + '0 0' ·
      /cmd_vel 막기 · driving 종료 · 기록 열을 확인했다. ★실서버 + 웹 /estop 연동도 통과(15:04, 차 구동 없이 estop 노드만)★ — 지문 일치 →
      방 생성(방장 broon_hl_ws) → 웹 GO 39 ms · STOP 74 ms · GO 51 ms(누름 → 차의 답 → 화면), 다른 브라우저 누름도 반영, 끄면 곧바로
      '실행되지 않았습니다'. ★아두이노 · 실차와 함께는 아직★. 차의 인터넷(LTE 등)이 끊기면 원격 정지가 안 된다.
- [ ] white1 : 전방 안테나 추적(견인 기하)의 실제 헤딩 정확도, 매핑을 전진으로만 해야 하는 제약.
      ★2026-11-30 발견 — `pose.FrontTracker.feed` 의 ② 가운데 점 보정은 아무 일도 안 한다★(R1 이 지난 R → F 직선 위라 가운데 점도 같은 직선 —
      방향이 ① 과 같다). 머리말의 '남는 지연 1° 안쪽' 도 틀렸다 : 정상 선회에서 헤딩이 덜 돈 쪽으로 늦다 — 시뮬레이션(휠베이스 0.73 · d 1.0 · 잡음 없음)
      1.37 m/s 에서 조향 8 · 14 · 20° → 0.8 · 1.5 · 2.1°(뒷차축 3.7 cm), 2.5 m/s · 지도 변환(0.25 m 간격)은 20° 에서 3.9°(6.8 cm).
      고칠 방법 : 한 걸음의 현 방향 = (옛 헤딩 + 새 헤딩)/2 로 |F − R| = d 를 3번 되풀이해 푼다 → 20° 에서 0.19°(0.3 cm).
      white1 주행 헤딩 · white2 '전방만' · 두 패키지 경로 변환(`antenna_path_to_rear`)이 함께 바뀐다(white1 · white2 pose.py 는 같은 사본).
      ~~비교 시험이 끝난 뒤 고친다(사용자 결정 2026-11-30)~~ → ★2026-12-02 고쳤다(사용자 지시 — 현 방향 보정, 3번 되풀이)★. 덧붙여 서 있는 동안
      추정 뒷차축이 아주 조금씩 떠돈다(흰 잡음 1.5 cm 시뮬레이션 : 10 · 100 · 600 s 에 옆 2 · 6 · 28 mm = 헤딩 0.1 · 0.35 · 1.6°, 중앙값) —
      머리말의 '쌓이지 않는다' 를 '거의 쌓이지 않는다' 로 고쳤다. 다시 달리면 d 마다 1/e 로 준다.
      ★12-02 실측 대조★ (ssss2222 듀얼 D1 ~ D3 의 전방 궤적을 다시 돌려 두 안테나 헤딩과 견줌, DRIVE_RUN · 0.55 m/s 넘게) :
      옛 계산 · d 1.0 = 늦음 183 ms · 평균 |오차| 3.0° (급선회 3.8 ~ 4.5° 늦음) → 현 방향 보정 · d 0.73 = 늦음 −8 ms · 평균 1.07°.
      ★새 계산으로 실차 white1 주행은 아직★ — 11-26 · 11-30 white1 기록과는 헤딩 방식이 달라 그대로 견줄 수 없다.
- [ ] white2 : 듀얼 헤딩 잡음, 한쪽 Float · 오고정에서의 실제 거동, `base_tol_m`(0.2) — ★Float 도 듀얼로 쓰니(11-30) Float 때 간격 · 헤딩이 실제로 어떤지★.
      두 안테나가 차체 중심선 위에 있는지(옆으로 비켜 있으면 듀얼 헤딩에 고정 오차 — 직선에서 ego_heading_deg 와 gps_course_deg 를 견준다).
      참고 : 11-26 white1 기록에서 전방 1 대의 Float 는 주행 중 2.8 %(Float 때도 hAcc 1.5 ~ 2.4 cm).
- [ ] Float 로 계속 달릴 때의 실제 오차(시험에서는 0.6~2.7 m 였다 — B부 5.4절).
- [ ] white : 실차 주행(순환 포함), 엔코더 300틱/회전, `tool/arduino_code.ino` 는 컴파일만 했다.
- [ ] `tool/arduino_code/` 의 시험 스케치(`pulsetest_*_1112` · `analog_input` · `master_test_input`) : 컴파일 · 업로드 전부 안 했다. 카운터 클릭 EN 핀 · 3.3/5 V 점퍼, 핀 번호(모터 2 · 3 · CS · EN 은 임의 자리표시),
      interrupt 판의 `R_IOPORT_PinCfg` 풀업 재설정이 R4 코어에서 컴파일되는지.
      2026-11-17 : `pulsetest_interrupt_1112` 실측 — CHANGE 수 ÷ 2 가 오실로스코프 주파수와 평균 0.45 Hz 차(5 ~ 226 Hz). `pulse_test_1118` · `pulsetest_quad_1118` 은 컴파일만 했다
      (quad 는 PC 에서 가짜 에지로 계산만 확인 — ±90 · 60 · 180°, 재출발 · 채터링 버림, micros 넘침).
      `dualtest_1118` 도 컴파일 · PC 모의(입력 해석 · 제한 · 출력 형식)만 했다.
- [ ] `tool/joy.ino` · `tool/joy.py` (2026-11-18) : 메가 컴파일 + PC 모의(가짜 포트 · 가짜 LCD)만 했다. 실제 메가 · LCD · 우노로 함께 돌려 볼 것.
      dualtest 에는 명령 시한이 없다 — joy.py 가 죽으면 우노는 마지막 명령대로 계속 간다 (broon_1119 는 2 초 시한이 있다).
- [ ] `tool/arduino_code/broon_1119.ino` (2026-11-19) : 컴파일 + PC 모의(전방 · 후방 PWM · DIR 늘 같음, 시한 2.000 s 에 곧바로 0, 조향 유지, 버린 줄 · 's')만 했다.
      후방 모터가 실제로 전방과 같은 쪽으로 도는지(아니면 후방 모터 선을 바꾼다), 시한 정지(PWM 0 = 제동)의 실차 충격.
      ★2026-11-30 white1 자율주행 기록 13개(11-26)로 본 주행 PI(Kp 3 · Ki 30)★ : 명령 ↔ 실측 펄스 평균 오차 +0.1 ~ +0.2, 흔들림 표준편차 2 ~ 3.5 펄스,
      지연 100 ~ 150 ms(그중 ~50 ms 는 100 ms 측정창), +15 ~ 20 펄스 계단에서 ~10 % 넘침 · 0.8 s 안에 자리, 종점 ~10 → 0 펄스 0.1 ~ 0.3 s.
      → ★더 튜닝할 필요는 보이지 않는다★(넘침이 거슬리면 Ki 를 조금 낮춘다). 조향 PI 도 명령 ↔ 실측 평균 ±0.1°, 표준편차 0.7 ~ 1.5°.
- [ ] 조향 가변저항 상 · 하한(A3 의 −460 ~ 423 = ADC 52 ~ 935)이 지금 차에서 맞는지 — Vr.1 코드값이다. 끝까지 꺾어 ADC 를 실측한다.
      2026-11-16 : 좌 끝 = ADC **954** 실측(큰 값 쪽이 좌). **우 끝은 아직** — 재면 `steer_test_1116.ino` 의 `POT_RIGHT_ADC` 를 고친다.
- [ ] `ros2 run broon gps_setting` 을 실제 수신기 두 대로(칩 ID 읽기 · 끌어다 놓기).
- [ ] 안드로이드 gpsmapper 앱은 아직 옛 CSV 양식이다(사이트가 거절한다 — 이 저장소 밖).

## A6. 사용자가 정한 것 (바꾸려면 다시 묻는다)

- 2026-11-09 : white 제어 = black v6.7.3 그대로, 상태기계 · 헤딩 = gold white1, 순항 1.8 m/s, white 의 GPS 안테나는 뒷차축 위, RTK Fixed 에서만 주행.
- 2026-11-09 : 매핑 CSV 를 새 8열 양식으로(레거시 호환 없음). 매핑에는 품질 열을 넣지 않는다. 검증 파일만 `rtk` · `gps_sigma_m` · `t_rel`. `alt` = 해발고도.
  듀얼 기록 도구(`gps_mapper_dual.py`)는 옛 양식 유지. 옛 기록 파일은 변환하지 않는다.
- 2026-11-09 : 아두이노는 115200 bps 로 읽는다. 리모컨 감지를 ROS 에서 하지 않는다.
- 2026-11-11 : 잡다한 파일은 `tool/` 로. white1(단일) · white2(듀얼) · broon(하드웨어) 패키지. 1번 GPS = 전방, 2번 = 후방.
  출발은 Fixed 에서만, 주행은 Float 여도 계속. white2 는 Fixed 에서만 헤딩을 잡는다. 안테나 간격 1.0 m. 속도 km/h(최대 16) · 조향 도(최대 25).
- 2026-11-11 : 리포 `main` 브랜치 신설, 레거시 `white/` 는 그대로 둔다, 이 문서(AGENTS.md)를 정본으로.
- 2026-11-19 : **broon = 하드웨어(아두이노 · GPS · 구동 · 조이스틱 · 기록), white1 = 자율주행 알고리즘. 차를 움직이는 것은 broon 만으로.**
  `/cmd_vel` = Int32MultiArray [펄스 −92 ~ 92, 조향 −21 ~ 21] 정수(범위 밖 · 다른 꼴은 arduino 가 버린다), `/enc_pot` = 우노 출력 4값.
  보드 판별은 `J,` = 조이스틱 · 나머지 = 구동, arduino 가 하고 joy 는 넘겨받는다. 조이스틱 값이 그대로여도 주기적으로 낸다.
  SWA ON = 조이스틱 신호를 보낸다 · OFF = 무시. 자율주행 정지는 SWA 가 ON 으로 바뀌는 순간에만(`/joy318`).
  record : 수동(`ros2 run broon record` · broon.launch — `rec_<연도월일>_<시분초>.csv`, 아무 키 · Ctrl+C 로 끝) · 자율(driving 과 함께 —
  `route_<매핑>_<연도월일>_<시분초>.csv`, 수동 기록이 돌고 있어도 따로 남긴다, `/joy318` 도 적는다). GPS 없으면 GPS 칸은 빈다. 듀얼이면 두 궤적.
  driving : 펄스 0 ~ 92 만(후진 없음), 조향 −21 ~ 21(− 좌), 펄스 환산은 추정값으로 시작, 조향 보정은 중립.
  mapping : GPS 궤적만(헤딩 없음), dir = 펄스 부호, `map_<일련번호>.csv`. 런치 이름 `one.launch.py`(joy 포함). white2 는 나중에.
  궤적 사이트 : `/fix` 기준, 듀얼 기록만 '듀얼 GPS 궤적 비교' 단추(기본 꺼짐), gold(조향 ±40 · 펄스 15)와 hl(±21 · ±92) 둘 다 — xeon 세션이 고치고 배포.
- 2026-11-19 : **원격 E-STOP** — broon/estop 이 domichat 방 `domi_fishing_broon`(제한방)을 구독, `STOP` · `GO` · `STATUS` 에 답하고 `/estop`(1 발동 · 0 해제)을 낸다.
  arduino 는 PWM 0 · 조향 0, driving 은 자율주행 종료, record 는 세 방식 모두 기록. 계정 비밀번호는 코드에 넣어도 된다(별도 파일 금지).
  웹 `domiman.duckdns.org/estop`(비밀번호 1234, 상태 문구 3종 · 큰 빨강/초록 버튼, 동시 접속) — xeon 세션 담당.
- 2026-11-23 : 조이스틱 · 구동 보드가 끊기면 재연결한다(gold 방식). ★재연결 때 영점은 첫 실행 때(또는 마지막 리셋 버튼 때) 잡은 값을 그대로★.
  hl_ws 에서는 ★broon 패키지만★ 고친다 — 시험용 `tool/` 은 고치지 않는다. 안드로이드 앱(xeon PC `E:\vibe\broon`, 우노 R4 직결)은
  기본 터치 조종, 조이스틱이 붙으면 조이스틱 조종 — xeon 세션 담당.
- 2026-11-23 : **휴대폰 무선 조종** — 실물 조이스틱 > 휴대폰, joy 가 실물을 5 s 못 찾으면 핫스팟(복잡한 SSID, 이 PC 무선칩이 되는 규격 —
  휴대폰은 Galaxy S25 Ultra · Android 17). 비밀번호는 파이썬 코드에(공개 리포에 보인다 — 사용자가 알고 정함), 실물이 다시 붙어도 핫스팟 유지,
  휴대폰 ON 은 SWA ON 과 같다(/joy318). 이 PC 에서는 ★코드 수정 · 문법 검사 · 빌드까지만, 실행 시험은 하지 않는다★(시험은 사용자가).
  앱(v1.3, Wi-Fi 단추 → SSID 를 찾아 붙기)은 xeon 세션 담당.
- 2026-11-23 (같은 날 실기 뒤 바꿈) : ★핫스팟은 joy 가 켜질 때 만들고 끝날 때 내린다(조이스틱 5 s 조건 폐기), true/false 인자 · 기본 true★.
  Wi-Fi 접속과 동시가 안 되면 핫스팟 동안 Wi-Fi 접속을 끊는다(인터넷은 테더링) — 실기에서 동시가 안 돼 그렇게 했다.
- 2026-11-26 : **bashrc 축약어** sbhl · hl · hl1 · hl1_off · hl2 · hl2_off · gps · ccw1 · ccw2 · ccbr · ccb (A2 — 처음 cchl1 · cchl2 라 했다가 ccw1 · ccw2 로 정정).
  white2 런치 이름을 `one.launch.py` 로(white1 과 같게). **HUD** 는 white1 one.launch.py 가 띄운다 — white1 은 단일 GPS 라 GPS 칸 하나,
  듀얼 판은 white2 를 다시 만들 때. 주행 · 조향은 명령을 굵게, 실측을 다른 색으로 얇게, 아래에 ROS 토픽 값을 작게.
- 2026-11-30 : **white2 를 broon 규약으로 다시 만든다 — white1 과 비교 시험.** 경로추종 튜닝값은 white1 과 최대한 같게, 헤딩만
  '이전 점 ↔ 지금 점'(white1)이 아니라 ★실시간 두 GPS 의 자리★ 로(첫 헤딩 · 이후 모두).
  경로 CSV = white1 과 같은 뜻(전방 안테나 궤적) · 양식, ★폴더는 각자★. ★white1 · white2 prompt 모두 주행 때 GUI 로 CSV 를 고르고,
  처음 폴더는 자기 gps_data★. 듀얼 헤딩은 ★Float 도★(둘 다 Float 이상 · 간격 정상 — 첫 헤딩만 둘 다 Fixed).
  `pulse_per_mps` 는 ★둘 다 45 그대로★(기록 실측 ≈ 36.5 — 비교가 끝난 뒤 함께 고친다). HUD 듀얼 판은 ★GPS 칸 안에 전방 · 후방★.
- 2026-11-30 : GPS 배치를 바꾼 것(전방 = 2번 `55408a3e9f` · 후방 = 1번 `54401a3a98`)은 ★의도한 것★. broon_1119 핀 바꾼 것(전방 DIR 4 · 후방 PWM 6 ·
  조향 PWM 9)도 맞다 → 주석을 그에 맞춘다(사용자 지시로 tool/ 의 ino 주석을 고쳤다). ★에이전트의 ROS2 시험은 반드시 Wi-Fi(핫스팟) 끈 모드★(A0).
  bashrc 축약어 `ehdna` — 축약어 목록을 보여 준다. `sbhl` 은 없애고 ★`sb`★ = 지금 폴더의 `source install/setup.bash`(워크스페이스로 옮긴 뒤 실행) ·
  ★`hlsb`★ = ~/hl_ws 로 옮긴 뒤 `source install/setup.bash`. 런치 축약어 `hl1` · `hl1_off` · `hl2` · `hl2_off` →
  ★`w1` · `w1_off` · `w2` · `w2_off`★ (옛 이름은 없앴다 — 아래 11-26 기록의 이름은 그때 것).
  메뉴 축약어 ★`w1p` · `w2p`★ = `ros2 run white1 prompt` · `ros2 run white2 prompt`(별 터미널).
  정리 축약어 ★`fuck`★ = `ros2 run broon kill`.
- 2026-12-01 : **white1 · white2 의 Wi-Fi 핫스팟은 실행 즉시**, ★Wi-Fi 모드(use_hotspot true)에서는 실물 조이스틱을 잡으려 하지 않고
  조이스틱 창도 띄우지 않는다★(휴대폰만 — 창의 휴대폰 표시 코드는 지움). ★핫스팟은 반드시 USB 외장 무선랜(외장 안테나)으로만★ —
  내장 Wi-Fi 는 건드리지 않는다(시험도). ufw 허용은 외장 무선랜으로 옮기고 내장 무선의 옛 규칙은 지운다.
  휴대폰 앱 조이스틱 모드(휴대폰 + 조이스틱 아두이노 OTG)도 Wi-Fi 로 PC 를 조종하게 — 앱은 yskim PC 에서 고치고 APK 다시 빌드(그쪽 세션).
- 2026-12-02 : ★외장 무선랜이 없으면 white1 · white2 의 핫스팟을 켜지 않는다 — 기다리다가 외장 무선랜이 꽂혀 잡히는 순간 그것으로 만든다★.
  ★느린 주행 런치 인자 `max_pulse`(속도 상한 [펄스])와 bashrc `w1_slow` · `w2_slow`(= `max_pulse:=20`)★ — 상한은 bashrc 의 숫자를 고치거나
  인자를 손으로 줘서 바꾼다. ★`antenna_base_m` 을 white1 · white2 모두 휠베이스와 같게 0.73★(white2 는 기본값만 — 후방 안테나를 뒷차축 위로).
  ★white1 헤딩 버그(FrontTracker 가 선회 중 늦음 — ② 가운데 점이 아무 일도 안 함)를 지금 고친다★(11-30 '비교 시험 뒤' 결정을 바꿈 — 현 방향 보정).
  ★출발 : RTK Float 여도 hAcc 0.20 m 이내면 출발한다★(그 전 Fixed 만) — 0.20 은 driving.py 상단 변수 `START_FLOAT_MAX_HACC_M` 으로 고칠 수 있게.
  white2 도 같은 규칙(둘 다)으로 했다(비교 시험 조건을 맞추려고 — 에이전트 판단, 사용자 말은 '현재 로직은 Fixed 일 때만 출발'). 11-11 의
  'Fixed 에서만 출발 · white2 는 Fixed 에서만 헤딩 · 안테나 간격 1.0 m' 는 이것으로 바뀌었다. 커밋 안 된 핫스팟 2.4 GHz 먼저 · `tool/howtoheading.txt` 도 함께 올린다.
- 2026-12-04 : ★white2 `antenna_base_m` 0.73 → 0.97★ — 후방 안테나를 옮기지 않아 실제 간격(둘 다 Fixed 0.93 ~ 1.03 m)이 설정을 벗어나 출발을 못 했다.
  사용자 : '지금 Fixed 기준 간격이 맞다'. 값은 오늘 실측 가운데 0.97(허용 ±0.20 그대로 → 0.77 ~ 1.17), ★후방 안테나 = 뒷차축(`rear_antenna_offset_m` 0)★
  — white1 과 같은 0.73 기준점(오프셋 −0.24)을 권했으나 사용자가 이쪽을 골랐다. white1 은 0.73 그대로. `tool/howtoheading.txt` 의 white2 0.73 설명은 고치지 않았다.

## A7. 관련 저장소 · 세션

- `cheongbaek/gold` — 금색차 자율주행 스택(`white1` · `white2` · `nxde` · `record.py` 의 원형).
  - ★**2026-11-23 부터 gold_ws 의 정본 기록은 `~/gold_ws/AGENTS.md`**★ — 아래는 11-18 당시 기록이다(그 뒤 자율 상한 3 · 기본 2펄스,
    X 고속구간 제거, 매핑 CSV 양식 전환, gps_data · ros2bag 정리, 라이다 TODO 는 그쪽에). gold 리포에는 승인 없이 커밋하지 않는다.
  - **이 노트북의 `~/gold_ws`** (2026-11-18) = 그 리포의 `gold_ws/` 를 표준 워크스페이스로 옮긴 것. `src/` 에 white1 · nxde · lidar ·
    mppi_local_planner(main `10b28b7` **그대로**, git 연결 없음 · white2 · white3 · white1_0929 는 뺐다) + ouster-ros **0.13.13**(업스트림 clone).
    GPS·IMU 만 쓴다 — 카메라는 코드를 고치지 않고 `use_camera:=false` 로 끈다(사용자 지정).
    **라이다도 안 쓰기로 했다**(같은 날 사용자 지시) → 원본에서 **유일하게 고친 곳 = 주행 출발 조건의 라이다 게이트**:
    `white1/prompt.py` ③라이다 대기 제거(주행 2단 ①스위치 → ②E-STOP) · `driving.py` `require_lidar` 기본 False ·
    `one_launch.py` 가 `require_lidar` 를 안 넘김. 원본 사본은 없으니 되돌릴 땐 gold 리포 `10b28b7` 에서 가져온다.
    같은 날 추가 수정(사용자 지시) : ① **자율 출력 최대 2펄스** — driving 새 파라미터 `auto_pulse_max`(런치 인자, 기본 2)가
    `send()` 마지막(저속 보정 +2 · 킥 · X 구간 포함)을 자르고 drive/heading/y/x 펄스도 그 값으로 자른다. 런치 기본값
    drive 7→2 · heading 3→2 · y 3→2 · x 12→2 · x_launch 15→2. 조이스틱 `joy_pulse_max`(15)는 그대로(사용자 선택).
    ② **첫 출발만 RTK Fixed** — `_rtk_hold` 가 `_rtk_departed` 를 기억해 출발 뒤엔 Float 도 계속 간다. DGPS 이하·두절이면
    종전대로 0.4 s 뒤 서고 Fixed 2 s 에 재개(사용자 선택). 단위 시험 + 가짜 GPS 품질 전환 스택 시험만 했다.
    ⚠️ CSV terrain 'L' 구간은 그대로다 — 라이다 없이 닿으면 driving 이 그 자리에서 주행을 끝낸다(maincourse.csv 에 L 44 WP).
    빌드 `cd ~/gold_ws && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release` (lidar README 대로 symlink 금지).
    ⚠️ hl_ws 에도 `white1` 이 있다 — **두 워크스페이스를 한 셸에서 같이 source 하지 않는다.**
    빌드 · 가짜 GPS/IMU 연기 시험만 했다(장치 연결 안 함) → 실차 · 실센서 미검증.
- `cheongbaek/black_ws22` — T870 으로 실주행 튜닝한 `driving.py` v6.7.3 의 출처.
- `cheongbaek/find_wc` — 서버(xeon PC `C:\web`) 백업. 궤적 사이트 소스는 `apps/gps`. 노트북에서 직접 못 읽으므로 Remote Control 세션 `xeon` 에 물어본다.
  ★세션 이름이 바뀔 수 있다★ — 2026-11-19 에는 `yskim-purring-squirrel` 이 xeon PC 세션이었다. ListAgents 의 Remote Control 세션에 어느 PC 인지 물어 확인한다.
- `cheongbaek/domiman` (공개) — domichat 서버 `domiserver.py` · 클라이언트 `domichat.py` 의 백업(늦을 수 있다, 실서버는 xeon PC).
  프레임 `[길이4][종류1][JSON]`, 낚시방 `domi_fishing_<id>` · 비밀번호 `FISHING_ROOM_PW`. broon/estop · gold nxde/tts 가 이 규격을 쓴다.

---

# B부. 대회 · 코스 · 차량 조사 (2026-09~10 정리)

> 아래는 예전 `CLAUDE.md` 의 1~7절이다. **소프트웨어 · 센서 구성에 관한 '미정' 표기는 A부로 대체됐다**
> (ROS 2 Humble · 노트북 · F9P 2대 · iAHRS · 아두이노). 규정 · 코스 · 차량 제원 조사는 그대로 유효하다.
> 본문에 나오는 `gps_data/` · `gps_check_data/` · `gps_data_single/` · `info.md` · GPS 도구는 이제 `tool/` 아래에 있고,
> `white/` · `hl/white/` 는 루트의 레거시 폴더를 가리킨다(`src/white` 가 아니다).
>
> **신뢰도 표기** — 값마다 출처를 붙였다.
> - ✅ **규정 PDF** : 주최측 `HL FMA [1/5] 경기규정`(이하 *규정 PDF*)에 적힌 그대로
> - 🟡 **웹 검색 요약** : 검색 결과 요약에서만 본 값. 원문(법령 별표·제조사 스펙)을 직접 못 열었다 — **쓰기 전에 원문 대조**
> - 🔶 **gold 저장소 기록** : 사용자의 다른 저장소(`cheongbaek/gold`)의 `CLAUDE.md` 에 적힌 1/5카 값. 이 저장소에서 다시 재지 않았다
> - ⚠️ **미확인 / 미결정** : 근거가 없다. 그 값에 기대는 판단은 아직 못 한다
>
> 여기와 원문이 어긋나면 **원문이 정본이고 이 문서를 고친다.**

---

## 1. 대회 개요 ✅ 규정 PDF

| 항목 | 내용 |
|---|---|
| 대회 | HL FMA (Future Mobility Award) 2026 — **[1/5] 부문** |
| 기능점검 | **2026-09-19 (토)** |
| 본경기 | **2026-09-20 (일)** |
| 대회장 | **용인운전면허시험장 — 1종 대형 기능 코스** (별첨 1) |
| 목표 | 1종 대형 기능 코스를 **자율주행으로 완주** |
| 전체 지정시간 | **8분** |
| 만점 | **195점 만점에서 감점이 적은 팀 시상** |
| 실주행 인원 | **OP 1명만** |
| 차량 | 팀별 **등록된 차량만** 운영 가능 (1팀 다수 등록 가능, 등록 차량은 다른 팀에 못 넘김) |
| 우천 | **비 올 때 차량이 달릴 방안을 마련해야 한다** (규정 사항, 아직 대책 없음) |

> ⚠️ **날짜 확인 필요** — 규정 PDF 의 기능점검·본경기 날짜(2026-09-19/20)가 **이 문서를 쓰는
> 2026-09-29 보다 앞선다.** 대회가 이미 끝났거나, PDF 가 이전 공지이거나, 일정이 바뀌었을
> 수 있다. **사용자에게 확인하고 이 절을 고칠 것.**

### 1.1 2026 신규/변경 사항 (기술자문위원회 결정)

| # | 항목 | 내용 |
|---|---|---|
| ① | 돌발상황 급정지 **[변경]** | 어린이 더미(인형) 도입, **3초 정지 성공** 기준 |
| ② | S코스 장애물 회피 **[신설]** | T870 차체(바퀴 없음) **2대** 랜덤 배치, 좌·우 자유 회피 |
| ③ | 신호제어차량 차선유지 **[신설]** | 코스 종점부에서 ↓ / X 신호에 따라 차선 진입 |

- 위 세 미션은 **2026 대회에서 감점으로만 적용, 탈락(실격) 아님.** 향후 안착되면 탈락 사항으로 단계적 전환 예정.
- 단, **연석이나 규정 도로를 이탈하면 탈락**(지난해와 동일).

### 1.2 실격(탈락) · 주행불가 조건

| 조건 | 비고 |
|---|---|
| **출발라인 이후 참가자의 차량 터치, 입력장치(리모컨·무선키보드) 사용** | 실격. **예외 : 충돌 감정 후 수동/조종기로 옮기는 것** |
| **매 기능코스에서 1분 이상 움직임 없음** | 탈락. 예시 : 출발, 경사로 정지·출발, 신호교차로 정지 |
| 기타 주행 불가로 판단될 때 | 탈락. **평가위원 지시 엄수** |
| 연석·규정 도로 이탈 | 탈락 |
| 주행불가 DNF | 출발 후 원활하지 않거나 움직임 없음(지체 1분) → 시험관이 선언 |

### 1.3 동점 처리 순서 ✅

① 시간 → ② 미션수행(돌발·S코스·종료지점) 횟수와 점수 → ③ 대회 참가 품행(시험장 유의사항 준수)

### 1.4 기능점검(9/19) 방식

- 차량 등록 : 제출된 **센서와 차량 상태를 확인**한다.
- **굴절기능 코스와 곡선기능 코스를 모두 진행**, 각 코스 **1회 주행**.
- 기능점검 코스 외 구간은 연습 가능.

---

## 2. 채점 (경기 세부항목) ✅ 규정 PDF

| # | 항목 | 감점 기준 | 감점 |
|---|---|---|---|
| 1 | **출발** | 출발지시 후 **1분 안에** 앞바퀴가 출발확인선 미통과 (DNS) | 5 |
| 2 | **차로준수** | 바퀴 중 **어느 하나라도** 중앙선·차선·길가장자리구역선 접촉/이탈. **1회당 1점**, 출발확인선~종료확인선 | 최대 10 |
| 3 | **경사로 정지·출발** | 정지검지구역(경사로 시작 **1 m 지점 ~ 정상 1 m 전**)에서 ① **3초 이상 정지 후 출발** ② 후방으로 **50 cm 이상 밀리면** 감점 ③ 뒷바퀴가 정상부 정지구획선을 **30초 안에** 못 넘으면 감점 ④ 3초 미만 정지 후 출발하면 감점 | 5 (밀림 50 cm↑ 도 5) |
| 4 | **S코스 장애물 회피** ★신규 | T870 차체(바퀴 없음) **2대** 고정 배치, **중앙선 없이 좌·우 자유 회피**. 배치는 좌→우 / 우→좌 **매 주행 랜덤**. 접촉 **1회당** 10점 / 충돌 후 계속 주행 불가 시 접촉 10 + 이동 5 / 충돌 후 미션 포기하고 장애물 뒤로 이동 시 접촉 15 / S코스 내 길가장자리선 이탈은 차로준수와 **중복 적용**(1회당 1) | 접촉 10, 이탈 최대 10 |
| 5 | **신호교차로 (네거리)** | 통과 방법은 **좌회전 포함 1회 이상**. 정지신호에 앞범퍼가 정지선을 넘음 5 / 정지신호 이외에서 정지선 넘어 **3초 이상 정지** 5 / 교차로 내 **20초 이상 정지** 10 / **30초 안에 교차로 통과 못 함** 5 | 5~10 |
| 6 | **직각주차** | **전진 진입 → 후진으로 차고 진입 → 뒷바퀴가 확인선 접촉 → 전진으로 진입확인선 통과**. 미진입 / 길가장자리구역선 접촉·이탈 10 / 확인선 미접촉 10 / 과제 미수행 10 / **모두 해당 30**. 주차공간은 **라바콘으로 가변** | 10 (전부 30) |
| 7 | **돌발상황 급정지** ★변경 | 가속구간에서 **1회, 고정 위치 아님**. 차량이 **마킹된 기준선**을 통과하면 **어린이 더미가 좌/우(랜덤)에서 이동해 도로 중앙에 정지**. **3초 이상 완전 정지** 요구. 기준선은 **당일 테이핑**. 회피기동은 **성공으로 안 침**. 3초 후 더미를 치우거나 우회해 재개 가능 | 10 |
| 8 | **평행주차** | **후진으로 차고 진입 → 뒷바퀴가 확인선 접촉 → 전진으로 진입확인선 통과**. 미진입 / 길가장자리구역선 접촉·이탈 10 / 확인선 미접촉 10 / **뒷바퀴가 확인선을 넘거나 뒷범퍼가 경계석에 닿음 10** / 과제 미수행 10. 주차공간은 **라바콘으로 가변, 제공 차량규격의 1.5배 또는 상황에 따라 조정** | 10 |
| 9 | **신호제어차량 차선유지** ★신규 | **코스 종점부 2개 차선**. 도로교통신호차(**1톤**)가 **↓ = 진입 허용 / X = 진입 불가(반대 차선 이동)**. 신호를 못 읽어 지정 차선에 진입하지 않음, 또는 X 인데 진입 | 10 |
| 10 | **전체 지정시간 초과** | 최초 지시 ~ 뒷바퀴가 종료지점 통과. **교차로 신호대기, 정지선 1 m 이내 정지시간은 제외**. 초과 **매 1분마다** | 5 |
| 11 | 시험종료 | 뒷바퀴가 종료확인선 통과 → 시험관이 종료를 알림 | — |
| 12 | 주행불가 DNF | 시험관 선언 | — |

**신호교차로 시간 제외 조건** — 신호에 따라 **정지선 직전 1 m 안에 앞범퍼가 있으면** 그 시간은 전체 지정시간에 산입하지 않는다.
교차로 내 정지시간은 **앞범퍼가 횡단보도 시작점을 통과한 때부터 뒷바퀴가 건너편 횡단보도 종료점을 통과한 때까지**. 신호교차로 밖의 교차지점은 채점 반영 안 함.

> **각 항목 감점 최댓값을 더한 것이 195점인지는 확인하지 않았다** (항목별 상한이 PDF 에 없는 것도 있다). 195 는 규정에 적힌 만점 그대로 쓴다.

---

## 3. 대회장 규격 (용인 · 1종 대형 기능 코스)

### 3.1 코스 배치 ✅ (규정 PDF 별첨 1 안내도)

안내도(그림)에 보이는 구성 — **좌표·치수는 안내도에 없다**:

```
 [곡선코스(S자)]  ── 교차로(신호) ──  [굴절코스]        ← 위쪽
       │                 │                  │
 [방향전환코스]   횡단보도·교차로      출발(2차선) ↑
       │                                 [대기실]
 [평행주차]      종료(2차선) ↓
```

- 구성 : **출발 → 굴절 → 곡선(S자) → 방향전환 → 신호교차로(횡단보도) → 평행주차 → 종료**(순서는 안내도로 확정 못 함).
- 안내도에 **제한속도 20 표지가 3곳** 있다. **이 대회의 속도 제한인지는 규정에 없다 — 확인 필요.**
- 안내도 왼쪽 위 **적색 줄무늬** 표시는 철길건널목으로 보이나 **규정 채점 항목에는 없다.**
- ⚠️ **안내도와 2026 규정이 서로 안 맞는다** — 규정에는 **직각주차 · 경사로 정지·출발 · 돌발상황(더미) · 신호제어차량 차선유지**가 있는데,
  안내도(일반 1종 대형 코스 그림)에는 직각주차와 경사로가 **그려져 있지 않다.** 이 미션들이 어디에 어떤 순서로 놓이는지는 **주최측에 확인하거나 현장 답사로 잡는다.**
  규정 PDF 도 "운영 위치 이동 시 동일 규격의 환경(폭·마킹 기준 등) 제공" 이라고만 한다.

### 3.2 법령상 기능시험코스 규격 🟡 (도로교통법 시행규칙 별표 23)

> **원문을 직접 못 열었다** — `law.go.kr`·`safedriving.or.kr` 이 이 환경의 네트워크에서 막혀 있다.
> 아래는 **검색 결과 요약에서 확인한 값**이고, **두 검색 요약이 서로 다른 값을 준 항목은 충돌로 표시했다.**
> 굴절·곡선·방향전환·주차 코스 각각의 **정확한 폭·길이·반경은 못 얻었다.**
> **→ 할 일 : 별표 23 원문(개정 2021-12-31 이후 최신)을 사용자가 붙여 주거나, 현장에서 줄자로 잰다.**

| 항목 | 값 | 신뢰도 |
|---|---|---|
| 도로 전체 폭 | **7 m 이상** | 🟡 (두 요약 일치) |
| 차로 | **3 ~ 3.5 m 너비 2개 차로** | 🟡 (요약 하나는 "3 m 너비 2개 이상"이라 함 — 표현 충돌) |
| 중앙선 | 너비 **10 ~ 15 cm** | 🟡 |
| 길가장자리선 | 중앙선에서 **3 m** 지점, 너비 10 ~ 15 cm | 🟡 |
| 연석 | 길가장자리선에서 **25 cm 이상** 떨어져, 높이 **10 cm 이상** · 너비 **10 cm 이상** | 🟡 |
| 분리 설치 코스(굴절·곡선·방향전환·대형견인차) | 폭 **3 m 이상**, 길이 **15 m 이상** | 🟡 |
| 굴절코스 | 폭 **4.7 m**, 모퉁이 사이 길이 **15.0 m** | 🟡 **한 요약에서만**, 어느 개정본인지 불명 |
| 코스 총 연장 | **300 m 이상** 또는 **700 m 이상** | ⚠️ **두 요약이 충돌** — 확인 전 쓰지 말 것 |
| 구성 코스 | 출발, 굴절, 곡선, 방향전환, 평행주차, (기어변속), 교차로(신호), 횡단보도, 철길건널목, 경사로, 종료 | 🟡 |

원문 위치(직접 열어 확인할 것):
- [도로교통법 시행규칙 별표 23 (2021.12.31 개정)](https://law.go.kr/flDownload.do?gubun=&flSeq=164317543&bylClsCd=110201)
- [별표 23 (2016.9.21 개정)](https://www.law.go.kr/LSW/flDownload.do?gubun=&flSeq=129662551&bylClsCd=110201)
- [별표 24 기능시험 채점기준 (2026.2.24 개정)](https://www.law.go.kr/LSW/flDownload.do?flSeq=164334883&bylClsCd=110201)
- [도로교통공단 1종 대형 기능시험 안내](https://www.safedriving.or.kr/guide/rerGuide04_1View.do?menuCode=MN-PO-1114)

### 3.3 이 규격이 차에 주는 의미 (계산)

- 차로 3.0 m − T870 폭 0.775 m(🟡) → 차를 가운데 두면 **양쪽 여유 1.11 m**. 차로준수 기준이 **바퀴 하나라도 선 접촉**이라 여유는 크지만, **GPS 오차가 그 안에 들어와야** 한다 (RTK 아닌 단독 GPS 는 수 m 라 **불가능** — 4절).
- 평행주차 공간은 **차량규격의 1.5배** 라고 했다. T870 전장 1.40 m(🟡) 기준 **길이 ≈ 2.1 m**. 폭에도 적용되는지는 규정에 없다 → **주최측 확인.**
- **1/5 부문인데 코스는 법령 치수(차로 3 m)** 로 보인다. 차량이 코스에 비해 작다는 뜻이다. 대회에서 코스를 **축소 설치**하는지(안내도 그림만으로는 알 수 없다) **확인이 필요하다.**

---

## 4. 차량 — 헤네스 브룬 T870 / T870 스포츠 (Hennes BROON)

사용자 지정 차량 : **T870 / T8 sport BROON**. 시판 명칭은 **「헤네스 브룬 T870 스포츠(탱크)」** 로 보인다.
원래 **어린이용 전동차(ride-on)** 이고 이 대회 부문이 **1/5** 이다.

### 4.1 제원

| 항목 | 값 | 신뢰도 |
|---|---|---|
| 크기 (길이×폭×높이) | **140 × 77.5 × 53.1 cm** | 🟡 검색 요약 (판매 페이지) — **줄자로 재서 확정** |
| **휠베이스** | **0.73 m** | 🔶 `gold/gold_ws/src/white` 레거시 코드 여러 곳(`driving.py:146`, `gps_imu.py:283`, `route_remodeler.py:463`)에 **L=0.73 으로 일관**. 이 값으로 순수추종을 돌린 실주행 이력이 있다 |
| 윤거 | ⚠️ **미확인** | `white` 코드에는 **윤거가 없다**(순수추종이라 불필요). 앞서 적은 0.65 m 는 `gold` 문서가 "1/5카 잔재"라 부른 값일 뿐 **근거를 못 찾았다** → 줄자로 잴 것 |
| **조향 한계각** | **±21°** | 🔶 `white/motor.py:39 MAX_STEER_DEG=21.0`. 코드 상한값이고 **기구 실측인지 불명** (`driving.py:480` 주석은 20° 로 적어 21/20 혼재) |
| **최소회전반경** | **≈ 1.90 m** (= 0.73 / tan 21°) | 🔶 `route_remodeler.py:463 vehicle_min_radius_m=1.90` — 계산값. 20° 로 보면 2.01 m |
| 바퀴 둘레 | **0.8482 m** (지름 ≈ 0.270 m) | 🔶 `motor.py:34 WHEEL_CIRC` |
| 엔코더 | **300틱/회전**, 아두이노 PID 주기 **10 ms** → **1틱 = 0.283 m/s** | 🔶 `motor.py:35-36`, `driving.py:443` |
| 구동 | **Dual 24V DC 240W**, 탑승 35 kg | 🔶 `driving.py:492` 주석의 「헤네스 브룬 T870」 제원 (판매 페이지 요약과 일치) |
| 배터리 | 리튬 완충 **29.4 V** 를 쓴 이력 (모터 정격 24 V → **PWM 205 로 보호**: 29.4 × 0.804 = 23.6 V) | 🔶 `driving.py:490` — 판매 기본품은 24 V 7 Ah 납축전지(🟡)라 **우리 차 배터리가 어느 쪽인지 확인** |
| 최고속도 | 제원 **8 km/h (2.22 m/s)** | 🔶 `driving.py:286,492` |
| **실측 달성속도** | 평지 풀스로틀 **1.79 m/s (6.4 km/h)**, 오르막 **1.44 m/s (5.2 km/h)**. 달성률 59%. 엔코더 절삭 버그 수정 후 평지 ≈ 2.11 m/s 추정(GPS 역산, **미확정**) | 🔶 `driving.py:487-497` (2026-07-29 실주행 분석). **속도를 제어에 명령하면 PID 가 포화해 지형이 속도를 정한다** |
| GPS 안테나 위치 | 앞차축 **0.135 m 앞** = 뒷차축 기준 **0.865 m 전방** | 🔶 `gps_imu.py:283` — 우리 차에 GPS 를 어디에 다는지는 새로 정할 것 |
| 조향 부호(레거시) | `angular.z` **+ = 좌** (조향각 deg) | 🔶 `mapping.py:123` — `gold` 금색차는 반대(− 좌). **코드를 가져올 때 부호 주의** |
| 아두이노 프로토콜(레거시) | 시리얼 115200, `C,vel_tick,steer_deg\n` / `S,0\|1\n` / 수신 `E,d_val` | 🔶 `motor.py` — 보드가 T870 개조 보드와 같은지는 미확인 |
| 적재 하중 | 35 kg | 🔶🟡 |
| 전고 (센서 마운트 높이 결정용) | 53.1 cm | 🟡 |
| 카메라 | USB 카메라 **1920×1080**, 렌즈 왜곡 큼(k1 ≈ −0.27, 어안 보정 사용). 초점거리 fx ≈ 956~1000 px | 🔶 `white/calibration/usb_cam_calibration.yaml`, `perception.py:433`. **어떤 카메라·장착 높이·각도였는지는 기록 없음** |

- **1/5 부문 차량 규격은 주최측이 정한 것이 있을 수 있다.** 규정 PDF 에는 **차량 크기·중량·속도 제한이 없다**(등록 시 센서·차량 상태를 확인한다는 말뿐). **주최측 문의 필요.**
- **출처 요약** — 위 🔶 값은 전부 `cheongbaek/gold` 의 `gold_ws/src/white/white/` (T870 시절 레거시 코드)에서 찾았다. 2026-07-29 이전의 T870 실주행 기록이고, 그 뒤 금색차로 옮겨 가며 주석에 「white 차량 = 헤네스 브룬 T870」 으로 남았다. **`T870 스포츠` 모델이 그때 그 차와 같은 개체인지는 미확인**이다.
- **휠베이스 대비 코스** — 최소회전반경 1.9 m 는 굴절·곡선(S자) 코스(폭 3 m 이상)에서 **회전 여유가 충분한지** 3.2절 원문 치수가 확보된 뒤 검증할 것. 후진 주차는 조향 한계각이 ±21° 로 작아 **주차 궤적이 길어진다**.
- ⚠️ **T870 은 어린이용 전동차라 속도가 7~8 km/h 로 낮다.** 코스가 8분 안이므로 **속도 자체보다 정지·재출발 성능**(경사로 정지·출발 시 50 cm 밀림 금지, 3초 정지)이 더 문제다.
- **T870 차체(바퀴 없음)** 를 **S코스 장애물로 주최측이 쓴다** — 우리 차와 같은 차체가 장애물이다 (카메라 인식 대상이 될 수 있다).

### 4.2 이 차에 관해 gold 저장소에서 가져올 수 있는 지식

`gold` 저장소는 **더 큰 차(금색차, 휠베이스 1.25 m)** 의 자율주행 스택이고, 코드에는 T870 시절(1/5카)의 상수가 일부 남아 있다.
**같은 사용자의 코드라 재사용 후보**이나 **이 저장소에서 아직 아무것도 가져오지 않았다.** 참고할 것:

- 순수추종 + 가변 LFD 조향, GPS 헤딩 초기화(곧게 굴려 변위로 초기화), IMU 중력축 투영
- GPS 품질 판정 : `nmea_navsat_driver` 의 status 로는 **Fixed / Float 이 안 갈린다** → 공분산 σ 로 판정
- 아두이노 2보드(구동 PID / 조향+제동) 시리얼 브리지 구조
- **`gold_ws/src/white/` 는 T870 으로 실제 달렸던 스택**이다 — `perception.py`(카메라: 슬라이딩 윈도 차선 인식 + YOLO 신호등), `gps_imu.py`(GPS+IMU 융합, 안테나→뒷차축 투영), `driving.py`(순수추종), `route_remodeler.py`(경로를 차량 최소반경에 맞게 재가공), `motor.py`(T870 아두이노 브리지). 이 대회의 **차선유지·신호등** 미션과 겹치므로 **가장 먼저 읽어 볼 후보**다. 이 폴더는 이제 **`hl/white/`** 에 복사돼 있다. 단 ultralytics(YOLO)·cv2 의존이고, **금색차 이식 흔적이 섞여 있다** — `kasa_units.py` 는 금색차 값(휠베이스 1.25 m, 윤거 1.10 m, 조향 ±40°, 펄스 환산)이고 `driving.py` 도 금색차 상수를 쓴다. **T870 값(휠베이스 0.73 m, ±21°, 300틱/회전)은 주석과 `motor.py`·`gps_imu.py`·`route_remodeler.py` 에 남아 있다.** 그대로 돌리지 말고 `kasa_units.py` 를 T870 값으로 되돌리는 것부터 해야 한다.
> ⚠️ 앞서 "T870 시절 원본은 git 이력으로 본다"고 적은 것은 **틀렸다** — `gold` 에서 `white/` 는 커밋이 1개(`95915e2`)뿐이라 이력에 T870 원본이 없다.

> 단 gold 는 **주행 목표가 "경로 CSV 추종"** 이라 이 대회의 **기능코스 미션(정지·후진 주차·신호·더미)** 과 성격이 다르다.
> **후진이 필요하다** (직각·평행주차) — gold 는 **후진이 없다**(A보드가 음수를 받지 않는다). **T870 은 후진이 되는지, 자율에서 후진 명령이 되는지 확인 필요.**

---

## 5. 센서 · 제어 구성

### 5.1 센서 (사용자 지정)

| 센서 | 사용 | 비고 |
|---|---|---|
| **GPS** | ✅ 사용 | **u-blox ZED-F9P 2대 + 국토지리정보원 VRS RTK 로 시험 중** (5.4절, `info.md`). 차량 장착 위치 · 1대/2대 운용 **미정** ⚠️ |
| **IMU** | ✅ 사용 | 기종 **미정** ⚠️ |
| **카메라** | ✅ 사용, **1개 이상 가능** | 대수·위치·해상도 **미정** ⚠️ |
| 라이다 | **쓰지 않는 것으로 정리** | 사용자 지정 목록에 없다 |

- 규정 PDF : **기능점검 때 제출된 센서와 차량 상태를 확인**한다. **센서 목록 제출 형식·마감은 PDF 에 없다** → 확인.
- ⚠️ **일반 GPS 로는 차선(폭 3 m, 여유 1.11 m)을 지킬 수 없다.** 차로 이탈 판정이 바퀴 하나만 닿아도 나므로,
  **RTK(오차 cm급)를 쓰지 않으면 GPS 로 차선 유지는 불가능하고 카메라 차선 인식에 의존한다.** RTK 사용 가능 여부(기지국, 시험장의 위성 가시성)는 **미확인.**
- **후진 주차**(직각·평행)는 GPS/IMU 로 **코스 좌표를 미리 재서 따라가는 방식**과 **카메라로 확인선·경계석을 보는 방식** 둘 다 후보다. 라바콘 위치가 **당일 가변**이라 카메라 인식이 필요할 가능성이 높다.

### 5.2 미션별로 센서가 필요한 것

| 미션 | 필요한 인지 |
|---|---|
| 차로준수 · S코스 | 차선(중앙선·길가장자리선) 인식, 좌/우 자유 회피 (장애물 = T870 차체 2대) |
| 신호교차로 | **신호등 인식**(카메라) + **정지선 위치** — 정지선 1 m 이내 정지 시 시간 제외 |
| 돌발상황 급정지 | 마킹된 **기준선**(당일 테이핑) 통과 감지 → **더미 인식** → **3초 완전 정지** |
| 신호제어차량 차선유지 | **1톤 트럭이 든 ↓ / X 표시 인식**(카메라) → 차선 선택 |
| 경사로 | 정지검지구역 판정(경사로 시작 +1 m ~ 정상 −1 m), **3초 정지**, 밀림 50 cm 미만 |
| 직각·평행주차 | 라바콘 경계, 확인선 접촉(뒷바퀴), 경계석 접촉 회피 |

### 5.3 소프트웨어 · 제어 PC — ⚠️ 미결정

| 결정 사항 | 상태 |
|---|---|
| 제어 PC (Jetson / 노트북 / SBC …) | **미정** |
| 미들웨어 (ROS 2 등) | **미정** — gold 는 ROS 2 |
| 카메라 인식 방식 | **미정** |
| 저수준 제어 (구동·조향·제동 보드) | **미정** — T870 의 기존 컨트롤러를 개조할지, 새 보드를 얹을지 |
| 차량 자율 제어 입력 방식 | **미정** — 규정상 **출발 뒤 리모컨·무선 키보드 사용은 실격**, 출발 전까지는 확인 필요 |

정하는 순서 제안 : ① 차량 기구 조사(구동·조향·제동을 전기 신호로 넣을 수 있는가) → ② 센서 확정(RTK 여부) → ③ 제어 PC → ④ SW 스택.

### 5.4 GPS 시험에서 확인한 것 — 자체 측정 (2026-10-12~13, 충주 대소원면)

`gps_data_single/` · `gps_check_data/` · `gps_data/` 기록과 그때의 수신기 · RTCM 직접 해독으로 잰 값이다. **한 장소 · 이틀 기록**이라 대회장 조건으로 일반화하지 말 것.

| 항목 | 값 |
|---|---|
| 수신기 | ZED-F9P × 2 — 1번 HPG 1.32, 2번 HPG 1.13 (**펌웨어가 다르다**). USB 로는 똑같아 보여 **칩 고유 ID 로만 구분**된다 |
| 보정 | NGII VRS(`VRS-RTCM34`) — VRS 는 수신기 자리에 생기고, **실제 기준국은 NGII 위성기준점 GSAN(괴산), 18.5 km**. 보정 위성은 **GPS · Galileo · QZSS 뿐**(GLONASS · BeiDou 없음). ID 하나로 받은 보정을 두 수신기에 함께 넣어도 둘 다 정상 사용 |
| Fixed 정지 정밀도 | 수평 흔들림 σ 1~3 cm. 좌표 해상도가 1e-7°(북 1.1 cm · 동 0.9 cm)라 그 아래는 못 본다 |
| Fixed 까지 시간 | **2~8분**으로 크게 흩어진다. **자리(주변 반사 · 가림)에 가장 크게 좌우** — 같은 두 수신기를 맞바꿔도 나쁜 자리에서는 둘 다 못 잡았다 |
| ⚠️ 오고정 | 1번이 **10분 동안 수평 1.3 m · 높이 2 m 틀린 Fixed** 를 냈다(수신기는 ±1.4 cm 라 보고). 두 안테나 실측 간격(110 cm) · 같은 높이와 비교해서야 드러났다 → **Fixed 라도 믿지 말고 검사할 것** |
| Float 일 때 | 실제 오차 0.6~2.7 m 인데 수신기 보고 정확도는 1.4~8 cm — **Float 의 hAcc 는 믿을 수 없다** |
| 주행 (98 km, `find_wc` 리포 `gps_data/route_20261008_153808.csv`) | Fixed 92.7 %. 터널로 보이는 3곳에서 끊긴 뒤 Fixed 복구까지 5.7~12.4 초 |

---

## 6. 해야 할 것 (우선순위 순)

1. **일정 확인** — 규정 PDF 날짜(9/19~9/20)가 이미 지났다 (1절). 다음 일정 또는 다른 공지가 있는지.
2. **별표 23 원문 확보** — 굴절·곡선·방향전환·주차 코스의 폭·길이·반경. 확보 못 하면 3.2절 값은 **쓰지 않는다.**
3. **주최측 문의** — 차량 규격 제한, 코스 축소 여부, 직각주차·경사로·돌발상황 위치와 순서, 제한속도 20, 센서 제출 서식, 우천 시 운영.
4. **차량 실측** — 전장·전폭·전고·휠베이스·윤거·최소회전반경·최고속도·후진 가능 여부. (4.1절 🟡 값 확정)
5. **센서 선정** — GPS(RTK 여부), IMU, 카메라 대수. 3.3절 계산상 **RTK 없이는 차선 유지가 어렵다.**
6. **제어 PC · SW 스택 선정** (5.3절).
7. **우천 대책** — 규정 요구사항. 카메라·전자부품 방수, 젖은 노면 제동.
8. **대회장 재현** — 규격이 정리되면 시험 코스(차로 3 m, 라바콘 주차구획, 경사로)를 연습장에 구성하는 방안.

---

## 7. 참고 링크

- 규정 : `HL FMA [1/5] 경기규정` (주최측 PDF, 5쪽. 별첨 1 = 용인운전면허시험장 코스 안내도)
- 법령 : [도로교통법 시행규칙 별표 23 · 24](https://www.law.go.kr/LSW/flDownload.do?flSeq=164334883&bylClsCd=110201) (기능시험 코스·채점)
- 도로교통공단 : [1종 대형 기능시험 안내](https://www.safedriving.or.kr/guide/rerGuide04_1View.do?menuCode=MN-PO-1114), [1종 대형 장내기능시험 동영상](https://www.koroad.or.kr/main/board/26/240/board_view.do)
- 차량 판매 페이지(제원 확인용) : [알씨카프로 T870-S](https://rccarpro.cafe24.com/shop5/product/t870-s-%ED%97%A4%EB%84%A4%EC%8A%A4-%EB%B8%8C%EB%A3%AC-t870-%ED%83%B1%ED%81%AC-%EC%8A%A4%ED%8F%AC%EC%B8%A0-%EC%9C%A0%EC%95%84%EC%9A%A9-%EC%A0%84%EB%8F%99%EC%B0%A8-%EC%95%84%EA%B8%B0%EC%9E%90%EB%8F%99%EC%B0%A8/12094/), [다나와 T870 스포츠 탱크](https://prod.danawa.com/info/?pcode=21681665)
- 관련 저장소 : `cheongbaek/gold` (금색차 자율주행 스택, ROS 2)
