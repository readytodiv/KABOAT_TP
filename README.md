# KABOAT 종합임무 자율운항 — 해양누리공원 월드

3·15 해양누리공원 월드(Gazebo)에서 WAM-V 가 출발선부터 종료 게이트까지 **일곱 구간을 한 번에, 사람 손 없이** 돈다.

저장소 https://github.com/readytodiv/KABOAT_TP · 발표 자료 [`presentation/KABOAT_최종발표.pptx`](presentation/KABOAT_최종발표.pptx) · 연속 완주 영상 [`video/KABOAT_mission_run3.mp4`](video/KABOAT_mission_run3.mp4)

| 누가 무엇을 | 어디서 |
|---|---|
| 미션 판단 — **Stateflow 차트 하나** (상태 12 개) | Simulink `Mission/MissionFSM` |
| 유도 · 제어 · 추력배분 (추진기 3 개) | Simulink `Guidance` · `Control` · `Allocation` |
| 인지 — 도크 표식(색 + 모양) → 베이 번호 | ROS 2 파이썬 `perception/kb_dock_select.py` (제어 없음) |
| GCS — 위성지도 · Stateflow 상태 · 실시간 플롯 넷 | MATLAB `kb_gcs.m` |

| 고정값 | 값 |
|---|---|
| `ROS_DOMAIN_ID` | **7** |
| `GZ_PARTITION` | **hy1** |
| MATLAB | R2026a — Simulink · Stateflow · ROS Toolbox · Mapping Toolbox |
| WSL | Ubuntu 22.04 · ROS 2 Humble · Gazebo (VRX) — 과목 저장소 `~/Capstone-Design` 이 받아져 있을 것 |

## 결과 — 가제보 5 회 연속 시행

| 회차 | 1 | 2 | 3 | 4 | 5 | 5 회 |
|---|---|---|---|---|---|---|
| 12 상태 완주 | 성공 | 성공 | 성공 | 성공 | 성공 | **5 / 5** |
| 종료 게이트 통과 [s] | 476.8 | 464.6 | 464.2 | 471.7 | 472.5 | **469.9 ± 5.4 (7 분 50 초)** |
| 접촉 (계산 · 가제보 센서) | 0 · 0 | 0 · 0 | 0 · 0 | 0 · 0 | 0 · 0 | **0** |
| 장애물 최소 여유 [m] | 0.57 | 0.48 | 0.47 | 0.56 | 0.56 | 가장 작은 값 0.47 |
| 동기 점검 k (과목 정의 ≤ 1.08) | 1.005 | 1.045 | 1.018 | 1.016 | 1.008 | 모두 통과 |

- 다섯 번 모두 — 게이트 8/8 (항로 6 쌍 · 장애물 진입 · 종료) · WP1 · WP2 정지 · 지정 표식 베이(2) 선택과 옆걸음 진입 · 빨강/초록 시계 · 노랑 반시계 1 회전 이상 · 경계 이탈 없음
- 실시간 플롯 정상상태 RMS (5 회 평균, 출발 ~ 종료 게이트) — 전진속도 0.142 m/s (≤ 0.2) · 옆걸음 횡속도 0.085 m/s (≤ 0.15) · 위치유지 0.49 m (≤ 1.0) 는 5 회 모두 기준 안.
  **선수각 5.16 ± 0.35° 로 기준 5° 를 조금 넘음** (5 회 중 1 회만 안) — 오차의 60 % 가 부표 선회, 28 % 가 장애물 회피 구간 → [`docs/report.md`](docs/report.md) 실패 분석
- **7 분 30 초 안에는 못 들어옴** (평균 7 분 50 초, 15 분 안). 기록으로 재 보니 모델 시각이 가제보보다 6 ~ 10 % 빨리 흘렀다 — 가제보 시각으로는 432 ± 2 s 지만, 공식 기록은 과목 정의대로 모델 시각 → [`docs/report.md`](docs/report.md) 2 절
- 회차별 표 · 버린 시행 둘 → [`runs/README.md`](runs/README.md) — `kb_tally` 가 주행 기록에서 만든다
- **새 폴더 재현 시험** (12/13) — 저장소에 올릴 파일만 새 폴더에 복사해 `run_all.sh` → `setup` → `KABOAT_vrx` 실행: 7 구간 완주 · 게이트 8/8 · 접촉 0 · AutoStop 정상. 종료 526.0 s · 선수각 RMS 6.58° 로 5 회보다 나빴다 — 그때는 모델 시각이 가제보보다 더 빨리 흘렀다 (시간 비율 0.79) → [`runs/repro/`](runs/repro/), 보고서 4-1 절
- 연속 완주 영상 → [`video/KABOAT_mission_run3.mp4`](video/KABOAT_mission_run3.mp4) — 3 회차를 출발부터 끝까지 끊지 않고. **약 8.5 배속** (20 fps · 영상 1 초 ≈ 주행 8.5 초, 영상 속 GCS 의 t 로 잼). 왼쪽 가제보, 오른쪽 GCS (경과 시간 · Stateflow 상태 · 실시간 플롯 넷)

| 3 회차 항적 (색 = Stateflow 상태) | GCS — 옆걸음 도킹 중 (t = 112 s) |
|---|---|
| ![3 회차 항적](img/track_vrx.png) | ![GCS 화면](img/gcs_vrx_dock.png) |

---

## 1. 실행 — ROS 2 쪽 (WSL 터미널)

```bash
cd /mnt/c/Users/<윈도우 사용자>/Documents     # 윈도우 MATLAB 도 같은 폴더를 연다 — 윈도우 쪽 폴더에 받을 것
git clone https://github.com/readytodiv/KABOAT_TP.git KABOAT_TP && cd KABOAT_TP   # 비공개 저장소 — 초대받은 계정으로 받는다
bash run_all.sh                     # 월드 · 배 · 인지 노드를 한 번에. 지정 표식 기본값 = 초록 원형
```

`run_all.sh` 가 하는 일

1. 남은 가제보가 있으면 끈다 (둘이 뜨면 토픽이 섞인다)
2. 과목 저장소의 `TP_haeyang/run_haeyang.sh lite` 로 해양누리 월드와 배를 띄운다 — 배 URDF 는 PC 마다 경로가 박히므로 과목 스크립트가 만들게 둔다
3. 라이다 토픽이 나올 때까지 기다린 뒤 배를 풀어 준다 (`/vrx/release`)
4. 인지 노드 `perception/kb_dock_select.py` 를 띄우고 `/kb/dock_bay` 가 나오는지 확인한다

| 바꿀 때 | 명령 |
|---|---|
| 지정 표식이 다를 때 | `bash run_all.sh 빨강 삼각형` (영어도 됨 — `red triangle`) |
| 과목 저장소가 다른 곳에 있을 때 | `COURSE_DIR=<60-텀프로젝트 폴더> bash run_all.sh` |
| PC 가 느려 동기 점검 k 가 1.08 을 넘을 때 | `GZ_RTF=0.45 bash run_all.sh` — 가제보를 실시간의 0.45 배로 늦춘다 (5 회 집계는 이 값으로 돌림) |
| 녹화용 (패널 없는 창) | `GZ_MODE=shot bash run_all.sh` |

끝낼 때 — **반드시** (남은 `gz sim` 이 메모리를 다 먹는다)

```bash
bash stop.sh                        # 인지 노드 · 가제보 · 브리지 · gz sim 까지 끈다
```

인지 노드만 따로 띄우는 법과 토픽 표는 [`perception/README.md`](perception/README.md).

## 2. 실행 — Simulink 쪽 (윈도우 MATLAB)

```matlab
cd C:\Users\<윈도우 사용자>\Documents\KABOAT_TP
setup                       % 경로 · 파라미터를 올린다
open_system('KABOAT_vrx')   % → Run
```

- Run 을 누르면 `InitFcn`(`kaboat_init.m`) 이
  ① Domain ID 7 · 토픽을 확인하고, ② 가제보 RTF 를 10 초 재서 페이싱을 맞추고, ③ GCS 창을 띄운다
- Simulink ROS 프로필의 Domain ID 가 7 이 아니면 멈추고 고칠 곳을 알려 준다 (시뮬레이션 탭 → ROS 네트워크)
- 종료 게이트를 지나 `Finish` 에 들고 5 초(`stop_hold`) 뒤 **`AutoStop` 이 스스로 멈춘다** — 모델 시각 약 8 분, 가제보를 0.45 배로 돌리면 벽시계로 약 20 분
- 끝나면 `StopFcn`(`kaboat_stop.m`) 이 추력을 0 으로 돌리고 **주행 요약**을 찍는다 — 구간 시각 · 게이트 · 위치유지 · 옆걸음 · 선회 바퀴 · 접촉 여유 · 실시간 플롯 RMS · 동기 점검 k
- 그 주행을 집계에 넣으려면 `kb_save_run(6)` → `runs/run6/` 에 남기고, `kb_tally` → `runs/README.md` 다시 쓰기
- 모델 파일이 깨졌거나 다시 만들고 싶으면 `build_kaboat` (둘 다) · `build_kaboat vrx` · `build_kaboat offline`

### 가제보 없이 시험 (오프라인)

```matlab
test_offline                % KABOAT_offline.slx — 같은 차트·유도·제어 + 3 자유도 운동방정식. 1 분쯤
kb_plot(KB_last)            % 항적 그림
```

## 3. 구조

```
                  ┌──────────── Simulink (KABOAT_vrx.slx) ─────────────────────────────────────┐
 /kb/dock_bay ──▶ │ Mission ─mode·sub·bay─▶ Guidance ─ψref·uref·xref·yref─▶ Control ─X·Y·N─▶ Allocation ─FL·FR·FB─▶ Thrusters ──▶ /wamv/thrusters/{left,right,bow}/thrust
 (파이썬 인지)     │ (Stateflow)  ◀─ 판정량 ─┘          ▲                                                                  │
                  │                          Navigation ◀── /wamv/sensors/gps/gps/fix · ground_truth_odometry              │
                  │ GCS (kb_gcs) · Logging (log_kb)                                                                  │
                  └──────────────────────────────────────────────────────────────────────────────────────────────────┘
```

| 블록 | 하는 일 | 주요 신호 |
|---|---|---|
| **Mission** | `MissionFSM` 차트 하나. GateFollow → HoldWP1 → DockApproach → DockAlign → DockCrab → DockExit → SearchRed → SearchGreen → SearchYellow → HoldWP2 → Avoid → Finish. HoldWP1 에서 인지가 본 베이 번호를 받아 **도킹 베이를 결정** (20 s 안에 못 받으면 기본 베이) | 입력 `path_end` `d_tgt` `U` `e_psi` `laps` `bay_seen` → 출력 `mode` `sub` `bay` |
| **Guidance** | 상태에 맞는 기준값. 게이트·장애물은 LOS, 위치유지·도킹은 위치 지령, 탐색은 선회 벡터필드 (8 주차 식 30). 판단은 하지 않고 판정량만 계산 | `psi_ref` `u_ref` `x_ref` `y_ref` `pos_on` `u_lim` `v_lim` `r_ref` |
| **Control** | 위치 P → 동적 속도 포화 → 전후·횡 속도 PI, 선수각 PI–D + 선회율 앞먹임. 모드가 바뀌면 적분을 비운다 | `X` `Y` `N` |
| **Allocation** | 6 주차 배분식 X = FL + FR, Y = FB, N = (FL − FR)·b + l·FB 를 거꾸로 풂. 포화 시 회전을 먼저 살림 | `FL` `FR` `FB` |
| **Thrusters** | ROS 2 Publish 셋 — 좌 · 우 · 선수 | |
| **Navigation** | GPS → 위치 (안테나 오프셋 보정), 오도메트리 → 선수각·속도 (ENU → NED), `/kb/dock_bay` 구독 | `x_n` `y_n` `psi` `u` `v` `r` `bay_seen` |
| **GCS** | 위성지도 위 항적·선체·선수 방향 · **Stateflow 상태 이름** · 지령 대 실제 그래프 넷 (ψ · u · v · x/y) | |
| **Logging** | `log_kb` (24 열) → `kb_report.m` | |
| **AutoStop** | `mode` 가 Finish(12) 로 `stop_hold` 초 머물면 Stop Simulation — 과목 계획서 "종료 게이트 통과에서 멈춤" | |

좌표는 NED — `x_n` 북, `y_n` 동, 선수각은 북에서 시계방향 +.

## 4. 파일별 기능

| 파일 | 기능 |
|---|---|
| `setup.m` | **모든 파라미터** — 게인 · 경로점 · 임무 지점 · 판정 문턱 · 속도. 줄마다 그 값을 고른 이유와 시험 차수 |
| `build_kaboat.m` | 두 모델 `KABOAT_vrx.slx` · `KABOAT_offline.slx` 를 코드로 만든다 (Stateflow 차트 · MATLAB Function 포함, 모델의 원본) |
| `KABOAT_vrx.slx` | 가제보용 모델 — ROS 2 로 센서를 받고 추력을 낸다 |
| `KABOAT_offline.slx` | 같은 차트·유도·제어에 3 자유도 운동방정식을 붙인 시험용 모델 |
| `kaboat_init.m` | 모델 InitFcn — 경로·설정, Domain ID·토픽 확인, RTF 측정과 페이싱, GCS 창 |
| `kaboat_stop.m` | 모델 StopFcn — 추력 0, 주행 요약, 동기 점검 k |
| `kb_gcs.m` | GCS 창 (위성지도 · 상태 판 · 그래프 넷). `KB_rec` 를 주면 녹화 프레임을 남긴다 |
| `kb_report.m` | 주행 기록으로 채점 항목을 잰다 (구간 시각 · 게이트 · 위치유지 · 옆걸음 · 선회 · 접촉 여유 · 경계 · RMS) |
| `kb_save_run.m` | 방금 끝난 가제보 주행을 `runs/runN/` 에 남긴다 (`result.mat` · `summary.txt` · 항적 · GCS 화면) |
| `kb_tally.m` | 반복 시행 집계 — `runs/runN/result.mat` 를 모아 `runs/README.md` (평균 ± 표준편차 · 임무 점수) 를 쓴다 |
| `kb_time_ratio.m` | 기록으로 잰 시간 비율 — 실제 이동거리 ÷ 오도메트리 속력의 모델 시각 적분 (1 이면 모델 시각 = 가제보 시각). 과목 k 가 못 보는 주행 중 어긋남 확인용 |
| `kb_plot.m` | 상태별 색 항적 그림 |
| `kb_world.m` | 월드의 장애물 표 — 접촉 여유 계산용 (과목 `make_haeyang_world.py` 의 값) |
| `test_offline.m` | 오프라인 전 구간 시험 |
| `run_all.sh` | 월드 · 배 · 인지 노드를 한 번에 띄운다 |
| `stop.sh` | 인지 노드 · 가제보 · 브리지 · `gz sim` 을 끈다 |
| `perception/kb_dock_select.py` | 도크 표식 인지 노드 → `/kb/dock_bay` |
| `perception/tp_percep.py` | 과목 제공 인지 토막 (색 문턱 · 모양 판정) |
| `perception/README.md` | 인지 노드 실행법 · 토픽 |
| `img/` | Simulink 캡처 (`sl_top` 최상위 · `sl_mission` · `sl_guidance` · `sl_control` · `sl_allocation` · `sl_navigation` · `sl_thrusters` · `sl_autostop`), Stateflow 차트 `sf_missionfsm`, 항적 (`track_vrx` 가제보 3 회차 · `track_offline`), GCS 화면 |
| `runs/` | 가제보 반복 시행 — 회차별 `summary.txt` · `track.png` · `gcs_end.png` · `result.mat` (주행 기록 포함) · `contacts.csv` (가제보 접촉 센서), 집계표 `runs/README.md`, 버린 시행 `runs/failed/`, 새 폴더 재현 시험 `runs/repro/` |
| `video/` | 연속 완주 녹화 — 3 회차, 약 8.5 배속 (왼쪽 가제보 · 오른쪽 GCS · 경과 시간) |
| `presentation/` | 최종 발표 자료 (PPT — 첫 장 저장소 주소, 마지막 장 자체 채점표) |
| `docs/report.md` | 보고서 — 설계 근거 · 결과 해석 · 실패 분석 (원인별 분류와 대책) · 재현 절차 |
| `docs/agent_log.md` | AI 에이전트 사용 기록 — 프롬프트, 초안에서 고친 이유와 시험 수치 |
