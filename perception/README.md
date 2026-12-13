# perception — ROS 2 인지 노드 (파이썬)

파이썬은 **보는 일만** 한다. 추력 · 선수각 · PID 계산은 하나도 없다 (요구조건 4-C2).
여기서 낸 번호 하나를 Simulink 의 Stateflow 차트가 받아 도킹 베이를 **결정**한다.

| 파일 | 하는 일 |
|---|---|
| `kb_dock_select.py` | 도킹 표식 인지 노드 — 지정 표식(색 + 모양)이 몇 번째 베이에 있는지 낸다 |
| `tp_percep.py` | 과목 제공 예제(`TP_vrx_lite/tp_percep.py`) 그대로 — 색 문턱 · 덩어리 찾기 · 모양 판정 · 토픽 이름 |

## 실행

`run_all.sh` 가 가제보를 띄운 뒤 자동으로 띄운다. 따로 띄울 때 (WSL):

```bash
export ROS_DOMAIN_ID=7 GZ_PARTITION=hy1
source /opt/ros/humble/setup.bash
cd perception
PYTHONNOUSERSITE=1 python3 kb_dock_select.py --color 초록 --shape 원형    # 영어도 됨: --color green --shape circle
```

- 색 : 빨강 · 초록 · 파랑 · 노랑 · 주황,  모양 : 삼각형 · 원형 · 네모
- 필요한 것 : ROS 2 Humble 의 `rclpy` · `cv_bridge` · `sensor_msgs` · `nav_msgs`, `python3-opencv`, `numpy` (과목 WSL 환경에 이미 있음)

## 토픽

| 방향 | 토픽 | 형식 | 내용 |
|---|---|---|---|
| 받음 | `/wamv/sensors/cameras/front_camera_sensor/image_raw` | `sensor_msgs/Image` | 앞 카메라 |
| 받음 | `/wamv/sensors/cameras/front_camera_sensor/camera_info` | `sensor_msgs/CameraInfo` | 초점거리 |
| 받음 | `/wamv/sensors/position/ground_truth_odometry` | `nav_msgs/Odometry` | 언제 영상을 믿을지 정하는 데만 씀 |
| **냄** | `/kb/dock_bay` | `std_msgs/Float64` (2 Hz) | 0 = 아직 모름, 1 · 2 · 3 = 서 · 가운데 · 동 베이 |
| 냄 | `/kb/placards` | `std_msgs/String` | 본 표식 목록과 투표 결과 (로그 · 확인용) |

## 판정 순서

1. 배가 북 3 m 보다 북쪽(게이트를 다 지남)이고 선수가 북 ±30° 일 때의 영상만 쓴다 — 게이트 공을 '원형 표식' 으로 오인하지 않게
2. 화면 가운데 띠에서 색 덩어리를 찾고 큰 것 셋을 고른다
3. 왼쪽 → 오른쪽으로 늘어놓는다. 북쪽을 보고 있으므로 왼쪽이 서쪽 베이(1)
4. 색 **과** 모양이 둘 다 맞는 표식의 자리를 그 장의 표로 친다
5. 최근 8 장 중 5 장 이상이 같은 자리를 가리킬 때만 그 번호를 낸다. 아니면 0

## Simulink 쪽에서 받는 곳

`KABOAT_vrx.slx` → `Navigation` 의 `BaySub` (ROS 2 Subscribe, `/kb/dock_bay`) → 태그 `bay_seen` → `Mission/MissionFSM` 입력 6.
차트는 `HoldWP1` 에 머무는 동안 처음 들어온 1 ~ 3 을 `bay` 로 굳힌다. 20 s 안에 못 받으면 `setup.m` 의 기본 베이(`TP.bay`)로 간다.
