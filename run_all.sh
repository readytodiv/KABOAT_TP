#!/usr/bin/env bash
# run_all.sh — 월드 · 배 · 인지 노드를 한 번에 띄운다 (WSL Ubuntu 22.04 에서)
#
#   bash run_all.sh                  # 지정 표식 = 초록 원형 (해양누리 월드의 가운데 베이)
#   bash run_all.sh 빨강 삼각형      # 지정 표식을 바꿀 때 (색 · 모양)
#   bash run_all.sh red triangle     # 영어도 된다
#   GZ_MODE=shot bash run_all.sh     # 녹화용 — 패널 없는 가제보 창 (기본 gui)
#   GZ_RTF=0.45 bash run_all.sh      # 가제보를 실시간의 0.45 배로 늦춘다 — PC 가 느려 동기 점검 k 가 1.08 을 넘을 때
#
#   그 다음 윈도우 MATLAB 에서
#     >> cd <이 저장소>;  setup;  open_system('KABOAT_vrx');   → Run
#
#   끝낼 때 : bash stop.sh   (gz sim 까지 끈다)
#
#   쓰는 것
#     과목 저장소의 월드 실행 스크립트 TP_haeyang/run_haeyang.sh (월드 · 배 URDF 를 만들고 띄움)
#     — 배 URDF 는 PC 마다 절대경로가 박혀서 저장소에 넣을 수 없다 (요구조건 5 장). 과목 스크립트가 만든다
#     과목 저장소 위치가 다르면  COURSE_DIR=<60-텀프로젝트 폴더> bash run_all.sh

export ROS_DOMAIN_ID=7
export GZ_PARTITION=hy1
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
COURSE="${COURSE_DIR:-$(ls -d "$HOME"/Capstone-Design/1_2026-2*/60-* 2>/dev/null | head -1)}"
COLOR="${1:-초록}"
SHAPE="${2:-원형}"

if [ ! -f "$COURSE/TP_haeyang/run_haeyang.sh" ]; then
  echo "과목 저장소를 못 찾음 : $COURSE"
  echo "  git clone 한 과목 저장소의 60-텀프로젝트 폴더를 COURSE_DIR 로 준다"
  exit 1
fi
mkdir -p "$HERE/logs"
echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID   GZ_PARTITION=$GZ_PARTITION"
echo "과목 폴더 : $COURSE"

#  0. 남아 있는 가제보가 있으면 먼저 끈다 (둘이 뜨면 토픽이 섞인다)
if pgrep -f "gz sim" > /dev/null; then
  echo "남은 가제보를 끈다"
  bash "$HERE/stop.sh" > /dev/null 2>&1
fi

#  1. 월드 + 배 (lite 판, 창 띄움)
GZ_MODE="${GZ_MODE:-gui}"
echo "[1/4] 가제보 해양누리 월드를 띄운다 (모드 $GZ_MODE, 로그 logs/gazebo.log)"
( cd "$COURSE/TP_haeyang" && nohup bash run_haeyang.sh lite "$GZ_MODE" > "$HERE/logs/gazebo.log" 2>&1 & )

#  2. 센서 토픽이 나올 때까지 기다린다 (처음 한 번은 배를 만드느라 1 분 더 걸림)
echo "[2/4] 센서가 나올 때까지 기다린다"
up=0
for i in $(seq 1 72); do
  if gz topic -l 2>/dev/null | grep -q lidar_wamv; then up=1; echo "      $((i*5)) 초 만에 떴음"; break; fi
  sleep 5
done
if [ "$up" != 1 ]; then
  echo "6 분 안에 뜨지 않았다. logs/gazebo.log 를 본다"; tail -n 20 "$HERE/logs/gazebo.log"; exit 1
fi
sleep 8

#  3. 배를 풀어 준다 — 풀지 않으면 추력을 줘도 제자리에 떠 있다
echo "[3/4] 배를 풀어 준다"
gz topic -t /vrx/release -m gz.msgs.Empty -p "" && echo "      풀었음"
if [ -n "$GZ_RTF" ]; then
  #  Simulink 가 가제보를 못 따라가면(k > 1.08) 배가 제어 주기보다 오래 움직여 결과를 믿을 수 없다.
  #  가제보를 늦추면 Simulink 페이싱(InitFcn 이 잰 RTF)도 같이 늦춰져 둘이 다시 맞는다
  gz service -s /world/haeyangnuri/set_physics --reqtype gz.msgs.Physics --reptype gz.msgs.Boolean --timeout 3000 --req "max_step_size: 0.004, real_time_factor: $GZ_RTF" > /dev/null && echo "      가제보 빠르기 = 실시간의 $GZ_RTF 배"
fi

#  4. 인지 노드 — 지정 표식의 베이 번호를 /kb/dock_bay 로 낸다 (제어는 하지 않는다)
echo "[4/4] 인지 노드 kb_dock_select.py  (지정 표식 : $COLOR $SHAPE,  로그 logs/perception.log)"
source /opt/ros/humble/setup.bash
( cd "$HERE/perception" && PYTHONNOUSERSITE=1 nohup python3 kb_dock_select.py \
      --color "$COLOR" --shape "$SHAPE" > "$HERE/logs/perception.log" 2>&1 & )
ok=0
for i in $(seq 1 15); do
  if ros2 topic list 2>/dev/null | grep -q /kb/dock_bay; then ok=1; break; fi
  sleep 1
done
[ "$ok" = 1 ] && echo "      /kb/dock_bay 나옴" \
  || echo "      /kb/dock_bay 가 아직 안 보임 — logs/perception.log 확인"

echo
echo "준비 끝. 윈도우 MATLAB 에서 :  setup  →  KABOAT_vrx.slx 열고 Run"
echo "끝낼 때 :  bash stop.sh"
