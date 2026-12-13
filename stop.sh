#!/usr/bin/env bash
# stop.sh — 인지 노드 · 가제보 · 브리지를 모두 끈다 (gz sim 까지 확실히)
#
#   bash stop.sh
#
#   남은 gz sim 이 메모리를 62 GB 까지 먹어 PC 가 멈춘 일이 있다 (요구조건 0 장). 끝나면 꼭 돌린다.

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
COURSE="${COURSE_DIR:-$(ls -d "$HOME"/Capstone-Design/1_2026-2*/60-* 2>/dev/null | head -1)}"

pkill -f kb_dock_select.py 2>/dev/null && echo "인지 노드를 껐음"
if [ -f "$COURSE/TP_vrx_lite/stop_vrx.sh" ]; then
  bash "$COURSE/TP_vrx_lite/stop_vrx.sh" > /dev/null 2>&1
fi
sleep 2
#  과목 스크립트로 안 꺼진 것이 있으면 이름으로 마저 끈다
pkill -f "gz sim" 2>/dev/null
pkill -f "ros_gz_bridge" 2>/dev/null
sleep 2
pkill -9 -f "gz sim" 2>/dev/null
left=$(pgrep -f "gz sim" | wc -l)
echo "남은 gz sim 프로세스 : $left"
[ "$left" = 0 ]
