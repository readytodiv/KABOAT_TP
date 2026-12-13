#!/usr/bin/env python3
# kb_dock_select.py — 도킹 표식 인지 노드 : 지정 표식이 몇 번째 베이에 있는지를 토픽으로 낸다
#
#   python3 kb_dock_select.py --color 초록 --shape 원형        # run_all.sh 가 띄운다
#
#   하는 일 (인지와 판단 입력까지만 — 요구조건 3-6 절, 4-C2 절)
#     1) 앞 카메라 영상에서 표식 셋을 찾는다 — 색 다섯 × 모양 셋 (tp_percep.py 의 색 문턱 · 모양 판정)
#     2) 왼쪽 → 오른쪽으로 늘어놓는다. 북쪽을 보고 있으므로 왼쪽이 서쪽 베이(1), 오른쪽이 동쪽 베이(3)
#     3) 지정 표식(색 **과** 모양이 둘 다 맞는 것)의 자리 1·2·3 을 고른다
#     4) 최근 8 장 중 5 장 이상이 같은 답을 내면 그 번호를, 아니면 0 을 낸다
#          /kb/dock_bay   std_msgs/Float64   0 = 아직 모름, 1·2·3 = 서·가운데·동 베이
#          /kb/placards   std_msgs/String    본 것 그대로 (로그 · 발표용)
#
#   하지 않는 것
#     어느 베이로 갈지 **최종 결정**은 Stateflow 차트(Mission/MissionFSM, 상태 HoldWP1)가 한다.
#     접근 · 옆걸음 · 추력 계산은 모두 Simulink 몫이다. 이 파일에 제어 루프는 없다.
#
#   영상을 쓰는 조건 (오인 방지)
#     배가 북 3 m 보다 북쪽에 있고(게이트를 다 지남) 선수가 북 ±30° 일 때의 영상만 쓴다.
#     게이트의 빨강·초록 공이 '원형' 표식으로 잘못 잡히는 것을 막는다.
#
#   출처 : 색 문턱 · 모양 판정 · 띠 자르기는 과목 제공 예제 TP_vrx_lite/see_placard.py 와
#          tp_percep.py 를 그대로 썼다. 노드로 만들고, 지정 표식 고르기와 다수결을 더했다.

import argparse
import math
from collections import deque

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64, String
from sensor_msgs.msg import Image, CameraInfo
from nav_msgs.msg import Odometry
from cv_bridge import CvBridge

import tp_percep as tp

COLOR_ALIAS = {'red': '빨강', 'green': '초록', 'blue': '파랑', 'yellow': '노랑', 'orange': '주황'}
SHAPE_ALIAS = {'triangle': '삼각형', 'tri': '삼각형', 'circle': '원형', 'cir': '원형',
               'square': '네모', 'sqr': '네모'}
ODOM = '/wamv/sensors/position/ground_truth_odometry'


class DockSelect(Node):
    def __init__(self, a):
        super().__init__('kb_dock_select')
        self.a = a
        self.color = COLOR_ALIAS.get(a.color, a.color)
        self.shape = SHAPE_ALIAS.get(a.shape, a.shape)
        self.bridge = CvBridge()
        self.fx = self.cx = None
        self.north = -99.0
        self.psi = 0.0
        self.votes = deque(maxlen=8)
        self.last_t = 0.0
        self.answer = 0
        self.pub_bay = self.create_publisher(Float64, '/kb/dock_bay', 10)
        self.pub_txt = self.create_publisher(String, '/kb/placards', 10)
        self.create_subscription(Image, tp.CAM_IMAGE, self.on_image, tp.SENSOR_QOS)
        self.create_subscription(CameraInfo, tp.CAM_INFO, self.on_info, tp.SENSOR_QOS)
        self.create_subscription(Odometry, ODOM, self.on_odom, tp.SENSOR_QOS)
        self.create_timer(0.5, self.publish)        # 영상이 안 와도 지금 답(0 포함)을 계속 낸다
        self.get_logger().info('지정 표식 : %s %s' % (self.color, self.shape))

    def on_info(self, m):
        self.fx, self.cx = float(m.k[0]), float(m.k[2])

    def on_odom(self, m):
        #  가제보는 ENU (x 동, y 북). 선수각은 북에서 시계방향 +
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.north = m.pose.pose.position.y
        self.psi = math.atan2(math.sin(math.pi / 2 - yaw), math.cos(math.pi / 2 - yaw))

    def usable(self):
        return self.north > self.a.min_north and abs(math.degrees(self.psi)) < self.a.max_psi

    def on_image(self, msg):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self.last_t < 1.0 / self.a.rate or self.fx is None or not self.usable():
            return
        self.last_t = now
        bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        found = self.find_placards(bgr)
        txt = ' | '.join('%s %s %+.1f' % (b['색'], b['모양'], tp.bearing_deg(b['u'], self.fx, self.cx))
                         for b in found)
        vote = 0
        if len(found) == 3:
            for i, b in enumerate(found):
                if b['색'] == self.color and b['모양'] == self.shape:
                    vote = i + 1
        self.votes.append(vote)
        best = max(set(self.votes), key=list(self.votes).count)
        self.answer = best if best > 0 and list(self.votes).count(best) >= 5 else 0
        self.pub_txt.publish(String(data='%d 개: %s -> 표 %d, 답 %d' % (len(found), txt, vote, self.answer)))

    def find_placards(self, bgr):
        """see_placard.py 와 같은 방법 — 가운데 띠만 보고, 바다·하늘 덩어리를 넓이로 버린다."""
        h, w = bgr.shape[:2]
        v0, v1 = int(h * self.a.sky_cut), int(h * self.a.water_cut)
        band = bgr[v0:v1, :]
        area = float(band.shape[0] * band.shape[1])
        out = []
        for color in tp.COLORS:
            for b in tp.find_blobs(band, color, self.a.min_area, top=6):
                if b['면적'] > area * 0.04 or b['w'] > w * 0.25:
                    continue
                b['모양'] = tp.shape_of(b)
                out.append(b)
        out.sort(key=lambda b: -b['면적'])
        out = sorted(out[:3], key=lambda b: b['u'])   # 큰 셋을 왼쪽 → 오른쪽
        return out

    def publish(self):
        self.pub_bay.publish(Float64(data=float(self.answer)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--color', default='초록', help='지정 표식의 색 (빨강 초록 파랑 노랑 주황 / red ...)')
    ap.add_argument('--shape', default='원형', help='지정 표식의 모양 (삼각형 원형 네모 / triangle ...)')
    ap.add_argument('--rate', type=float, default=4.0, help='영상 처리 횟수 [Hz]')
    ap.add_argument('--min-area', type=int, default=120)
    ap.add_argument('--sky-cut', type=float, default=0.35)
    ap.add_argument('--water-cut', type=float, default=0.75)
    ap.add_argument('--min-north', type=float, default=3.0, help='이보다 남쪽에서 본 영상은 쓰지 않는다 [m]')
    ap.add_argument('--max-psi', type=float, default=30.0, help='선수가 북에서 이보다 틀어지면 쓰지 않는다 [deg]')
    a, _ = ap.parse_known_args()
    rclpy.init()
    node = DockSelect(a)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():                 # stop.sh 의 SIGINT 로 이미 내려갔으면 다시 부르지 않는다
            rclpy.shutdown()


if __name__ == '__main__':
    main()
