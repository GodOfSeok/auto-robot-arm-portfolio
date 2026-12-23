"""웹의 🅿️ 주차 판단 표시: self_driving 의 [P접근] · [ACT] 줄을 읽는 ParkView (ROS 없이)."""
import ast
import re
import time
from pathlib import Path

SOURCE = Path(__file__).resolve().parents[1] / 'web_ui.py'


def load_park_view():
    tree = ast.parse(SOURCE.read_text(encoding='utf-8'))
    node = next(n for n in tree.body if getattr(n, 'name', None) == 'ParkView')
    ns = {'re': re, 'time': time}
    exec(compile(ast.Module(body=[node], type_ignores=[]), str(SOURCE), 'exec'), ns)
    return ns['ParkView']


# 11-16 실제 로그 형식 (self_driving.py 의 [P접근] 줄)
SEARCH = ("[INFO] [1794793000.1] [self_driving]: [P접근] path=0.42 park_x=490 cross_y=0 cross_s=None goal=None "
          "sign_s=None sign_goal=None mode=heading route_pose=(0.41421904646847907, 0.0072) heading=-55.27 failed=None")
DEPTH = ("[INFO] [1794793001.1] [self_driving]: [P접근] path=1.05 park_x=574 cross_y=0 cross_s=None goal=None "
         "sign_s=1.556 sign_goal=1.296 mode=heading route_pose=(1.0512, 0.0126) heading=-0.76 failed=None")
CROSS = ("[INFO] [1794793002.1] [self_driving]: [P접근] path=1.50 park_x=417 cross_y=255 cross_s=2.2 goal=1.68 "
         "sign_s=None sign_goal=None mode=heading route_pose=(1.5, 0.01) heading=1.9 failed=None")
ARRIVE = ("[INFO] [1794793003.1] [self_driving]: [ACT] 주차 자리 도착 (⑤ 1.30m, P 판 1.56m, 옆걸음 50cm "
          "(P 옆 +0.38m)) → 옆걸음 주차")


def test_searching_then_depth_basis():
    pv = load_park_view()()
    assert pv.status() is None                       # ⑤ 전에는 안 보임
    pv.on_line(SEARCH)
    s = pv.status()
    assert s['basis'] is None and s['remaining_cm'] is None and s['path_m'] == 0.42
    pv.on_line(DEPTH)
    s = pv.status()
    assert s['basis'] == 'P 깊이' and s['remaining_cm'] == 24 and s['sign_m'] == 1.56


def test_cross_basis_when_no_depth_goal():
    pv = load_park_view()()
    pv.on_line(CROSS)
    s = pv.status()
    assert s['basis'] == '횡단보도' and s['remaining_cm'] == 18


def test_arrival_keeps_side_step_and_reset_clears():
    pv = load_park_view()()
    pv.on_line(DEPTH)
    pv.on_line(ARRIVE)
    a = pv.status()['arrived']
    assert a['side_cm'] == 50 and a['p_right'] == 0.38
    pv.t = 0                                          # 로그가 끊겨도 도착 결과는 남김
    assert pv.status()['arrived']['side_cm'] == 50
    pv.reset()
    assert pv.status() is None
