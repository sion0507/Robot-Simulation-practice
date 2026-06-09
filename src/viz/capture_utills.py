# src/viz/capture_utils.py
# ------------------------------------------------------------
# 목적: PyBullet 시뮬레이션에서 카메라 캡처 및 저장 헬퍼 함수
# ------------------------------------------------------------

import os
from src.core import sim
from src.core.controllers import set_wheel_angular_group
from .record import CameraSession

def step_and_capture_one_step(sess, robot, i=0, dt = 1/240):
    if i % 4 ==0: sess.capture_step(robot, update=True)
    sim.step_n(1)

def step_and_capture_sec(sess, robot, capture_sec, dt=1/240):
    for i in range(int(capture_sec/dt)):
        sim.step_n(1)
    if i % 4 == 0:
        sess.capture_step(robot, update=True)

def save_file_to(sess, gif_dir, out_gif_name):
    out_gif = os.path.join(gif_dir, out_gif_name)
    sess.save(out_gif)
    print("Saved to:", out_gif)

