# src/viz/camera.py
# ------------------------------------------------------------
# 목적: PyBullet 카메라 유틸
# - CamRig(mode="fixed"|"chase"|"topdown"): 카메라 위치/투영을 관리
# - render(): 현재 뷰/프로젝션으로 RGB 프레임(np.uint8 HxWx3) 반환
# - update_from_robot(robot): 로봇을 기준으로 카메라 위치 갱신(추적/탑다운)
# 사용법 요약:
#   cam = CamRig(mode="chase", width=640, height=480)
#   cam.update_from_robot(robot)   # 추적 모드일 때 필수
#   frame = cam.render()           # RGB 프레임(이미지) 반환
# ------------------------------------------------------------

import math
import numpy as np
import pybullet as p

def _view_fixed(eye, target, up=(0,0,1)):
    """고정 카메라 뷰 행렬 계산: eye(카메라 위치) -> target(바라볼 점)"""
    return p.computeViewMatrix(cameraEyePosition=eye,
                               cameraTargetPosition=target,
                               cameraUpVector=up)

def _view_ypr(target, yaw, pitch, roll, dist, up=(0,0,1)):
    """타겟 주위에서 Yaw/Pitch/Roll로 뷰 행렬 생성(탑다운 기본 구현에 사용)"""
    return p.computeViewMatrixFromYawPitchRoll(
        cameraTargetPosition=target, distance=dist,
        yaw=math.degrees(yaw), pitch=math.degrees(pitch),
        roll=math.degrees(roll), upAxisIndex=2)

def _proj_pinhole(fov_deg, aspect, near, far):
    """원근 투영(Pinhole) 프로젝션 행렬 계산(FOV 기반)"""
    return p.computeProjectionMatrixFOV(fov=fov_deg, aspect=aspect, nearVal=near, farVal=far)

def _proj_ortho(w, h, near, far):
    """직교 투영(Ortho) 프로젝션 행렬 계산(폭/높이 기반)"""
    return p.computeProjectionMatrix( left=-w/2, right=w/2, bottom=-h/2, top=h/2, nearVal=near, farVal=far)

def wrap(a):
    return (a + math.pi) % (2*math.pi) - math.pi

class CamRig:
    """
    카메라 리그(설치대) 클래스.
    mode:
      - "fixed"   : eye/target를 고정해두고 그려줌
      - "chase"   : 로봇 뒤쪽에서 따라오는 시점(거리/높이/오프셋 설정)
      - "topdown" : 로봇 정중앙 위에서 내려다보는 시점(직교 투영 선택 가능)

    주요 매개변수(생성자):
      width, height (int)     : 출력 이미지 해상도
      fov_deg (float)         : (원근 투영일 때) 수직 시야각
      near, far (float)       : 근/원 평면 (렌더 가시 범위)
      eye (x,y,z)             : "fixed/chase" 모드에서의 카메라 위치(초기값)
      target (x,y,z)          : "fixed/chase" 모드에서 바라보는 점(초기값)
      dist, height (float)    : "chase/topdown" 모드에서 로봇으로부터의 거리/높이
      yaw_offset (rad)        : "chase" 모드에서 로봇 yaw에 더해줄 오프셋(라디안)
      ortho_topdown (bool)    : "topdown"에서 직교 투영 사용 여부
      ortho_width (float)     : 직교 투영 시 보이는 폭(가로 기준, meter)

    반환/동작:
      - update_from_robot(robot): 모드에 따라 eye/target 자동 갱신(특히 추적/탑다운용)
      - render() -> np.ndarray(H, W, 3, uint8): 현재 카메라로 렌더링한 RGB 이미지
    """
    def __init__(self,
                 mode="chase",
                 width=640, height=480,
                 fov_deg=70, near=0.01, far=10.0,
                 eye=(1.0, -1.0, 0.6), target=(0,0,0.2),
                 dist=0.5, cam_height=1.0, yaw_offset=0.0,
                 ortho_topdown=False, ortho_width=2.0):
        self.mode = mode
        self.W, self.H = int(width), int(height)
        self.fov = float(fov_deg)
        self.near, self.far = float(near), float(far)
        self.eye = list(eye)
        self.target = list(target)
        self.dist = float(dist)
        self.cam_height = float(cam_height)
        self.yaw_offset = float(yaw_offset)
        self.ortho_topdown = bool(ortho_topdown)
        self.ortho_width = float(ortho_width)
        self.aspect = self.W / self.H
        self._last_view = None
        self._last_proj = None

    # ----- intrinsics / pose -----
    def set_intrinsics(self, fov_deg=None, near=None, far=None, width=None, height=None):
        """
        카메라 내부 파라미터(투영/해상도)를 런타임에 변경.
        인자 생략 시 기존 값 유지.
        """
        if fov_deg is not None: self.fov = float(fov_deg)
        if near is not None: self.near = float(near)
        if far is not None: self.far = float(far)
        if width is not None: self.W = int(width)
        if height is not None: self.H = int(height)
        self.aspect = self.W / self.H

    def set_pose(self, eye=None, target=None, dist=None, cam_height=None, yaw_offset=None):
        """
        카메라 외부 파라미터(위치/대상, chase 파라미터)를 런타임에 변경.
        인자 생략 시 기존 값 유지.
        """
        if eye is not None: self.eye = list(eye)
        if target is not None: self.target = list(target)
        if dist is not None: self.dist = float(dist)
        if cam_height is not None: self.cam_height = float(cam_height)
        if yaw_offset is not None: self.yaw_offset = float(yaw_offset)

    # ----- robot-follow update -----
    def update_from_robot(self, robot):
        """
        로봇 포즈를 읽어 mode에 맞게 eye/target 자동 갱신.
        - "chase": 로봇 뒤에서 바라보는 시점으로 eye/target 설정
        - "topdown": 로봇 정중앙 상공의 eye/target 설정
        - "fixed": 아무 작업 안 함
        """
        if self.mode not in ("chase", "topdown"):
            return
        pos, orn = p.getBasePositionAndOrientation(robot)
        yaw = p.getEulerFromQuaternion(orn)[2]  # z-yaw
        # 프로젝트 기준 전방 보정
        yaw -= math.pi/2
        yaw = wrap(yaw)
        if self.mode == "chase":
            h = self.cam_height
            d = self.dist
            yaw_cam = yaw + self.yaw_offset
            cam_x = pos[0] - d*math.cos(yaw_cam)
            cam_y = pos[1] - d*math.sin(yaw_cam)
            cam_z = pos[2] + h
            self.eye = [cam_x, cam_y, cam_z]
            self.target = [pos[0], pos[1], pos[2] + 0.2]
        elif self.mode == "topdown":
            self.eye = [pos[0], pos[1], pos[2] + max(self.cam_height, 0.5)]
            self.target = [pos[0], pos[1], pos[2]]

    # ----- matrices -----
    def _view_matrix(self):
        """현재 모드에 맞는 뷰 행렬 생성(내부용)"""
        if self.mode == "fixed":
            return _view_fixed(self.eye, self.target)
        if self.mode == "chase":
            return _view_fixed(self.eye, self.target)
        if self.mode == "topdown":
            # 수직 하향(topdown)
            return _view_ypr(self.target, yaw=0.0, pitch=-math.pi/2, roll=0.0, dist=max(0.01, self.eye[2]-self.target[2]))
        return _view_fixed(self.eye, self.target)

    def _proj_matrix(self):
        """현재 모드에 맞는 프로젝션 행렬 생성(내부용)"""
        if self.mode == "topdown" and self.ortho_topdown:
            return _proj_ortho(self.ortho_width, self.ortho_width/self.aspect, self.near, self.far)
        return _proj_pinhole(self.fov, self.aspect, self.near, self.far)

    def render(self, use_tiny=True, no_seg=True):
        view = self._view_matrix()
        proj = self._proj_matrix()
        renderer = p.ER_TINY_RENDERER if use_tiny else p.ER_BULLET_HARDWARE_OPENGL
        flags = p.ER_NO_SEGMENTATION_MASK if no_seg else 0

        _, _, px, _, _ = p.getCameraImage(width=self.W, height=self.H,
                                      viewMatrix=view, projectionMatrix=proj,
                                      renderer=renderer, flags=flags)
        rgb = np.reshape(px, (self.H, self.W, 4))[:, :, :3].astype(np.uint8)
        return rgb