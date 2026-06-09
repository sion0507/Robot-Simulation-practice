# src/viz/record.py
# ------------------------------------------------------------
# 목적: 프레임을 모아서 GIF/비디오로 저장하는 도구
# - GifRecorder: GIF로 묶기 (간단/가벼움)
# - VideoRecorder: 동영상 저장(imageio가 확장자에 맞춰 인코딩)
# - CameraSession: CamRig + Recorder를 묶어 매 스텝 캡처를 쉽게
#
# 의존성: imageio (코랩: !pip -q install imageio imageio-ffmpeg)
#
# 사용 예:
#   cam = CamRig(mode="chase", width=640, height=480)
#   rec = GifRecorder(fps=30)
#   sess = CameraSession(cam, rec)
#   ...
#   sess.capture_step(robot)   # 제어 루프 내에서 매 스텝 호출
#   sess.save("/path/out.gif")
# ------------------------------------------------------------

import os
import imageio.v2 as imageio  # imageio.mimsave 사용

class GifRecorder:
    """
    간단 GIF 레코더.
    매개변수:
      fps (int)         : 초당 프레임 수 (재생 속도)
      max_frames (int?) : 최대 프레임 수(선택). 넘치면 add를 무시.
    사용:
      add(frame_rgb)    : HxWx3 uint8 프레임 추가
      save(path)        : GIF 저장(경로에 맞는 디렉토리 자동 생성)
    """
    def __init__(self, fps=30, max_frames=None):
        self.frames = []
        self.fps = int(fps)
        self.max_frames = max_frames

    def add(self, frame_rgb):
        """프레임 추가: frame_rgb는 np.uint8(H,W,3)이어야 함."""
        if (self.max_frames is not None) and (len(self.frames) >= self.max_frames):
            return
        self.frames.append(frame_rgb)

    def save(self, path):
        """지정 경로에 GIF 저장. 반환: 저장된 경로 문자열"""
        os.makedirs(os.path.dirname(path), exist_ok=True)
        imageio.mimsave(path, self.frames, format="GIF", fps=self.fps)
        return path

class VideoRecorder:
    """
    동영상 레코더(간단 버전).
    매개변수:
      fps (int)   : 초당 프레임 수
      codec (str) : 힌트용(현재 구현은 imageio가 확장자 기반으로 선택)
    사용:
      add(frame_rgb) : 프레임 추가
      save(path)     : 확장자(mp4, avi 등)에 맞게 저장 시도
    """
    def __init__(self, fps=30, codec="libx264"):
        self.frames = []
        self.fps = int(fps)
        self.codec = codec

    def add(self, frame_rgb):
        self.frames.append(frame_rgb)

    def save(self, path):
        """지정 경로에 동영상 저장. (imageio가 확장자에 따라 인코더 선택)"""
        os.makedirs(os.path.dirname(path), exist_ok=True)
        imageio.mimsave(path, self.frames, fps=self.fps)
        return path

from .camera import CamRig
class CameraSession:
    """
    고수준 캡처 세션: CamRig + Recorder를 묶어 관리.
    매개변수:
      cam_rig  : CamRig 인스턴스(렌더링 담당)
      recorder : GifRecorder 또는 VideoRecorder 인스턴스(저장 담당)
    메서드:
      capture_step(robot=None, update=True):
        - update=True 이고 robot가 주어지면 cam_rig.update_from_robot(robot) 호출
        - cam_rig.render()로 프레임 렌더 후 recorder.add(frame)
      save(path): recorder.save(path) 호출(파일 저장)
      clear: 저장된 프레임 삭제
    """
    def __init__(self, cam_rig, recorder):
        self.cam = cam_rig
        self.rec = recorder

    def capture_step(self, robot=None, update=True):
        """
        제어 루프 각 스텝마다 호출.
        - robot: 추적/탑다운 모드일 때 로봇 포즈 기반으로 카메라 갱신
        - update=True: capture 전 카메라 추적 업데이트 수행
        """
        if update and (robot is not None):
            self.cam.update_from_robot(robot)
        frame = self.cam.render()
        self.rec.add(frame)

    def save(self, path):
        """현재까지 누적 프레임을 파일로 저장. 반환: 저장 경로 문자열"""
        return self.rec.save(path)

        # ✨ 추가 부분 ✨
    def clear(self):
        """현재 세션에 누적된 프레임을 모두 삭제 (새 시뮬레이션용 초기화)."""
        if hasattr(self.rec, "frames"):
            self.rec.frames.clear()
        else:
            raise AttributeError("Recorder does not have 'frames' list.")
