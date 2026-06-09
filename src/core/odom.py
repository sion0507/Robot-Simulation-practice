import math
from .kinematics import R, L

class Odom:
    def __init__(self, heading_offset=0.0):
        """
        heading_offset: 전진축 오프셋 φ (라디안)
          - 기본: 0.0  → θ=0이면 +x로 전진 (기존 가정)
          - r2d2: -π/2 → θ=0이면 -y로 전진
        """
        self.x = 0.0
        self.y = 0.0
        self.th = 0.0
        self.off = heading_offset

    def reset_heading(self, yaw):
        self.th = yaw

    @staticmethod # 객체와 상관없이 쓸 수 있음, 순수 유틸 함수에 쓰는 파이썬 데코레이터, 각도 표준 범위 유지 위함
    def wrap(a):
        return (a + math.pi) % (2*math.pi) - math.pi

    def step_from_wheels(self, wl, wr, dt):
        """표준식 유지. 단, 위치 적분에서 전진축 오프셋만 반영."""

        v_l = wl * R
        v_r = wr * R
        v   = 0.5 * (v_l + v_r)
        w   = (v_r - v_l) / L

        # === 핵심: 전진축 오프셋 φ(=self.off) 적용 ===
        # θ는 월드 yaw를 그대로 추적(표준 부호), 위치만 (θ+φ)로 투영
        self.x += v * math.cos(self.th + self.off) * dt
        self.y += v * math.sin(self.th + self.off) * dt
        self.th = self.wrap(self.th + w * dt)