import math
from typing import List, Tuple


OMEGA_CAP = math.pi / 8.0  # 회전 각속도 상한(rad/s)
V_MIN = 0.06          # 너무 느려서 멈추는 것처럼 보이지 않도록 하한
ALPHA_CURV = 0.7      # 회전이 강할수록 속도를 얼마나 줄일지 (0~1)



def clamp_omega(omega):
    """회전각속도 제한(지침: |ω| <= π/8)"""
    return max(-OMEGA_CAP, min(OMEGA_CAP, omega))


def world_to_local(x: float, y: float,
                   gx: float, gy: float,
                   theta: float) -> Tuple[float, float]:
    """
    월드 좌표계에서 로봇 위치 (x, y, theta)와 목표점 (gx, gy)가 주어졌을 때
    로봇 기준 좌표계에서의 목표점 (xL, yL)을 반환.
    - 로봇 위치: (x, y)
    - 로봇 헤딩: theta [rad], 월드 x축 기준 반시계 방향
    - 로봇 좌표계: +xL = 전방, +yL = 좌측
    """
    dx = gx - x
    dy = gy - y

    c = math.cos(theta)
    s = math.sin(theta)

    # R(-theta)를 곱한 것과 동일 (월드 → 로봇 좌표계)
    xL = c * dx + s * dy
    yL = -s * dx + c * dy
    return xL, yL


class PurePursuit:
    """
    간단한 Pure Pursuit 경로 추종 컨트롤러.

    path: 월드 좌표 (x, y) 리스트
    lookahead: Ld [m] - 앞을 얼마나 멀리 볼지
    v_ref: 기본 선속도 [m/s]
    omega_max: 최대 회전 각속도 [rad/s]
    goal_tol: 목표점과의 거리 허용 오차 [m]
    """

    def __init__(self,
                 path: List[Tuple[float, float]],
                 lookahead: float = 0.6,
                 v_ref: float = 0.3,
                 omega_max: float = OMEGA_CAP,
                 goal_tol: float = 0.05):
        self.path: List[Tuple[float, float]] = path
        self.lookahead: float = lookahead
        self.v_ref: float = v_ref
        self.omega_max: float = omega_max
        self.goal_tol: float = goal_tol

        self.target_idx: int = 0  # 현재 주시 중인 path 인덱스

    def is_finished(self) -> bool:
        """경로 종료 여부 간단 체크."""
        return self.target_idx >= len(self.path) - 1

    def _find_lookahead_point(self,
                              x: float,
                              y: float,
                              theta: float) -> Tuple[float, float, float, int]:
        """
        현재 로봇 상태에서 lookahead 거리에 해당하는 목표점 선택.
        반환: (xL, yL, Ld, idx)
        - xL, yL: 로봇 로컬 좌표계 목표점 (로봇 좌표 0,0 기준)
        - Ld: 목표점까지의 거리
        - idx: path에서의 인덱스
        """
        if not self.path:
            return 0.0, 0.0, 0.0, -1

        best_idx = len(self.path) - 1
        xL_best = yL_best = 0.0
        Ld_best = 0.0

        # 현재 target_idx부터 앞으로만 스캔
        for i in range(self.target_idx, len(self.path)):
            gx, gy = self.path[i]
            xL, yL = world_to_local(x, y, gx, gy, theta)
            Ld = math.hypot(xL, yL)

            # 로봇 뒤쪽에 있는 점은 스킵
            if xL <= 0.0:
                continue

            # 처음으로 Ld 이상 떨어진 점을 lookahead 목표로 사용
            if Ld >= self.lookahead:
                best_idx = i
                xL_best, yL_best, Ld_best = xL, yL, Ld
                break

        else: # for - else 구문: for문이 break없이 끝났을때 else문 실행하는 파이썬 문법
            # lookahead 이상 떨어진 점을 못 찾았으면 마지막 점 사용
            gx, gy = self.path[-1]
            xL_best, yL_best = world_to_local(x, y, gx, gy, theta)
            Ld_best = math.hypot(xL_best, yL_best)

        return xL_best, yL_best, Ld_best, best_idx

    def compute_control(self,
                        x: float,
                        y: float,
                        theta: float) -> Tuple[float, float, bool]:
        """
        현재 로봇 상태 (x, y, theta)에서
        선속도 v, 각속도 omega, 종료 여부 done을 반환.
        """
        if not self.path:
            return 0.0, 0.0, True

        xL, yL, Ld, idx = self._find_lookahead_point(x, y, theta)

        # goal 근처 도착 판정 (월드 좌표 기준)
        gx, gy = self.path[-1]
        dx_g = gx - x
        dy_g = gy - y
        dist_goal = math.hypot(dx_g, dy_g)

        done = dist_goal < self.goal_tol
        if done:
            # 완전히 멈춤
            self.target_idx = len(self.path) - 1
            return 0.0, 0.0, True

        # target 인덱스 갱신
        if idx >= 0:
            self.target_idx = idx

        # lookahead 거리 너무 작으면 일단 정지
        if Ld < 1e-6:
            return 0.0, 0.0, False

        # Pure Pursuit 곡률 계산: kappa = 2*yL / Ld^2
        kappa = 2.0 * yL / (Ld * Ld)

        # --- 1) 목표 근처 감속 (기존 로직 유지) ---
        base_v = self.v_ref
        if dist_goal < self.lookahead:
            # 목표 근처에서는 천천히
            slow = max(0.2, dist_goal / self.lookahead)
            base_v = self.v_ref * slow

        # --- 2) 회전 강할수록 속도 줄이기 ---
        #   kappa_ref: 현재 속도에서 omega가 OMEGA_CAP에 도달하는 곡률
        kappa_ref = OMEGA_CAP / max(base_v, 1e-6)
        ratio = abs(kappa) / max(kappa_ref, 1e-6)
        if ratio > 1.0:
            ratio = 1.0

        # ratio = 0  → v ≈ base_v
        # ratio = 1  → v ≈ base_v * (1 - ALPHA_CURV)
        v = base_v * (1.0 - ALPHA_CURV * ratio)
        if v < V_MIN:
            v = V_MIN

        # --- 3) 최종 omega 계산 + 캡 ---
        omega_raw = v * kappa
        omega = clamp_omega(omega_raw)

        return v, omega, False

