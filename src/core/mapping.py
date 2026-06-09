# src/core/mapping.py
# ------------------------------------------------------------
# 1) 정적 장애물(박스) 기반 occupancy grid 생성:
#    - build_grid_from_boxes(...)
#
# 2) LiDAR 기반 로컬 occupancy grid (log-odds) 업데이트:
#    - class LocalOccupancyGrid
#      * log-odds 방식 (L_occ, L_free)
#      * Bresenham-style grid ray tracing으로 free/occ 업데이트
# ------------------------------------------------------------

from __future__ import annotations

import math
from typing import Sequence, Tuple, Iterable, Optional

import numpy as np
import pybullet as p


Grid = np.ndarray  # (H, W) 2D occupancy grid (0=free, 1=obstacle)


# ============================================================
# 1. 정적 맵: PyBullet box → occupancy grid
# ============================================================

def build_grid_from_boxes(
    x_min: float,
    x_max: float,
    y_min: float,
    y_max: float,
    res: float,
    obstacle_body_ids: Sequence[int],
    z_margin: float = 0.05,
) -> Grid:
    """
    PyBullet에서 박스로 배치한 장애물들을 2D occupancy grid로 변환.

    Parameters
    ----------
    x_min, x_max, y_min, y_max : float
        월드 좌표계에서 grid를 덮을 영역 (직사각형).
    res : float
        그리드 한 칸의 해상도 [m].
    obstacle_body_ids : Sequence[int]
        장애물로 간주할 pybullet body id들.
    z_margin : float
        너무 위/아래에 떠 있는 박스를 무시할 때 쓸 수 있는 여유 (필요 없으면 그대로 두셔도 됩니다).

    Returns
    -------
    grid : np.ndarray, shape (H, W), dtype=np.uint8
        0 = free, 1 = obstacle
        origin은 (x_min, y_min)으로 가정합니다.
    """
    width = x_max - x_min
    height = y_max - y_min
    if width <= 0 or height <= 0:
        raise ValueError("invalid world bounds for grid")

    W = int(math.ceil(width / res))
    H = int(math.ceil(height / res))

    grid = np.zeros((H, W), dtype=np.uint8)

    for bid in obstacle_body_ids:
        aabb_min, aabb_max = p.getAABB(bid)
        (bx_min, by_min, bz_min) = aabb_min
        (bx_max, by_max, bz_max) = aabb_max

        # (필요하면) z축 필터링도 걸 수 있음
        if (bz_max < -z_margin) or (bz_min > z_margin):
            # 너무 아래/위에 있는 물체면 스킵 (옵션)
            pass

        # 맵 영역과 겹치는 부분만 사용
        ox0 = max(bx_min, x_min)
        ox1 = min(bx_max, x_max)
        oy0 = max(by_min, y_min)
        oy1 = min(by_max, y_max)

        if ox1 <= ox0 or oy1 <= oy0:
            # 맵 영역과 겹치지 않음
            continue

        # 월드 → grid index
        ix0 = int(math.floor((ox0 - x_min) / res))
        ix1 = int(math.floor((ox1 - x_min) / res))
        iy0 = int(math.floor((oy0 - y_min) / res))
        iy1 = int(math.floor((oy1 - y_min) / res))

        # 맵 경계 안으로 클리핑
        ix0 = max(0, min(W - 1, ix0))
        ix1 = max(0, min(W - 1, ix1))
        iy0 = max(0, min(H - 1, iy0))
        iy1 = max(0, min(H - 1, iy1))

        if ix1 < ix0 or iy1 < iy0:
            continue

        # 해당 영역을 장애물(1)로 표시
        grid[iy0:iy1 + 1, ix0:ix1 + 1] = 1

    return grid


# ============================================================
# 2. 로컬 occupancy grid (log-odds)
# ============================================================

class LocalOccupancyGrid:
    """
    LiDAR 스캔으로 로컬 점유맵을 log-odds 방식으로 업데이트하는 클래스.

    기본 설정:
    - 맵 크기: 5m × 5m
    - 해상도: 0.05m → 100 × 100 grid
    - origin: (ox, oy)는 월드 좌표에서 맵의 왼쪽-아래 모서리
      (기본: (-2.5, -2.5))

    log-odds:
    - l = log(p / (1 - p))
      * l = 0      → p = 0.5 (unknown)
      * l >> 0    → p → 1   (occupied)
      * l << 0    → p → 0   (free)
    """

    def __init__(
        self,
        width_m: float = 5.0,
        height_m: float = 5.0,
        res: float = 0.05,
        origin: Tuple[float, float] = (-2.5, -2.5),
        *, # 이 뒤에 인자들은 반드시 키워드 인자로만 호출 가능 ex) p_occ = 0.7
        p_occ: float = 0.7,
        p_free: float = 0.3,
        l_min: float = -3.5,
        l_max: float = 3.5,
    ) -> None:
        if not (0.0 < p_free < 0.5 < p_occ < 1.0):
            raise ValueError("p_free < 0.5 < p_occ 조건을 만족하도록 설정해주세요.")

        self.width_m = float(width_m)
        self.height_m = float(height_m)
        self.res = float(res)
        self.origin = (float(origin[0]), float(origin[1]))

        self.W = int(round(self.width_m / self.res))
        self.H = int(round(self.height_m / self.res))

        # log-odds 맵
        self.log_odds = np.zeros((self.H, self.W), dtype=np.float32)

        # log-odds 파라미터
        self.p_occ = float(p_occ)
        self.p_free = float(p_free)
        self.L_occ = math.log(self.p_occ / (1.0 - self.p_occ))   # hit 때 더해줄 값
        self.L_free = math.log(self.p_free / (1.0 - self.p_free))  # free 때 더해줄 값 (음수)

        self.l_min = float(l_min)
        self.l_max = float(l_max)

    # ---------------- 좌표 변환 유틸 ---------------- #

    def world_to_grid(self, x: float, y: float) -> Tuple[int, int]:
        """
        월드 좌표 (x, y) → grid index (ix, iy).
        origin = (x_min, y_min) 기준.
        """
        ox, oy = self.origin
        ix = int(math.floor((x - ox) / self.res))
        iy = int(math.floor((y - oy) / self.res))
        return ix, iy

    def grid_to_world(self, ix: int, iy: int) -> Tuple[float, float]:
        """
        grid index (ix, iy) → 월드 좌표 (x, y).
        셀 중심으로 변환.
        """
        ox, oy = self.origin
        x = ox + (ix + 0.5) * self.res
        y = oy + (iy + 0.5) * self.res
        return x, y

    def in_bounds(self, ix: int, iy: int) -> bool:
        return 0 <= ix < self.W and 0 <= iy < self.H

    # ---------------- 내부: log-odds 업데이트 ---------------- #

    def _add_log_odds(self, iy: int, ix: int, delta: float) -> None:
        if not self.in_bounds(ix, iy):
            return
        l = self.log_odds[iy, ix] + delta
        # clamp
        if l < self.l_min:
            l = self.l_min
        elif l > self.l_max:
            l = self.l_max
        self.log_odds[iy, ix] = l

    # ---------------- Bresenham-style grid ray tracing ---------------- #

    @staticmethod
    def _bresenham_line(ix0: int, iy0: int, ix1: int, iy1: int) -> Iterable[Tuple[int, int]]:
        """
        Bresenham 알고리즘으로 (ix0, iy0) → (ix1, iy1)까지
        직선을 따라가는 grid cell들의 (ix, iy)를 순서대로 생성.
        """
        x0, y0 = ix0, iy0
        x1, y1 = ix1, iy1

        dx = abs(x1 - x0)
        dy = abs(y1 - y0)
        sx = 1 if x0 < x1 else -1
        sy = 1 if y0 < y1 else -1
        err = dx - dy # err 초기값이 dx - dy 인거랑 err랑 -dy/2 , dx/2랑 비교하는게 사실 다 거리 공식(두 점과 우리 목표 직선)
                      # 을 정리 단순화 해서 나온 결과임, 나이브하게 잡은 값x 부등식 정리하다 보면 딱 정수 비교만 할 수 있게 떨어짐

        while True:
            yield x0, y0 # x0, y0(현재 셀 인덱스)를 함수 밖으로 내보냄
            if x0 == x1 and y0 == y1:
                break
            e2 = 2 * err  # 원래는 err > -dy/2 , err > dx 비교해야하는데 그러면 정수만 안생기고 실수 생겨서 곱하기 2해서 비교해주는거
            if e2 > -dy:  
                err -= dy
                x0 += sx
            if e2 < dx:
                err += dx
                y0 += sy

    # ---------------- 외부에서 쓰는 업데이트 API ---------------- #

    def reset(self, value: float = 0.0) -> None:
        """
        log-odds 전체를 지정한 값으로 초기화.
        value=0 → p=0.5 (unknown)으로 리셋.
        """
        self.log_odds.fill(float(value))

    def update_ray_segment(
        self,
        start_xy: Tuple[float, float],
        end_xy: Tuple[float, float],
        *,
        hit: bool,
    ) -> None:
        """
        레이 하나에 대해, 월드 좌표계의 start/end 점을 받아
        그 사이의 grid cell들을 free/occ로 업데이트.

        Parameters
        ----------
        start_xy : (x, y)
            레이 시작점 (보통 로봇/센서 위치).
        end_xy : (x, y)
            레이 끝점. hit=True면 장애물 표면 근처,
            hit=False면 센서 max range 지점.
        hit : bool
            True  → 마지막 셀을 occupied로 업데이트
            False → 마지막 셀도 free로만 취급
        """
        x0, y0 = start_xy
        x1, y1 = end_xy

        ix0, iy0 = self.world_to_grid(x0, y0)
        ix1, iy1 = self.world_to_grid(x1, y1)

        if not self.in_bounds(ix0, iy0) and not self.in_bounds(ix1, iy1):
            # 둘 다 맵 밖이면 일단 무시 (필요하면 더 정교하게 클리핑 가능)
            return

        cells = list(self._bresenham_line(ix0, iy0, ix1, iy1))
        if not cells:
            return

        # 마지막 셀만 빼고 free로 업데이트
        for ix, iy in cells[:-1]:
            self._add_log_odds(iy, ix, self.L_free)

        # 마지막 셀 처리
        last_ix, last_iy = cells[-1]
        if hit:
            self._add_log_odds(last_iy, last_ix, self.L_occ)
        else:
            # hit가 아니면 마지막도 free로만 본다
            self._add_log_odds(last_iy, last_ix, self.L_free)

    def update_scan_polar(
        self,
        robot_xy: Tuple[float, float],
        robot_yaw: float,
        angles: np.ndarray,
        dists: np.ndarray,
        max_range: float,
        *,
        eps_no_hit: float = 1e-3,
    ) -> None:
        """
        LiDAR 스캔(각도 + 거리)을 한 번 받아서 로컬 맵 업데이트.

        Parameters
        ----------
        robot_xy : (x, y)
            로봇(또는 센서) 위치 (월드 좌표).
        robot_yaw : float
            로봇 yaw [rad]. 레이의 절대 방향은 yaw + angles[i].
        angles : np.ndarray, shape (N,)
            각 레이의 상대 각도 [rad] (ex: FakeLidar.angles).
        dists : np.ndarray, shape (N,)
            각 레이의 측정 거리 [m]. hit 없으면 보통 max_range로 들어오게 설정.
        max_range : float
            센서 최대 range [m].
        eps_no_hit : float
            dist가 max_range에서 이 정도 이내면 "no-hit"으로 간주.
        """
        x_r, y_r = robot_xy
        N = len(angles)
        if dists.shape[0] != N:
            raise ValueError("angles와 dists 길이가 다릅니다.")

        for ang, dist in zip(angles, dists):
            d = float(dist)
            if d <= 0.0:
                continue

            # no-hit vs hit 판정
            if d >= max_range - eps_no_hit:
                hit = False
                d_eff = max_range
            else:
                hit = True
                d_eff = d

            # 월드 좌표에서 레이 끝점 계산
            th = robot_yaw + float(ang)
            ex = x_r + d_eff * math.cos(th)
            ey = y_r + d_eff * math.sin(th)

            self.update_ray_segment((x_r, y_r), (ex, ey), hit=hit)

    # ---------------- 시각화용 변환 ---------------- #

    def to_prob_grid(self) -> np.ndarray:
        """
        log-odds 맵을 확률 맵으로 변환 (0~1).
        p = 1 / (1 + exp(-l))
        """
        l = self.log_odds
        # overflow 방지를 위한 clipping
        l_clip = np.clip(l, -50.0, 50.0)
        return 1.0 / (1.0 + np.exp(-l_clip))

    def to_occupancy_grid(
        self,
        p_occ_th: float = 0.7,
        p_free_th: float = 0.3,
    ) -> np.ndarray:
        """
        확률 맵을 3단계 occupancy grid로 변환.

        값 정의:
        -1 : unknown (p_free_th <= p <= p_occ_th)
         0 : free
         1 : occupied
        """
        p = self.to_prob_grid()
        occ = np.full(p.shape, -1, dtype=np.int8)
        occ[p <= p_free_th] = 0
        occ[p >= p_occ_th] = 1
        return occ
