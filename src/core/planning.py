# src/core/planning.py
# ------------------------------------------------------------
# 2D occupancy grid(0=free, 1=obstacle)에서 A*로 최단 경로를 찾고,
# 월드 좌표계 (x, y) 경로로 변환해 주는 유틸 모듈.
#
# - inflate_obstacles : 장애물 팽창 (Inflation)
# - astar             : A* 경로계획 (grid -> world path)
# - simplify_path     : 거의 일직선인 점들 제거해서 waypoint 수 줄이기
# ------------------------------------------------------------

from __future__ import annotations # 타입 힌트에서 클래스를 타입 힌트로 쓸때 미리 정의 안되도 되게 해줌

import math
import heapq
from typing import Tuple, List, Dict, Optional # 타입 힌트 import for in 매개변수 정의

import numpy as np

Grid = np.ndarray  # (H, W), 0/1 int 배열


# ---------------- 좌표계 변환 유틸 ---------------- #

def world_to_grid(x: float, y: float,
                  origin: Tuple[float, float],
                  res: float) -> Tuple[int, int]:
    """
    월드 좌표(x,y)[m] -> grid 인덱스(ix, iy)
    grid[iy, ix] 형태로 접근한다고 가정.
    """
    ox, oy = origin
    ix = int(math.floor((x - ox) / res)) # floor = 버림으로 해야 실제 좌표를 grid로 바꿀때 정확히 들어감
    iy = int(math.floor((y - oy) / res))
    return ix, iy


def grid_to_world(ix: int, iy: int,
                  origin: Tuple[float, float],
                  res: float) -> Tuple[float, float]:
    """
    grid 인덱스(ix, iy) -> 월드 좌표(x,y)[m]
    셀 중심을 월드 좌표로 본다고 가정.
    """
    ox, oy = origin
    x = ox + (ix + 0.5) * res # +0.5 하는 이유 -> grid에서 실제 좌표로 반환할때 grid의 중심 좌표를 주기 위해서
    y = oy + (iy + 0.5) * res
    return x, y


# ---------------- 장애물 팽창(Inflation) ---------------- #

def inflate_obstacles(grid: Grid,
                      inflate_radius: float | int,
                      res: float) -> Grid:
    """
    장애물(1)을 주변으로 팽창시켜 '안전 마진'을 반영한 새로운 grid를 만든다.

    매개변수:
      grid          : (H,W) 0/1 배열 (0=free, 1=obstacle)
      inflate_radius:
         - float면 [m] 단위로 해석 → ceil(r / res) 셀 반경
         - int면 셀 단위 반경으로 직접 사용
      res           : grid 해상도 [m/cell]

    반환:
      inflated_grid : 원본과 같은 shape, 0/1 배열
    """
    grid = np.asarray(grid)
    H, W = grid.shape

    if inflate_radius is None or inflate_radius <= 0:
        # 팽창 없이 복사만
        return grid.copy()

    if isinstance(inflate_radius, float):
        r_cells = math.ceil(inflate_radius / res)
    else:
        r_cells = int(inflate_radius)

    if r_cells <= 0:
        return grid.copy()

    inflated = np.zeros_like(grid, dtype=grid.dtype)

    # 원 형태(유클리드 거리 <= r_cells)로 주변을 1로 찍기 위한 오프셋들
    offsets: List[Tuple[int, int]] = []
    r2 = r_cells * r_cells
    for dy in range(-r_cells, r_cells + 1):
        for dx in range(-r_cells, r_cells + 1):
            if dx * dx + dy * dy <= r2:
                offsets.append((dy, dx))

    # 모든 장애물 셀에 대해 주변 offset 위치들을 1로 설정
    obs_ys, obs_xs = np.where(grid != 0)
    for cy, cx in zip(obs_ys, obs_xs):
        for dy, dx in offsets:
            ny = cy + dy
            nx = cx + dx
            if 0 <= ny < H and 0 <= nx < W: # 범위 체크 + 그리드에서 0,0 은 왼족 위임(Top left) by 행렬의 구조
                inflated[ny, nx] = 1

    return inflated


# ---------------- 휴리스틱 함수 ---------------- #

def _heuristic(iy: int, ix: int,
               gy: int, gx: int,
               kind: str = "octile") -> float:
    """
    grid 기준 휴리스틱 h(n).

    kind:
      - 'manhattan' : |dx| + |dy|
      - 'euclid'    : sqrt(dx^2 + dy^2)
      - 'octile'    : 8-연결에 잘 맞는 휴리스틱
    """
    dy = abs(gy - iy)
    dx = abs(gx - ix)

    if kind == "manhattan":
        return dx + dy
    elif kind == "euclid":
        return math.hypot(dx, dy)
    elif kind == "octile":
        # 대각선 이동 허용 시 자주 쓰는 휴리스틱
        f = math.sqrt(2.0) - 1.0
        return (f * min(dx, dy)) + max(dx, dy)
    else:
        # 기본값은 euclid
        return math.hypot(dx, dy)


# ---------------- A* 본체 ---------------- #

def astar(grid: Grid,
          start_xy: Tuple[float, float],
          goal_xy: Tuple[float, float],
          *,
          origin: Tuple[float, float] = (-2.0, 2.0), # 나중에 그리드 사이즈 보고 직접 조정
          res: float = 0.05,
          conn: int = 8,
          w_diag: float = math.sqrt(2.0),
          heuristic: str = "octile",
          inflate_radius: float | int = 0,
          tie_break: bool = False,
          max_iter: Optional[int] = None
          ) -> Tuple[List[Tuple[float, float]], Dict]:
    """
    A*를 사용하여 2D grid에서 start → goal까지 경로를 찾는다.

    매개변수:
      grid          : (H,W) 0/1 배열 (0=free, 1=obstacle)
      start_xy      : 시작 월드 좌표 (x,y) [m]
      goal_xy       : 목표 월드 좌표 (x,y) [m]
      origin        : grid[0,0]의 월드 좌표 (x0, y0)
      res           : grid 해상도 [m/cell]
      conn          : 4 또는 8 (이웃 연결 개수)
      w_diag        : 대각선 이동 비용 (conn=8일 때 사용, 보통 sqrt(2))
      heuristic     : 'manhattan' | 'euclid' | 'octile'
      inflate_radius: 장애물 팽창 반경 (float[m] 또는 int[cells])
      tie_break     : f 동률일 때 goal 쪽을 선호하도록 미세 가중치 부여
      max_iter      : 최대 확장 횟수(안전장치). None이면 제한 없음.

    반환:
      path_world : [(x,y), ...]  # 월드 좌표 경로 (start~goal)
      info       : {
         'ok'       : bool   # 경로 찾음 여부
         'expanded' : int    # 확장한 노드 수
         'cost'     : float  # grid 단위 g값 (실제 길이는 cost*res) 최종 셀에서의 g값
         'path_len' : int    # 경로에 포함된 점 개수
      }
    """
    grid = np.asarray(grid)
    H, W = grid.shape

    # 1) 장애물 팽창
    if inflate_radius and inflate_radius > 0:
        occ = inflate_obstacles(grid, inflate_radius, res) 
    else:
        occ = grid

    # 2) 시작/목표를 grid 인덱스로 변환
    sx, sy = world_to_grid(*start_xy, origin=origin, res=res) # strat index
    gx, gy = world_to_grid(*goal_xy, origin=origin, res=res) # goal index

    def in_bounds(y: int, x: int) -> bool:
        return 0 <= y < H and 0 <= x < W

    # 3) 시작/목표 유효성 검사
    if not in_bounds(sy, sx) or not in_bounds(gy, gx):
        raise ValueError("coordinates not in bounds")
    if occ[sy, sx] != 0 or occ[gy, gx] != 0:
        # 시작이나 목표가 장애물/팽창 영역인 경우
        raise ValueError("origins or goals in obstacles")

    # 4) 이웃 오프셋 정의
    if conn == 4:
        neighbors = [(1, 0), (-1, 0), (0, 1), (0, -1)]
    elif conn == 8:
        neighbors = [
            (1, 0), (-1, 0), (0, 1), (0, -1),
            (1, 1), (1, -1), (-1, 1), (-1, -1),
        ]
    else:
        raise ValueError("conn must be 4 or 8")

    # 5) open list(우선순위 큐)와 기타 자료구조
    # heap 항목: (f, h, g, iy, ix)
    open_heap: List[Tuple[float, float, float, int, int]] = [] # 파이썬 힙큐는 첫번쨰 인덱스값부터 비교해서 정렬함 -> f먼저 비교 그다음 h로 자동 tie-break

    h0 = _heuristic(sy, sx, gy, gx, heuristic) # 첫 노드의 h값
    g0 = 0.0
    if tie_break:
        # goal 쪽으로 살짝 편향을 주기 위한 작은 값
        eps = 1e-4
        h0 *= (1.0 + eps)
    f0 = g0 + h0

    heapq.heappush(open_heap, (f0, h0, g0, sy, sx))

    g_score: Dict[Tuple[int, int], float] = {(sy, sx): 0.0} # Dict[Tuple[int, int], float] 이 부분이 타입 정의한거 = 뒤에가 값을 넣은거고
    parent: Dict[Tuple[int, int], Tuple[int, int]] = {} # key = chid, value = parent
    closed: set[Tuple[int, int]] = set() # 방문하고 f 값 확정된 집합

    expanded = 0

    # 6) A* 메인 루프
    while open_heap:
        f, h, g, iy, ix = heapq.heappop(open_heap)

        if (iy, ix) in closed:
            continue
        closed.add((iy, ix))
        expanded += 1

        # 목표 도달
        if (iy, ix) == (gy, gx):
            # 경로 복원
            path_cells: List[Tuple[int, int]] = [(iy, ix)]
            cur = (iy, ix)
            while cur in parent:
                cur = parent[cur]
                path_cells.append(cur)
            path_cells.reverse()

            # 월드 좌표로 변환
            path_world = [
                grid_to_world(ix=ix_, iy=iy_, origin=origin, res=res)
                for (iy_, ix_) in path_cells # 리스트 컴프리헨션 문법 --> path_ceils 안의 모든 값을 gird-to_world 적용시킨 후 path_world에 추가
            ]
            cost = g_score[(iy, ix)]
            info = {
                'ok': True,
                'expanded': expanded,
                'cost': cost,
                'path_len': len(path_world),
            }
            return path_world, info

        if max_iter is not None and expanded >= max_iter:
            break

        # 이웃 확장
        for dy, dx in neighbors:
            ny = iy + dy
            nx = ix + dx
            if not in_bounds(ny, nx):
                continue
            if occ[ny, nx] != 0:
                # 장애물/팽창영역인 셀은 통과 불가
                continue

            # 이동 비용
            if dx == 0 or dy == 0:
                step_cost = 1.0  # 상하좌우
            else:
                step_cost = w_diag  # 대각선

            tentative_g = g + step_cost

            prev_g = g_score.get((ny, nx), math.inf)
            if tentative_g >= prev_g:
                continue  # 더 나쁜 경로면 스킵

            g_score[(ny, nx)] = tentative_g
            parent[(ny, nx)] = (iy, ix)

            h_new = _heuristic(ny, nx, gy, gx, heuristic)
            if tie_break:
                eps = 1e-4
                h_new *= (1.0 + eps)
            f_new = tentative_g + h_new

            heapq.heappush(open_heap, (f_new, h_new, tentative_g, ny, nx))

    # 여기까지 오면 실패
    return [], {'ok': False, 'expanded': expanded, 'cost': math.inf, 'path_len': 0} 
    # 1. open heap 다 비웠는데도 goal에 못 간 경우 = 장애물 팽창에 의해 길 막힘 or 섬처럼 나뉘어짐


# ---------------- 경로 단순화 ---------------- #

def simplify_path(path: List[Tuple[float, float]],
                  eps: float = 1e-6) -> List[Tuple[float, float]]:
    """
    연속된 세 점이 거의 일직선이면 중간 점을 제거해서
    불필요한 waypoint를 줄이는 간단한 단순화.

    eps: collinearity 판정 허용 오차 (0에 가까울수록 엄격)
    """
    if len(path) <= 2:
        return path

    simplified: List[Tuple[float, float]] = [path[0]]

    for i in range(1, len(path) - 1):
        x0, y0 = simplified[-1]
        x1, y1 = path[i]
        x2, y2 = path[i + 1]

        # 벡터 v1 = p1 - p0, v2 = p2 - p0
        vx1, vy1 = x1 - x0, y1 - y0
        vx2, vy2 = x2 - x0, y2 - y0

        # 2D cross product의 절댓값 = 평행사변형 넓이(coliner 하면 0됨 넓이)
        cross = abs(vx1 * vy2 - vy1 * vx2) 

        if cross > eps:
            # 너무 일직선이 아니면 중간 점 유지
            simplified.append((x1, y1))
        else:
            # 거의 일직선이면 (x1,y1)은 건너뜀
            pass

    simplified.append(path[-1])
    return simplified
