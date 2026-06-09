# src/core/skills.py
# ------------------------------------------------------------
# Skill Registry + 기본 스킬(원자 행동) 모음
#
# 목표:
# - LLM/상위 로직은 "스킬 이름 + 파라미터"만 선택
# - 실제 제어(휠속도/안전제한/종료판정)는 스킬 내부에서 고정
#
# 설계 원칙:
# - tick(ctx) 는 매 제어 루프마다 호출
# - 스킬은 상태를 가진다(진행/완료/실패)
# - 재계획/재초기화는 "필요할 때만" 외부에서 호출(또는 내부에서 명확한 트리거로만)
# ------------------------------------------------------------

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum, auto
from typing import Any, Callable, Dict, Optional, Tuple, Type, List

import math
import time

import pybullet as p

from .kinematics import v_omega_to_wheels
from .controllers import set_wheel_angular_group
from .tracking import clamp_omega, PurePursuit, OMEGA_CAP
from .planning import astar, simplify_path
from .behavior import Status

# =========================
# 공용 유틸
# =========================

def wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


def now_s() -> float:
    return time.time()



@dataclass # 데이터 묶음 클래스(변수 모음 클래스) -> 자동으로 init 만들어줌
class SkillContext:
    """
    스킬이 접근할 '고정된 세계' 인터페이스.
    - 여기 필드만 주면 어떤 상위(BT/LLM/명령큐)든 스킬을 동일하게 돌릴 수 있음.
    """
    robot: int
    left_joints: List[int]
    right_joints: List[int]
    dt: float

    # 상태 추정(오도메트리). 최소 x,y,th를 가진 객체면 됨.
    odom: Any

    # 선택: LiDAR/맵/기타 (스텝5~6에서 채워짐)
    lidar: Any = None
    grid: Any = None  # occupancy grid (0 free / 1 obstacle)
    grid_origin: Tuple[float, float] = (-2.0, 2.0)
    grid_res: float = 0.05

    # 모터 제한
    max_torque: float = 10.0

    # "전역" 블랙보드(상위가 공유하고 싶으면 사용)
    bb: Dict[str, Any] = field(default_factory=dict) # dict 매번 dataclass가 호출될때마다 새로 만들어야됨 -> default_factory 씀
`   # field(..) = dataclass에서 "필드 옵션"을 주는 함수

    def base_pose(self) -> Tuple[Tuple[float, float, float], float]:
        """가능하면 odom을 우선, 없으면 PyBullet base pose 사용."""
        if hasattr(self.odom, "x") and hasattr(self.odom, "y") and hasattr(self.odom, "th"):
            return (float(self.odom.x), float(self.odom.y), 0.0), float(self.odom.th)
        pos, orn = p.getBasePositionAndOrientation(self.robot)
        yaw = p.getEulerFromQuaternion(orn)[2]
        return pos, yaw


# =========================
# Skill Base + Registry
# =========================

class Skill:
    """
    모든 스킬의 베이스.
    - reset(): 스킬 시작 시 1회 호출 (혹은 최초 tick에서 lazy init)
    - tick(ctx): 매 제어 루프 호출, Status 반환
    """
   def __init__(self, **kwargs): # kwargs: 들어온 이름 = 값 매개변수여러개들을 모두 딕셔너리로 저장 -> params에 저장
        self._started = False
        self._t0: float = 0.0
        self.params = dict(kwargs)

    def reset(self) -> None:
        self._started = False
        self._t0 = 0.0

    def _start_if_needed(self) -> None:
        if not self._started:
            self._started = True
            self._t0 = now_s()

    def elapsed(self) -> float:
        if not self._started:
            return 0.0
        return now_s() - self._t0

    def tick(self, ctx: SkillContext) -> Status:
        raise NotImplementedError


class SkillRegistry:
    def __init__(self):
        self._types: Dict[str, Type[Skill]] = {} # Type[Skill]: Skill을 상속한 클래스 자체 타입 typing에 있는 타입 힌트

    def register(self, name: str) -> Callable[[Type[Skill]], Type[Skill]]:
        def deco(cls: Type[Skill]) -> Type[Skill]:
            if name in self._types:
                raise ValueError(f"Skill already registered: {name}")
            self._types[name] = cls
            cls.SKILL_NAME = name  # optional
            return cls
        return deco

    def create(self, name: str, **kwargs) -> Skill:
        if name not in self._types:
            raise KeyError(f"Unknown skill: {name}. Available={sorted(self._types.keys())}")
        return self._types[name](**kwargs)

    def available(self) -> List[str]:
        return sorted(self._types.keys())


REGISTRY = SkillRegistry()


# =========================
# 기본(원자) 스킬들
# =========================

@REGISTRY.register("Stop")
class Stop(Skill):
    """즉시 정지(휠 속도 0)."""
    def tick(self, ctx: SkillContext) -> Status:
        set_wheel_angular_group(
            ctx.robot, ctx.left_joints, ctx.right_joints,
            w_l=0.0, w_r=0.0, max_torque=ctx.max_torque
        )
        return Status.SUCCESS


@REGISTRY.register("Wait")
class Wait(Skill):
    """
    지정 시간 대기.
    params:
      seconds: float (default 1.0)
    """
    def tick(self, ctx: SkillContext) -> Status:
        self._start_if_needed()
        sec = float(self.params.get("seconds", 1.0))
        set_wheel_angular_group(ctx.robot, ctx.left_joints, ctx.right_joints, 0.0, 0.0, ctx.max_torque)
        return Status.SUCCESS if self.elapsed() >= sec else Status.RUNNING


@REGISTRY.register("Turn")
class Turn(Skill):
    """
    제자리 회전(상대 각도).
    params:
      dtheta: float [rad] (필수)  +면 CCW
      omega:  float [rad/s] (default pi/12, 내부에서 |omega|<=pi/8 캡)
      tol:    float [rad] (default 0.03)
      timeout: float [s] (default 8.0)
    """
    def tick(self, ctx: SkillContext) -> Status:
        self._start_if_needed()

        dtheta = float(self.params.get("dtheta", 0.0))
        omega_cmd = float(self.params.get("omega", math.pi / 12.0))
        tol = float(self.params.get("tol", 0.03))
        timeout = float(self.params.get("timeout", 8.0))

        if not hasattr(self, "_th0"):
            _, th = ctx.base_pose()
            self._th0 = float(th)
            self._target = wrap(self._th0 + dtheta)

        _, th = ctx.base_pose()
        err = wrap(self._target - float(th))

        if abs(err) <= tol:
            set_wheel_angular_group(ctx.robot, ctx.left_joints, ctx.right_joints, 0.0, 0.0, ctx.max_torque)
            return Status.SUCCESS

        if self.elapsed() > timeout:
            set_wheel_angular_group(ctx.robot, ctx.left_joints, ctx.right_joints, 0.0, 0.0, ctx.max_torque)
            return Status.FAILURE

        # 방향: 목표 쪽으로
        omega = math.copysign(abs(omega_cmd), err)
        omega = clamp_omega(omega)  # 반드시 |omega| <= pi/8

        w_l, w_r = v_omega_to_wheels(0.0, omega)
        set_wheel_angular_group(ctx.robot, ctx.left_joints, ctx.right_joints, w_l, w_r, ctx.max_torque)
        return Status.RUNNING


@REGISTRY.register("Move")
class Move(Skill):
    """
    직진 이동(상대 거리).
    params:
      dist: float [m] (필수) +면 전진, -면 후진
      v:    float [m/s] (default 0.2)
      tol:  float [m] (default 0.02)
      timeout: float [s] (default 10.0)
    """
    def tick(self, ctx: SkillContext) -> Status:
        self._start_if_needed()

        dist = float(self.params.get("dist", 0.0))
        v_cmd = float(self.params.get("v", 0.2))
        tol = float(self.params.get("tol", 0.02))
        timeout = float(self.params.get("timeout", 10.0))

        if not hasattr(self, "_x0"):
            pos, th = ctx.base_pose()
            self._x0 = float(pos[0])
            self._y0 = float(pos[1])
            self._th0 = float(th)

        pos, _ = ctx.base_pose()
        dx = float(pos[0]) - self._x0
        dy = float(pos[1]) - self._y0
        traveled = math.hypot(dx, dy)

        if traveled >= abs(dist) - tol:
            set_wheel_angular_group(ctx.robot, ctx.left_joints, ctx.right_joints, 0.0, 0.0, ctx.max_torque)
            return Status.SUCCESS

        if self.elapsed() > timeout:
            set_wheel_angular_group(ctx.robot, ctx.left_joints, ctx.right_joints, 0.0, 0.0, ctx.max_torque)
            return Status.FAILURE

        v = math.copysign(abs(v_cmd), dist)  # dist 부호에 따라 전/후진
        w_l, w_r = v_omega_to_wheels(v, 0.0)
        set_wheel_angular_group(ctx.robot, ctx.left_joints, ctx.right_joints, w_l, w_r, ctx.max_torque)
        return Status.RUNNING


# =========================
# 서비스 호출형 스킬들
# =========================

@REGISTRY.register("PlanPath")
class PlanPath(Skill):
    """
    A*로 경로를 한 번 계산해서 bb에 저장.
    params:
      goal_xy: (x,y) tuple (필수)
      grid_key: str (default "grid")  ctx.bb에서 grid를 꺼낼 키(또는 ctx.grid 사용)
      out_key: str (default "path")  저장 키
      simplify: bool (default True)
      inflate_radius: float|int (default 0)
      res/origin: 생략 시 ctx 값 사용
      timeout: float [s] (default 1.0)  (실패 판정용)
    """
    def tick(self, ctx: SkillContext) -> Status:
        self._start_if_needed()

        goal_xy = self.params.get("goal_xy", None)
        if goal_xy is None:
            return Status.FAILURE

        grid_key = str(self.params.get("grid_key", "grid"))
        out_key = str(self.params.get("out_key", "path"))
        do_simplify = bool(self.params.get("simplify", True))
        inflate_radius = self.params.get("inflate_radius", 0)

        grid = ctx.grid if ctx.grid is not None else ctx.bb.get(grid_key, None)
        if grid is None:
            return Status.FAILURE

        origin = tuple(self.params.get("origin", ctx.grid_origin))
        res = float(self.params.get("res", ctx.grid_res))

        pos, _ = ctx.base_pose()
        start_xy = (float(pos[0]), float(pos[1]))
        goal_xy = (float(goal_xy[0]), float(goal_xy[1]))

        try:
            path, info = astar(
                grid, start_xy, goal_xy,
                origin=origin, res=res,
                inflate_radius=inflate_radius
            )
        except Exception as e:
            ctx.bb["plan_error"] = str(e)
            return Status.FAILURE

        if not info.get("ok", False) or not path:
            ctx.bb[out_key] = []
            ctx.bb["plan_info"] = info
            return Status.FAILURE

        if do_simplify:
            path = simplify_path(path)

        # 저장(서비스 결과)
        ctx.bb[out_key] = path
        ctx.bb["plan_info"] = info
        ctx.bb["path_version"] = int(ctx.bb.get("path_version", 0)) + 1
        return Status.SUCCESS


@REGISTRY.register("FollowPath")
class FollowPath(Skill):
    """
    Pure Pursuit로 경로 추종.
    params:
      path_key: str (default "path")  ctx.bb[path_key]에서 경로를 가져옴
      lookahead: float (default 0.6)
      v_ref: float (default 0.25)
      goal_tol: float (default 0.08)
      timeout: float (default 30.0)
      stop_on_finish: bool (default True)
    """
    def tick(self, ctx: SkillContext) -> Status:
        self._start_if_needed()

        path_key = str(self.params.get("path_key", "path"))
        lookahead = float(self.params.get("lookahead", 0.6))
        v_ref = float(self.params.get("v_ref", 0.25))
        goal_tol = float(self.params.get("goal_tol", 0.08))
        timeout = float(self.params.get("timeout", 30.0))
        stop_on_finish = bool(self.params.get("stop_on_finish", True))

        path = ctx.bb.get(path_key, None)
        if not path:
            return Status.FAILURE

        # 컨트롤러는 "새 path"일 때만 재생성 (매틱 재초기화 금지)
        path_version = int(ctx.bb.get("path_version", 0))
        if (not hasattr(self, "_pp")) or (getattr(self, "_pp_version", None) != path_version):
            self._pp = PurePursuit(
                path=path,
                lookahead=lookahead,
                v_ref=v_ref,
                omega_max=OMEGA_CAP,
                goal_tol=goal_tol,
            )
            self._pp_version = path_version

        if self.elapsed() > timeout:
            set_wheel_angular_group(ctx.robot, ctx.left_joints, ctx.right_joints, 0.0, 0.0, ctx.max_torque)
            return Status.FAILURE

        pos, th = ctx.base_pose()
        v, omega, done = self._pp.compute_control(float(pos[0]), float(pos[1]), float(th))

        # 안전: omega 캡은 compute_control에서 걸지만, 2중으로 방어
        omega = clamp_omega(float(omega))

        if done:
            if stop_on_finish:
                set_wheel_angular_group(ctx.robot, ctx.left_joints, ctx.right_joints, 0.0, 0.0, ctx.max_torque)
            return Status.SUCCESS

        w_l, w_r = v_omega_to_wheels(float(v), omega)
        set_wheel_angular_group(ctx.robot, ctx.left_joints, ctx.right_joints, w_l, w_r, ctx.max_torque)
        return Status.RUNNING

