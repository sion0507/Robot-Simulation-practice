# src/core/commands.py
# Step8: Command parsing + queue + executor (diff-drive)
#
# 설계 포인트
# - 문자열 스크립트 -> 원자 명령(Command) 리스트로 파싱
# - 매 control tick마다 현재 명령을 진행시키며 (v, omega) 출력
# - 완료 판정/타임아웃/간단 복구(recover) 포함
# - 어떤 경우에도 |omega| <= pi/8 준수

from __future__ import annotations

from dataclasses import dataclass, field
from typing import List, Optional, Tuple, Callable, Dict, Any
import math
import time


# -------------------------
# Utils
# -------------------------

OMEGA_CAP = math.pi / 8  # 반드시 넘지 않기

def wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi

def clamp(x: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, x))

def clamp_omega(omega: float) -> float:
    return clamp(omega, -OMEGA_CAP, OMEGA_CAP)

def hypot2(dx: float, dy: float) -> float:
    return math.hypot(dx, dy)


# -------------------------
# Command model
# -------------------------

@dataclass
class Command:
    # kind: "FWD" | "BACK" | "TURN" | "WAIT" | "STOP"
    kind: str
    value: float = 0.0            # meters / degrees / seconds (kind에 따라 해석)
    timeout_s: float = 5.0        # 명령별 기본 타임아웃
    note: str = ""                # 디버깅용

    # runtime fields
    started: bool = False
    t_start: float = 0.0
    start_pose: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    retries: int = 0
    max_retries: int = 1

    def reset_runtime(self) -> None:
        self.started = False
        self.t_start = 0.0
        self.start_pose = (0.0, 0.0, 0.0)


# -------------------------
# Parsing
# -------------------------

def _normalize_script(text: str) -> str:
    # 구분자 통일: "→", ",", "\n" 등을 ';'로
    s = text.strip()
    for ch in ["→", "->", ",", "\n", "\t", "|"]:
        s = s.replace(ch, ";")
    # 중복 세미콜론 정리
    while ";;" in s:
        s = s.replace(";;", ";")
    return s

def _tokenize(text: str) -> List[str]:
    s = _normalize_script(text)
    parts = [p.strip() for p in s.split(";")]
    return [p for p in parts if p] # strip으로 인해 빈 문자열이 된 것 제거 -> 에러 및 지연 방지

def _parse_number(tok: str) -> float:
    # "0.4m", "90deg", "1.0s" 같은 거에서 소문자화 + 뒤에 단위 뗴어내고 숫자만 남김
    t = tok.strip().lower()
    for suf in ["m", "deg", "°", "s"]:
        if t.endswith(suf):
            t = t[: -len(suf)].strip()
            break
    return float(t)

def parse_script(text: str) -> List[Command]:
    """
    지원 예시:
      - FWD 0.4
      - BACK 0.2
      - TURN +90   (deg)
      - WAIT 1.0   (sec)
      - STOP

    한국어 alias(최소):
      - 앞/전진 0.4, 뒤/후진 0.2
      - 우회전 90, 좌회전 90  (TURN -90 / +90 로 매핑: +는 CCW)
      - 정지, 대기 1.0
    """
    items = _tokenize(text)
    out: List[Command] = []

    # 명령어 alias
    # TURN: +는 CCW(좌회전), -는 CW(우회전)
    aliases = {
        "FWD": ["FWD", "FORWARD", "GO", "AHEAD", "앞", "전진"],
        "BACK": ["BACK", "BACKWARD", "REVERSE", "뒤", "후진"],
        "TURN": ["TURN", "ROT", "ROTATE", "회전", "턴"],
        "WAIT": ["WAIT", "PAUSE", "대기"],
        "STOP": ["STOP", "HALT", "정지"],
        "LEFT": ["LEFT", "좌", "좌회전"],
        "RIGHT": ["RIGHT", "우", "우회전"],
    }

    def match_kind(word: str) -> Optional[str]:
        w = word.strip().upper()
        # exact
        for k, vs in aliases.items(): # aliases가 dict 형태로 되어있기 때문에 key, values 형태로 받음
            if any(w == v.upper() for v in vs):
                return k # 단어가 밸류들중 하나하고만 같으면 그 대표 명령어를 리턴
        return None

    for raw in items:
        if not raw:
            continue
        parts = raw.split()
        head = parts[0]
        k = match_kind(head)

        # "앞0.4" 같이 붙여쓴 케이스 처리
        if k is None:
            # 앞0.4 / 뒤0.2 / 우90 / 좌90 / 대기1
            # 문자열에서 앞/뒤/우/좌/대기/정지 등을 prefix로 검사
            lowered = raw.strip()
            prefixes = ["앞", "전진", "뒤", "후진", "우회전", "좌회전", "우", "좌", "대기", "정지"]
            found = None
            for pf in prefixes:
                if lowered.startswith(pf):
                    found = pf
                    tail = lowered[len(pf):].strip()
                    k2 = match_kind(pf)
                    k = k2
                    parts = [pf] + ([tail] if tail else [])
                    break
            if found is None:
                raise ValueError(f"Unknown command: '{raw}'")

        k = k or "UNKNOWN"

        if k == "STOP":
            out.append(Command(kind="STOP", value=0.0, timeout_s=1.0, note=raw))
            continue

        if k == "WAIT":
            if len(parts) < 2:
                raise ValueError(f"WAIT needs seconds: '{raw}'")
            sec = _parse_number(parts[1])
            out.append(Command(kind="WAIT", value=sec, timeout_s=max(1.0, sec + 1.0), note=raw))
            continue

        # LEFT/RIGHT는 TURN으로 변환
        if k in ("LEFT", "RIGHT"):
            if len(parts) < 2:
                raise ValueError(f"{k} needs degrees: '{raw}'")
            deg = _parse_number(parts[1])
            if k == "LEFT":
                signed = +abs(deg)   # CCW
            else:
                signed = -abs(deg)   # CW
            out.append(Command(kind="TURN", value=signed, timeout_s=max(2.0, abs(deg) / 45.0 * 3.0), note=raw))
            continue

        if k in ("FWD", "BACK"):
            if len(parts) < 2:
                raise ValueError(f"{k} needs meters: '{raw}'")
            meters = _parse_number(parts[1])
            if meters < 0:
                meters = abs(meters)
            kind = "FWD" if k == "FWD" else "BACK"
            # 거리 기반: 0.5m면 기본 6~8초 정도 넉넉히
            out.append(Command(kind=kind, value=meters, timeout_s=max(3.0, meters / 0.15 * 2.0 + 2.0), note=raw))
            continue

        if k == "TURN":
            if len(parts) < 2:
                raise ValueError(f"TURN needs degrees: '{raw}'")
            deg = _parse_number(parts[1])
            out.append(Command(kind="TURN", value=deg, timeout_s=max(2.0, abs(deg) / 45.0 * 3.0), note=raw))
            continue

        raise ValueError(f"Unknown/unsupported command by Class Command: '{raw}'")

    return out


# -------------------------
# Executor
# -------------------------

@dataclass # 클래스를 데이터 구조체처럼 쓸때
class ExecConfig:
    # 기본 주행 속도(실험에서 안정적으로 시작하는 값)
    v_nom: float = 0.25                  # m/s
    v_min: float = 0.08                 # 목표 근처 감속 하한
    omega_k: float = 2.0                # 남은 각도 비례 제어 계수
    dist_slowdown: float = 0.18         # 남은 거리 이하면 감속
    ang_slowdown_deg: float = 35.0      # 남은 각도 이하면 감속
    tol_dist: float = 0.04              # m
    tol_ang_deg: float = 3.0            # deg
    safety_stop_m: float = 0.25         # LiDAR 전방 안전정지 기준
    safety_enabled: bool = True

    # recover 정책
    recover_enabled: bool = True
    recover_back_m: float = 0.10
    recover_turn_deg: float = 20.0
    recover_stop_s: float = 0.25

@dataclass # 클래스를 데이터 구조체처럼 쓸때
class ExecStatus:
    active: Optional[Command] = None
    queue_len: int = 0
    event: str = ""  # "RUN" | "DONE" | "TIMEOUT" | "RECOVER" | "IDLE" | "SAFETY_STOP"


class CommandQueue:
    def __init__(self, cfg: Optional[ExecConfig] = None):
        self.cfg = cfg or ExecConfig()
        self.q: List[Command] = []
        self._recover_buffer: List[Command] = []  # timeout 시 원래 명령 큐 앞에 삽입해서 시도할 복구 명령들
        self._active: Optional[Command] = None

    def clear(self) -> None:
        self.q.clear()
        self._recover_buffer.clear() # list 자체 메서드 clear()
        self._active = None  # 진행 중 명령도 초기화

    def enqueue(self, cmd: Command) -> None:
        self.q.append(cmd)

    def enqueue_many(self, cmds: List[Command]) -> None:
        self.q.extend(cmds)

    def enqueue_script(self, text: str) -> None:
        self.enqueue_many(parse_script(text))

    def _pop_next(self) -> Optional[Command]:
        if self._recover_buffer:
            return self._recover_buffer.pop(0)
        if not self.q:
            return None
        return self.q.pop(0)

    def _push_front(self, cmds: List[Command]) -> None:
        # recover buffer의 맨 앞에 넣기
        self._recover_buffer = cmds + self._recover_buffer

    def is_empty(self) -> bool:
        return (not self.q) and (not self._recover_buffer)

    def tick(
        self,
        now_s: float,
        pose: Tuple[float, float, float],
        front_dist: Optional[float] = None,
    ) -> Tuple[float, float, ExecStatus]:
        """
        입력:
          - now_s: 현재 시간(예: time.time() 또는 시뮬레이션 경과시간)
          - pose: (x, y, yaw)  (오도메트리 or GT 어느 쪽이든 OK)
          - front_dist: 전방 장애물 거리 (없으면 safety 무시)

        출력:
          - v, omega (diff-drive reference)
          - status (디버깅/로깅용)
        """
        st = ExecStatus(queue_len=len(self.q) + len(self._recover_buffer))

        # 현재 active가 없으면 다음을 꺼내서 시작
        if self._active is None:
            self._active = self._pop_next()

        cmd: Optional[Command] = self._active
        st.active = cmd

        if cmd is None:
            st.event = "IDLE"
            return 0.0, 0.0, st

        # start init
        if not cmd.started:
            cmd.started = True
            cmd.t_start = now_s
            cmd.start_pose = pose

        # safety stop: FWD에서만 강제(원하면 BACK도 적용 가능)
        if self.cfg.safety_enabled and front_dist is not None:
            if cmd.kind == "FWD" and front_dist < self.cfg.safety_stop_m:
                # 여기서는 "명령을 완료 처리"하지 않고, 정지만 시킴
                # (원하면 TIMEOUT처럼 FAIL 처리도 가능)
                st.event = "SAFETY_STOP"
                return 0.0, 0.0, st

        # timeout check
        if (now_s - cmd.t_start) > cmd.timeout_s:
            st.event = "TIMEOUT"
            self._active = None  # 다음 tick에서 새 active 선택
            # recover
            if self.cfg.recover_enabled and cmd.retries < cmd.max_retries:
                cmd.retries += 1
                cmd.reset_runtime()
                # recover sequence: STOP -> BACK -> TURN -> (원래 cmd 재시도)
                seq = [
                    Command("STOP", 0.0, timeout_s=max(1.0, self.cfg.recover_stop_s + 0.5), note="RECOVER_STOP"),
                    Command("WAIT", self.cfg.recover_stop_s, timeout_s=max(1.0, self.cfg.recover_stop_s + 0.5), note="RECOVER_WAIT"),
                    Command("BACK", self.cfg.recover_back_m, timeout_s=3.0, note="RECOVER_BACK"),
                    Command("TURN", self.cfg.recover_turn_deg, timeout_s=3.0, note="RECOVER_TURN"),
                    cmd,  # 재시도
                ]
                self._push_front(seq)
                st.event = "RECOVER"
            return 0.0, 0.0, st

        # command control
        x, y, th = pose
        x0, y0, th0 = cmd.start_pose

        if cmd.kind in ("FWD", "BACK"):
            target = cmd.value
            dist = hypot2(x - x0, y - y0)
            remain = max(0.0, target - dist)

            # 완료
            if dist >= (target - self.cfg.tol_dist):
                st.event = "DONE"
                self._active = None
                return 0.0, 0.0, st

            # 감속 프로파일
            v = self.cfg.v_nom
            if remain < self.cfg.dist_slowdown:
                # remain -> 0 에서 v_min까지 줄이기
                alpha = remain / max(1e-6, self.cfg.dist_slowdown)
                v = self.cfg.v_min + (self.cfg.v_nom - self.cfg.v_min) * alpha

            if cmd.kind == "BACK":
                v = -abs(v)
            else:
                v = abs(v)

            st.event = "RUN"
            return v, 0.0, st

        if cmd.kind == "TURN":
            target_deg = cmd.value
            target = math.radians(target_deg)
            dth = wrap(th - th0)
            remain = wrap(target - dth)

            # 완료 (부호 고려 없이 크기 기준)
            if abs(dth) >= (abs(target) - math.radians(self.cfg.tol_ang_deg)):
                st.event = "DONE"
                self._active = None
                return 0.0, 0.0, st

            # 감속: 남은 각도 작아질수록 omega 줄이기
            slow_rad = math.radians(self.cfg.ang_slowdown_deg)
            omega = self.cfg.omega_k * remain  # P 제어
            if abs(remain) < slow_rad:
                # P 그대로 두되, cap으로 자연 감속. (필요하면 추가로 gain 줄여도 됨)
                pass

            omega = clamp_omega(omega)
            st.event = "RUN"
            return 0.0, omega, st

        if cmd.kind == "WAIT":
            if (now_s - cmd.t_start) >= cmd.value:
                st.event = "DONE"
                self._active = None
                return 0.0, 0.0, st
            st.event = "RUN"
            return 0.0, 0.0, st

        if cmd.kind == "STOP":
            # STOP은 즉시 완료 처리
            st.event = "DONE"
            self._active = None
            return 0.0, 0.0, st

        # fallback
        st.event = "RUN"
        return 0.0, 0.0, st



