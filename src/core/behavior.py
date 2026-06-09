"""
Behavior Tree (BT) 코어 구현.

이 파일은 step7(Behavior Layer)에서 사용할 BT 실행 엔진(트리 평가/상태 전파/디버깅 트레이스)을 제공한다.

핵심 규약
---------
- 모든 노드는 tick(bb, now) 호출마다 Status 중 하나를 반환해야 한다.
  - SUCCESS: 해당 노드(행동/조건)가 "완료"되었음
  - FAILURE: 해당 노드(행동/조건)가 "불가능/실패"임
  - RUNNING: 해당 노드가 "진행 중"이며 다음 tick에서 계속되어야 함
- blackboard(bb)는 노드들이 공용으로 읽고 쓰는 상태 저장소다.
  - dict 형태도 가능하고, 속성 접근 가능한 객체(dataclass 등)도 가능하도록 bb_get/bb_set을 제공한다.
- preemption(선점): 이전 tick에서 RUNNING이던 가지가 다음 tick에서 다른 가지로 바뀌면,
  이전 가지의 내부 상태(타이머 등)를 reset()으로 정리할 수 있어야 한다.

사용 예(개념)
------------
- bb = {} 또는 dataclass 인스턴스
- root = Selector([...])
- tree = BehaviorTree(root)
- 매 CONTROL_DT마다:
    - 센서값을 bb에 업데이트
    - tree.tick(bb, now)
    - bb에 기록된 cmd_v/cmd_w 등을 안전게이트에서 클램프 후 로봇에 적용
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum, auto
from typing import Any, Optional

# Enum은 상태를 문자열/숫자 대신 안전한 상수 집합으로 만듦
# auto()는 각 항목에 들어갈 값(내부 숫자)을 자동으로 채워주는 함수
# 실제로 쓰이는 숫자 x 그냥 숫자 관리 없앨려고 쓰는거 상태 그 자체에 집중하라고


# ─────────────────────────────────────────────────────────────────────
# Blackboard 접근 헬퍼
# ─────────────────────────────────────────────────────────────────────
def bb_get(bb: Any, key: str, default: Any = None) -> Any:
    """
    blackboard에서 값을 읽는다.

    bb는 dict 또는 속성 접근 가능한 객체를 지원한다.

    Parameters
    ----------
    bb : Any
        블랙보드. dict 또는 dataclass/객체.
    key : str
        읽을 키(또는 속성명).
    default : Any
        값이 없을 때 반환할 기본값.

    Returns
    -------
    Any
        bb[key] 또는 getattr(bb, key). 없으면 default.
    """
    if bb is None:
        return default
    if isinstance(bb, dict):
        return bb.get(key, default)
    return getattr(bb, key, default)


def bb_set(bb: Any, key: str, value: Any) -> None:
    """
    blackboard에 값을 기록한다.

    Parameters
    ----------
    bb : Any
        블랙보드. dict 또는 dataclass/객체.
    key : str
        쓸 키(또는 속성명).
    value : Any
        저장할 값.

    Notes
    -----
    bb가 dict이면 bb[key]로 저장하고,
    객체이면 setattr(bb, key, value)로 저장한다.
    """
    if bb is None:
        return
    if isinstance(bb, dict):
        bb[key] = value
    else:
        setattr(bb, key, value)


# ─────────────────────────────────────────────────────────────────────
# Status / Trace
# ─────────────────────────────────────────────────────────────────────
class Status(Enum):
    """
    BT 노드가 tick마다 반환하는 실행 상태.

    SUCCESS/FAILURE/RUNNING의 3가지만 사용한다.
    문자열로 처리하면 오타/혼용 버그가 조용히 들어오기 쉬우므로 Enum을 사용한다.
    """

    SUCCESS = auto()
    FAILURE = auto()
    RUNNING = auto()


@dataclass  # @dataclass = __init__, __repr__ 생성자, 출력문을 자동으로 만들어주는 장치
class TraceEvent:  # 각 노드에서 어떤 결과를 냈는지 변수 담기용 클래스
    """
    디버깅용 tick 트레이스 이벤트(한 tick에서 "어떤 노드가 어떤 결과를 냈는지" 기록).

    Attributes
    ----------
    depth : int
        트리 깊이(루트=0). 출력 시 들여쓰기에 사용.
    node : str
        노드 이름.
    status : Status
        해당 노드의 tick 결과.
    """

    depth: int
    node: str
    status: Status


# ─────────────────────────────────────────────────────────────────────
# 내부 호출 헬퍼
# ─────────────────────────────────────────────────────────────────────
def _call(fn, bb, now):
    """
    fn을 (bb, now) 또는 (bb)로 호출할 수 있게 해주는 편의 함수.

    Parameters
    ----------
    fn : callable
        predicate/behavior 함수.
        - fn(bb, now) 형태 또는 fn(bb) 형태를 지원.
    bb : Any
        blackboard.
    now : float
        현재 시각(초). 시뮬레이션 시간 또는 wall time 등.

    Returns
    -------
    Any
        fn의 반환값.

    Notes
    -----
    이게 TypeError를 이용해 시그니처를 추정하는 방식이라,
    fn 내부에서 TypeError가 발생해도 (bb)로 재호출될 수 있다.
    프로젝트 규모에선 충분하지만, 더 엄격히 하고 싶으면 inspect.signature(함수가 몇개의 인자 받는지 확인하는 함수)로
    분기하는 방식이 더 안전하다.
    """
    try:
        return fn(bb, now)
    except TypeError:  # now 못받는 걸로 인식하고 fn(bb) 호출
        return fn(bb)


# ─────────────────────────────────────────────────────────────────────
# Node / Tree
# ─────────────────────────────────────────────────────────────────────
class Node:
    """
    BT 노드의 공통 베이스 클래스.

    주요 역할
    ---------
    - tick(): 자식/리프의 실제 동작(_do_tick)을 호출하고, 트레이스를 남긴다.
    - reset(): 선점(preemption) 또는 재시작 시 내부 상태 초기화에 사용한다.

    Parameters
    ----------
    name : str | None
        디버깅/로그에 표시될 이름. None이면 클래스명 사용.
    """

    def __init__(self, name: Optional[str] = None):  # Optional[str] = None: 없어도 되면 None
        self.name = name or self.__class__.__name__
        self.parent: Optional[Node] = None  # Node 타입이거나 없으면 None일 수 있다

    def reset(self, bb=None) -> None:
        """
        노드 내부 상태를 초기화한다.

        Notes
        -----
        - leaf(Action/Decorator)가 타이머/카운터/목표값 등을 들고 있다면 여기서 리셋한다.
        - Composite는 자식들의 reset도 함께 호출하는 것이 일반적이다.
        - 이 구현에서는 reset(bb)를 "선점/재시도/완료 후 정리"에 활용한다.
        """
        pass  # 노드마다 리셋할 것이 다르므로 서브클래스에서 구현(기본은 no-op)

    def tick(self, bb, now, depth: int = 0) -> Status:
        """
        노드를 한 번 평가/실행한다.

        Parameters
        ----------
        bb : Any
            blackboard. dict 또는 객체.
        now : float
            현재 시간(초).
        depth : int
            디버깅 트레이스용 깊이. 보통 트리 내부 호출에서만 증가시킨다.

        Returns
        -------
        Status
            SUCCESS/FAILURE/RUNNING 중 하나.

        Notes
        -----
        - 트레이스는 bb['_bt_trace'] 또는 bb._bt_trace에 list로 누적된다.
        - 트레이스가 없다면 기록하지 않는다(오버헤드 최소화).
        """
        status = self._do_tick(bb, now, depth)  # 실제 동작 틱 호출

        trace = bb_get(bb, "_bt_trace", None)
        if trace is not None:
            trace.append(TraceEvent(depth=depth, node=self.name, status=status))
        return status

    def _do_tick(self, bb, now, depth: int) -> Status:
        """
        실제 동작 구현부(서브클래스에서 구현).

        Notes
        -----
        Node.tick()은 공통 로깅/트레이싱을 처리하고,
        여기서는 "노드 의미(Sequence/Selector/Action 등)"만 구현한다.
        """
        raise NotImplementedError  # 서브클래스에서 오버라이드 필요


class BehaviorTree:
    """
    BT 실행기(루트 노드를 가지고 매 tick마다 전체 트리를 평가).

    Parameters
    ----------
    root : Node
        루트 노드.
    enable_trace : bool
        True면 매 tick마다 bb에 트레이스 리스트를 생성하고 기록한다.
    """

    def __init__(self, root: Node, *, enable_trace: bool = True):
        self.root = root
        self.enable_trace = enable_trace

    def reset(self, bb=None) -> None:
        """
        트리 전체를 리셋한다(루트부터 reset 호출).

        Notes
        -----
        - 시나리오를 다시 시작하거나, 강제로 상태를 초기화하고 싶을 때 사용.
        """
        self.root.reset(bb)

    def tick(self, bb, now) -> Status:
        """
        트리 전체를 한 번 tick 한다.

        Parameters
        ----------
        bb : Any
            blackboard.
        now : float
            현재 시간(초).

        Returns
        -------
        Status
            root의 상태.

        Side Effects
        ------------
        - enable_trace=True이면 bb에 '_bt_trace' 리스트가 생성/덮어쓰기된다.
        - bb에 'bt_status'로 최종 상태를 기록한다(로그/디버깅 편의).
        """
        if self.enable_trace:
            bb_set(bb, "_bt_trace", [])  # 이번 tick의 트레이스 초기화

        status = self.root.tick(bb, now, 0)
        bb_set(bb, "bt_status", status)
        return status


# ─────────────────────────────────────────────────────────────────────
# Leaf nodes
# ─────────────────────────────────────────────────────────────────────
class Condition(Node):
    """
    조건 노드: predicate(bb[, now])를 평가해서 SUCCESS/FAILURE를 반환한다.

    Parameters
    ----------
    predicate : callable
        - predicate(bb) 또는 predicate(bb, now)
        - True면 SUCCESS, False면 FAILURE
    name : str | None
        노드 이름. None이면 predicate.__name__ 사용.
    """

    def __init__(self, predicate, name: Optional[str] = None):  # predicate = 조건 검사 함수
        super().__init__(name or getattr(predicate, "__name__", "Condition"))
        self.predicate = predicate

    def _do_tick(self, bb, now, depth: int) -> Status:
        ok = bool(_call(self.predicate, bb, now))
        return Status.SUCCESS if ok else Status.FAILURE


class Action(Node):
    """
    행동 노드: fn(bb[, now])를 실행하고 Status를 반환한다.

    Parameters
    ----------
    fn : callable
        - fn(bb) 또는 fn(bb, now)
        - 반드시 Status를 반환해야 한다.
    name : str | None
        노드 이름. None이면 fn.__name__ 사용.

    Notes
    -----
    - Action은 보통 blackboard에 cmd_v/cmd_w 같은 "희망 출력"을 기록하고,
      실제 로봇 적용은 별도의 안전 게이트에서 수행하는 방식이 안정적이다. (출력을 기록하는 건 fn 역할)
    """

    def __init__(self, fn, name: Optional[str] = None):
        super().__init__(name or getattr(fn, "__name__", "Action"))
        self.fn = fn

    def _do_tick(self, bb, now, depth: int) -> Status:
        st = _call(self.fn, bb, now)
        if not isinstance(st, Status):
            raise TypeError(f"Action '{self.name}' must return Status, got {type(st)}")
        return st


# ─────────────────────────────────────────────────────────────────────
# Composites
# ─────────────────────────────────────────────────────────────────────
class Composite(Node):
    """
    Composite 노드 베이스(자식 노드들을 순서/우선순위 규칙으로 평가).

    Parameters
    ----------
    children : list[Node] | None
        초기 자식 리스트.
    name : str | None
        노드 이름.
    memory : bool
        True  -> "기억형": 이전에 RUNNING이던 자식 인덱스부터 이어서 평가(상태 기계처럼 동작)
        False -> "반응형(reactive)": 매 tick마다 앞에서부터 다시 평가(서비스/안전 로봇에 유리)

    Attributes
    ----------
    children : list[Node]
        자식 노드 목록.
    _running_idx : int | None
        이전 tick에서 RUNNING을 반환한 자식의 인덱스.
        preemption(선점) 감지/정리에 사용된다.
    """

    def __init__(self, children=None, name: Optional[str] = None, *, memory: bool = False):
        super().__init__(name)
        self.children: list[Node] = []
        self.memory = memory
        self._running_idx: Optional[int] = None

        if children:
            for ch in children:
                self.add(ch)

    def add(self, child: Node) -> "Composite":
        """
        자식을 추가한다.

        Notes
        -----
        - parent 포인터를 설정해 트리 구조를 만든다.
        """
        child.parent = self
        self.children.append(child)
        return self

    def reset(self, bb=None) -> None:
        """
        composite 및 자식들의 내부 상태를 리셋한다.

        Notes
        -----
        - _running_idx를 None으로 초기화.
        - 모든 자식에게 reset을 전달.
        """
        self._running_idx = None
        for ch in self.children:
            ch.reset(bb)

    def _preempt_if_needed(self, bb, new_running_idx: Optional[int]) -> None:
        """
        RUNNING 자식이 바뀌는 경우(선점) 이전 RUNNING 서브트리를 reset한다.

        Parameters
        ----------
        new_running_idx : int | None
            이번 tick에서 RUNNING이 된 자식 인덱스.
            - None이면 이번 tick에 RUNNING이 없음을 의미(완료/실패).

        Notes
        -----
        예) 이전 tick: child[2]가 RUNNING
            이번 tick: child[0]가 RUNNING 또는 SUCCESS/FAILURE로 종료
        -> child[2]는 더 이상 실행되지 않으므로 내부 타이머/누적값을 reset 해두는 게 안전하다.
        """
        if self._running_idx is not None and self._running_idx != new_running_idx:
            self.children[self._running_idx].reset(bb)
        self._running_idx = new_running_idx


class Sequence(Composite):
    """
    Sequence(순차 실행) 노드.

    동작 규칙
    ---------
    - 자식들을 왼쪽부터 차례로 tick 한다.
    - 어떤 자식이 FAILURE를 반환하면 즉시 FAILURE.
    - 어떤 자식이 RUNNING을 반환하면 즉시 RUNNING(그 지점에서 멈춤).
    - 모든 자식이 SUCCESS면 SUCCESS.

    memory 옵션
    -----------
    - memory=False(기본): 매 tick마다 0번 자식부터 다시 평가(reactive).
    - memory=True: 이전 RUNNING이던 지점부터 이어서 평가.
    """

    def _do_tick(self, bb, now, depth: int) -> Status:
        if not self.children:
            self._preempt_if_needed(bb, None)
            return Status.SUCCESS

        start = self._running_idx if (self.memory and self._running_idx is not None) else 0

        for i in range(start, len(self.children)):
            st = self.children[i].tick(bb, now, depth + 1)

            if st == Status.SUCCESS:
                continue

            if st == Status.RUNNING:
                self._preempt_if_needed(bb, i)
                return Status.RUNNING

            # FAILURE
            self._preempt_if_needed(bb, None)

            for ch in self.children:
                ch.reset(bb)

            return Status.FAILURE

        # all SUCCESS
        self._preempt_if_needed(bb, None)
        for ch in self.children:
            ch.reset(bb)
        return Status.SUCCESS


class Selector(Composite):
    """
    Selector(Fallback, 대안 선택) 노드.

    동작 규칙
    ---------
    - 자식들을 왼쪽부터 차례로 tick 한다.
    - 어떤 자식이 SUCCESS를 반환하면 즉시 SUCCESS.
    - 어떤 자식이 RUNNING을 반환하면 즉시 RUNNING(그 지점에서 멈춤).
    - 모든 자식이 FAILURE면 FAILURE.
    """

    def _do_tick(self, bb, now, depth: int) -> Status:
        if not self.children:
            self._preempt_if_needed(bb, None)
            return Status.FAILURE

        start = self._running_idx if (self.memory and self._running_idx is not None) else 0

        for i in range(start, len(self.children)):
            st = self.children[i].tick(bb, now, depth + 1)

            if st == Status.FAILURE:
                continue

            if st == Status.RUNNING:
                self._preempt_if_needed(bb, i)
                return Status.RUNNING

            # SUCCESS
            self._preempt_if_needed(bb, None)
            for ch in self.children:
                ch.reset(bb)
            return Status.SUCCESS

        # all FAILURE
        self._preempt_if_needed(bb, None)
        for ch in self.children:
            ch.reset(bb)
        return Status.FAILURE


# ─────────────────────────────────────────────────────────────────────
# Decorators
# ─────────────────────────────────────────────────────────────────────
class Decorator(Node):
    """
    Decorator 베이스: 자식 1개를 감싸서 동작을 변경한다.

    Parameters
    ----------
    child : Node
        감쌀 자식 노드.
    name : str | None
        노드 이름.
    """

    def __init__(self, child: Node, name: Optional[str] = None):
        super().__init__(name)
        self.child = child
        child.parent = self

    def reset(self, bb=None) -> None:
        self.child.reset(bb)


class Inverter(Decorator):
    """
    자식의 SUCCESS/FAILURE를 뒤집는 데코레이터.
    RUNNING은 그대로 RUNNING.
    """

    def _do_tick(self, bb, now, depth: int) -> Status:
        st = self.child.tick(bb, now, depth + 1)
        if st == Status.SUCCESS:
            return Status.FAILURE
        if st == Status.FAILURE:
            return Status.SUCCESS
        return Status.RUNNING


class ForceSuccess(Decorator):
    """
    자식을 tick 하긴 하지만, 결과와 무관하게 항상 SUCCESS를 반환한다.
    """

    def _do_tick(self, bb, now, depth: int) -> Status:
        _ = self.child.tick(bb, now, depth + 1)
        return Status.SUCCESS


class ForceFailure(Decorator):
    """
    자식을 tick 하긴 하지만, 결과와 무관하게 항상 FAILURE를 반환한다.
    """

    def _do_tick(self, bb, now, depth: int) -> Status:
        _ = self.child.tick(bb, now, depth + 1)
        return Status.FAILURE


class Timeout(Decorator):
    """
    자식이 RUNNING 상태로 일정 시간(T초)을 넘기면 강제로 on_timeout 상태를 반환한다.
    """

    def __init__(
        self,
        child: Node,
        T: float,
        *,
        on_timeout: Status = Status.FAILURE,
        name: Optional[str] = None,
    ):
        super().__init__(child, name or f"Timeout({child.name},{T:.2f}s)")
        self.T = float(T)
        self.on_timeout = on_timeout
        self._t0: Optional[float] = None

    def reset(self, bb=None) -> None:
        self._t0 = None
        super().reset(bb)

    def _do_tick(self, bb, now, depth: int) -> Status:
        if self._t0 is None:
            self._t0 = float(now)

        st = self.child.tick(bb, now, depth + 1)

        if st == Status.RUNNING:
            if float(now) - self._t0 > self.T:
                self.child.reset(bb)
                self._t0 = None
                return self.on_timeout
            return Status.RUNNING

        self._t0 = None
        return st


class Retry(Decorator):
    """
    자식이 FAILURE를 내면 최대 max_failures 번까지 재시도하는 데코레이터.
    """

    def __init__(self, child: Node, max_failures: int, name: Optional[str] = None):
        super().__init__(child, name or f"Retry({child.name},{max_failures})")
        self.max_failures = int(max_failures)
        self._failures = 0

    def reset(self, bb=None) -> None:
        self._failures = 0
        super().reset(bb)

    def _do_tick(self, bb, now, depth: int) -> Status:
        st = self.child.tick(bb, now, depth + 1)

        if st == Status.SUCCESS:
            self._failures = 0
            return Status.SUCCESS

        if st == Status.RUNNING:
            return Status.RUNNING

        self._failures += 1

        if self._failures > self.max_failures:
            self._failures = 0
            return Status.FAILURE

        self.child.reset(bb)
        return Status.RUNNING
