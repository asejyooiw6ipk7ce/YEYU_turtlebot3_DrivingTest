"""코스 주행기/판정기 인터페이스 (rclpy 비의존, 순수 Python).

- CourseDriver : 센서 입력 -> 속도 명령. 교체 대상(기준 주행기 / 고객사 어댑터).
- CourseJudge  : 로봇 위치와 시간 같은 객관 입력만으로 PASS/FAIL 판정. 고정 기준.
"""
from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

from yeyu_control.states.stage_result import StageResult


@dataclass(frozen=True)
class SensorFrame:
    ir: Tuple[int, int, int] = (0, 0, 0)   # (좌, 중, 우)
    yaw: float = 0.0                       # odom 기준 yaw [rad]
    odom_received: bool = False
    line_offset: Optional[float] = None      # 카메라 라인 중심 오프셋 [-1,1] (미검출 None)
    line_last_seen: Optional[float] = None   # 라인을 마지막으로 본 시각 [sec]


@dataclass(frozen=True)
class DriveCommand:
    linear: float = 0.0
    angular: float = 0.0


@dataclass
class DriveOutput:
    cmd: Optional[DriveCommand] = None     # None 이면 이번 tick에는 아무것도 발행하지 않음
    abort_reason: Optional[str] = None     # 기준 주행기의 자체 중단 사유 (판정 근거 아님, 로그/레거시용)
    infos: List[str] = field(default_factory=list)
    warns: List[str] = field(default_factory=list)


@dataclass(frozen=True)
class JudgeResult:
    result: StageResult = StageResult.IN_PROGRESS
    reason: str = ''


class CourseDriver(ABC):
    @abstractmethod
    def reset(self) -> None: ...

    @abstractmethod
    def step(self, now: float, sensors: SensorFrame) -> DriveOutput: ...


class CourseJudge(ABC):
    @abstractmethod
    def reset(self, now: float) -> None: ...

    @abstractmethod
    def update(self, now: float, x: float, y: float) -> JudgeResult: ...
