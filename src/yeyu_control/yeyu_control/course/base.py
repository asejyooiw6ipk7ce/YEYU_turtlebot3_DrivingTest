"""코스 주행기/판정기 인터페이스 (rclpy 비의존, 순수 Python).

- CourseDriver : 센서 입력 -> 속도 명령. 교체 대상(기준 주행기 / 고객사 어댑터).
- CourseJudge  : 로봇 위치와 시간 같은 객관 입력만으로 PASS/FAIL 판정. 고정 기준.
"""
from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

from yeyu_control.states.stage_result import StageResult


@dataclass
class ArucoObservation:
    """ArUco 마커 관측값 (카메라 좌표계: x 오른쪽, z 전방)."""
    marker_id: int
    x_m: float
    y_m: float
    z_m: float
    bearing_rad: float
    marker_normal_yaw_rad: float
    center_x: float
    center_y: float
    image_width: int
    image_height: int
    area: float


@dataclass(frozen=True)
class SensorFrame:
    ir: Tuple[int, int, int] = (0, 0, 0)   # (좌, 중, 우)
    yaw: float = 0.0                       # odom 기준 yaw [rad]
    odom_received: bool = False
    line_offset: Optional[float] = None      # 카메라 라인 중심 오프셋 [-1,1] (미검출 None)
    line_last_seen: Optional[float] = None   # 라인을 마지막으로 본 시각 [sec]
    marker: Optional[ArucoObservation] = None   # 최근 ArUco 관측 (없으면 None)
    marker_time: Optional[float] = None         # 그 관측 시각 [sec]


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
    throttled_infos: List[str] = field(default_factory=list)   # 노드가 로그 throttle 을 적용해 출력


@dataclass(frozen=True)
class JudgeResult:
    result: StageResult = StageResult.IN_PROGRESS
    reason: str = ''


class CourseDriver(ABC):
    @abstractmethod
    def reset(self, now: float = 0.0) -> None: ...

    @abstractmethod
    def step(self, now: float, sensors: SensorFrame) -> DriveOutput: ...


class CourseJudge(ABC):  # 위치 기반 판정기 (도착 판정 등)
    @abstractmethod
    def reset(self, now: float) -> None: ...

    @abstractmethod
    def update(self, now: float, x: float, y: float) -> JudgeResult: ...
