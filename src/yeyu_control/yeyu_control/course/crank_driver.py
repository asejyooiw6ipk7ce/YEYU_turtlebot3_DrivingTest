"""크랭크 코스 기준 주행기 (IR 3센서 라인트레이싱 + 90도 회전). rclpy 비의존.

driving_waypoint_node.py 의 _handle_crank_* 로직을 동작 변경 없이 옮긴 것.
"""
import math
from dataclasses import dataclass
from typing import Optional, Tuple

from yeyu_control.course.base import CourseDriver, DriveCommand, DriveOutput, SensorFrame
from yeyu_control.states.linecourse_state import LineCourseState


@dataclass(frozen=True)
class CrankParams:
    linear_speed: float = 0.05
    steer_angular: float = 0.12
    recovery_speed: float = 0.02
    turn_angular_speed: float = 0.30
    turn_tolerance_rad: float = math.radians(3.0)
    turn_timeout_sec: float = 8.0
    line_grace_sec: float = 0.2
    line_lost_timeout_sec: float = 30.0
    creep_distance_m: float = 0.045


def _normalize_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


class CrankDriver(CourseDriver):
    def __init__(self, params: Optional[CrankParams] = None):
        self.p = params or CrankParams()
        self.reset()

    def reset(self, now: float = 0.0) -> None:
        self.state = LineCourseState.LINE_FOLLOWING
        self._line_lost_since: Optional[float] = None
        self._last_meaningful_ir: Tuple[int, int, int] = (0, 1, 0)
        self._pending_delta_deg = 0.0
        self._creep_start: Optional[float] = None
        self._creep_target_sec = 0.0
        self._turn_start_yaw = 0.0
        self._turn_target_delta = 0.0
        self._turn_enter: Optional[float] = None

    def step(self, now: float, s: SensorFrame) -> DriveOutput:
        out = DriveOutput()
        if self.state == LineCourseState.LINE_FOLLOWING:
            self._following(now, s, out)
        elif self.state == LineCourseState.CREEPING:
            self._creeping(now, s, out)
        elif self.state == LineCourseState.TURNING:
            self._turning(now, s, out)
        return out

    # ---- LINE_FOLLOWING ----
    def _following(self, now, s, out):
        p = self.p
        ir = tuple(s.ir)
        if ir == (1, 1, 0):
            self._line_lost_since = None
            self._start_creep(now, 90.0, out)
        elif ir == (0, 1, 1):
            self._line_lost_since = None
            self._start_creep(now, -90.0, out)
        elif ir == (0, 1, 0):
            self._line_lost_since = None
            self._last_meaningful_ir = ir
            out.cmd = DriveCommand(p.linear_speed, 0.0)
        elif ir == (1, 0, 0):
            self._line_lost_since = None
            self._last_meaningful_ir = ir
            out.cmd = DriveCommand(p.recovery_speed, p.steer_angular)
        elif ir == (0, 0, 1):
            self._line_lost_since = None
            self._last_meaningful_ir = ir
            out.cmd = DriveCommand(p.recovery_speed, -p.steer_angular)
        elif ir == (0, 0, 0):
            self._line_lost(now, out)
        else:
            out.warns.append(f'[TRACING_CRANK] 예상치 못한 IR 조합:{ir}')

    def _line_lost(self, now, out):
        p = self.p
        if self._line_lost_since is None:
            self._line_lost_since = now
        elapsed = now - self._line_lost_since
        if elapsed < p.line_grace_sec:
            return
        if elapsed < p.line_lost_timeout_sec:
            if self._last_meaningful_ir == (1, 0, 0):
                out.cmd = DriveCommand(p.recovery_speed, p.steer_angular)
            elif self._last_meaningful_ir == (0, 0, 1):
                out.cmd = DriveCommand(p.recovery_speed, -p.steer_angular)
            else:
                out.cmd = DriveCommand(p.recovery_speed, 0.0)
            return
        out.abort_reason = 'IR 라인 이탈 지속, 복구 시간 초과'

    # ---- CREEPING ----
    def _start_creep(self, now, delta_deg, out):
        self._pending_delta_deg = delta_deg
        self._creep_start = now
        self._creep_target_sec = self.p.creep_distance_m / self.p.linear_speed
        self.state = LineCourseState.CREEPING
        out.cmd = DriveCommand(self.p.linear_speed, 0.0)
        out.infos.append(f'[TRACING_CRANK] CREEPING 시작, target_sec={self._creep_target_sec:.3f}')

    def _creeping(self, now, s, out):
        if now - self._creep_start >= self._creep_target_sec:
            self._start_turn(now, s, out)

    # ---- TURNING ----
    def _start_turn(self, now, s, out):
        if not s.odom_received:
            out.warns.append('odom 아직 없음 - 회전 시작 보류')
            return
        self._turn_start_yaw = s.yaw
        self._turn_target_delta = math.radians(self._pending_delta_deg)
        self._turn_enter = now
        self.state = LineCourseState.TURNING
        out.cmd = DriveCommand(0.0, 0.0)
        out.infos.append(f'[TRACING_CRANK] TURNING 시작, target={self._pending_delta_deg}도')

    def _turning(self, now, s, out):
        p = self.p
        if now - self._turn_enter > p.turn_timeout_sec:
            out.abort_reason = '90도 회전 시간 초과'
            return
        yaw_diff = _normalize_angle(s.yaw - self._turn_start_yaw)
        remaining = _normalize_angle(self._turn_target_delta - yaw_diff)
        if abs(remaining) <= p.turn_tolerance_rad:
            out.cmd = DriveCommand(0.0, 0.0)
            self.state = LineCourseState.LINE_FOLLOWING
            self._line_lost_since = None
            out.infos.append('[TRACING_CRANK] TURNING 완료, LINE_FOLLOWING 복귀')
            return
        direction = 1.0 if self._turn_target_delta > 0 else -1.0
        out.cmd = DriveCommand(0.0, direction * p.turn_angular_speed)
