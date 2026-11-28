"""S자 코스 기준 주행기 (카메라 라인 오프셋 기반 P제어). rclpy 비의존.

driving_waypoint_node.py 의 s_course_control_loop 제어 로직을 동작 변경 없이 옮긴 것.
카메라 인식(오프셋 계산)은 노드에 남기고, 이 클래스는 오프셋만 입력으로 받는다.
"""
from dataclasses import dataclass

from yeyu_control.course.base import CourseDriver, DriveCommand, DriveOutput, SensorFrame


@dataclass(frozen=True)
class SCourseParams:
    linear_speed_max: float = 0.07
    linear_speed_min: float = 0.04
    angular_gain: float = 0.9
    angular_max: float = 0.6
    offset_deadband: float = 0.05
    line_lost_timeout_sec: float = 15.0


def _clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


class SCourseDriver(CourseDriver):
    def __init__(self, params: SCourseParams = None):
        self.p = params or SCourseParams()

    def reset(self, now: float = 0.0) -> None:
        pass   # 내부 상태 없음

    def step(self, now: float, s: SensorFrame) -> DriveOutput:
        p = self.p
        out = DriveOutput()
        offset = s.line_offset

        if offset is None:
            last_seen = s.line_last_seen if s.line_last_seen is not None else now
            if now - last_seen > p.line_lost_timeout_sec:
                out.abort_reason = '카메라에서 라인 미검출 지속'
                return out
            out.cmd = DriveCommand(p.linear_speed_min, 0.0)
            return out

        if abs(offset) < p.offset_deadband:
            out.cmd = DriveCommand(p.linear_speed_max, 0.0)
            return out

        angular = _clamp(-p.angular_gain * offset, -p.angular_max, p.angular_max)
        linear = max(p.linear_speed_min,
                     p.linear_speed_max * (1.0 - min(abs(offset), 1.0)))
        out.cmd = DriveCommand(linear, angular)
        return out
