"""가속구간 속도 판정기. rclpy 비의존.

오도메트리 실측 속도(객관 입력)만 보고 판정한다.
- target_speed 이상이 sustain_sec 동안 유지되면 PASS (dip_tolerance_sec 이내의 순간 하락은 허용)
- 구간이 끝났는데 PASS 하지 못했으면 finalize() 가 FAIL 사유를 돌려준다.
"""
from typing import Optional

from yeyu_control.course.base import JudgeResult
from yeyu_control.states.stage_result import StageResult


class AccelZoneJudge:
    def __init__(self, target_speed: float = 0.18, sustain_sec: float = 0.5,
                 dip_tolerance_sec: float = 0.15):
        self.target_speed = target_speed
        self.sustain_sec = sustain_sec
        self.dip_tolerance_sec = dip_tolerance_sec
        self.reset()

    def reset(self) -> None:
        self.max_speed = 0.0
        self._sustain_start: Optional[float] = None
        self._last_below: Optional[float] = None
        self._passed = False

    def idle(self) -> None:
        """구간 밖에 있는 동안 호출: 유지 시간 추적만 초기화 (최고속도는 유지)."""
        self._sustain_start = None
        self._last_below = None

    def update(self, now: float, linear_x: float) -> JudgeResult:
        if linear_x > self.max_speed:
            self.max_speed = linear_x

        if linear_x >= self.target_speed:
            if self._sustain_start is None:
                self._sustain_start = now
            self._last_below = None

            sustained = now - self._sustain_start
            if sustained >= self.sustain_sec and not self._passed:
                self._passed = True
                return JudgeResult(
                    StageResult.PASS,
                    f'{sustained:.2f}초간 {self.target_speed} m/s 이상 유지(허용오차 포함) '
                    f'(최고 {self.max_speed:.3f} m/s)')
        else:
            if self._last_below is None:
                self._last_below = now
            if now - self._last_below > self.dip_tolerance_sec:
                self._sustain_start = None
        return JudgeResult(StageResult.IN_PROGRESS, '')

    def finalize(self) -> JudgeResult:
        """구간 종료 시점 판정. 아직 PASS 하지 못했다면 FAIL."""
        if self._passed:
            return JudgeResult(StageResult.PASS, '')
        return JudgeResult(
            StageResult.FAIL,
            f'{self.sustain_sec}초 연속 유지 실패 (최고 {self.max_speed:.3f} m/s)')
