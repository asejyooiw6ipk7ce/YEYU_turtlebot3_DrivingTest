"""위치 기반 도착 판정기. 주행기 내부 상태는 보지 않는다 (객관 입력만)."""
import math
from typing import Optional

from yeyu_control.course.base import CourseJudge, JudgeResult
from yeyu_control.states.stage_result import StageResult


class ArrivalJudge(CourseJudge):
    """목표점 도착(또는 최근접점 통과) 시 PASS, 제한 시간 초과 시 FAIL.

    time_limit_sec 이 None 이면 시간 초과 판정을 하지 않는다.
    """

    def __init__(self, target_x: float, target_y: float, tolerance_m: float,
                 time_limit_sec: Optional[float] = None,
                 near_margin_ratio: float = 1.5, pass_away_margin_m: float = 0.05):
        self.target_x = float(target_x)
        self.target_y = float(target_y)
        self.tolerance_m = tolerance_m
        self.time_limit_sec = time_limit_sec
        self.near_margin = tolerance_m * near_margin_ratio
        self.pass_away_margin_m = pass_away_margin_m
        self.reset(0.0)

    def reset(self, now: float) -> None:
        self._start = now
        self._min_dist: Optional[float] = None

    def update(self, now: float, x: float, y: float) -> JudgeResult:
        dist = math.hypot(x - self.target_x, y - self.target_y)

        if dist <= self.near_margin:
            if self._min_dist is None or dist < self._min_dist:
                self._min_dist = dist
            elif dist > self._min_dist + self.pass_away_margin_m:
                return JudgeResult(StageResult.PASS,
                                   f'최근접점({self._min_dist:.3f}m) 통과 판정')
        if dist <= self.tolerance_m:
            return JudgeResult(StageResult.PASS, '목표 허용거리 도달')

        if self.time_limit_sec is not None and now - self._start > self.time_limit_sec:
            return JudgeResult(StageResult.FAIL,
                               f'제한 시간 {self.time_limit_sec:.0f}초 초과')
        return JudgeResult(StageResult.IN_PROGRESS, '')
