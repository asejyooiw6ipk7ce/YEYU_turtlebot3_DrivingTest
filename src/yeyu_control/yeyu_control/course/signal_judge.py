"""신호대기 구간 판정기. rclpy 비의존.

인식기(색 분류)가 프레임마다 내는 'green' / 그 외 를 받아
- 초록이 required_frames 프레임 연속이면 PASS
- 진입 후 time_limit_sec 를 넘기면 FAIL
을 낸다. 색 인식 자체(detect_signal_color)는 교체 가능한 부분으로 노드에 남는다.
"""
from yeyu_control.course.base import JudgeResult
from yeyu_control.states.stage_result import StageResult


class SignalJudge:
    def __init__(self, required_frames: int = 3, time_limit_sec: float = 5.0):
        self.required_frames = required_frames
        self.time_limit_sec = time_limit_sec
        self.reset(0.0)

    def reset(self, now: float) -> None:
        self._enter = now
        self._green_count = 0

    def update(self, now: float, color: str) -> JudgeResult:
        if color == 'green':
            self._green_count += 1
            if self._green_count >= self.required_frames:
                self._green_count = 0
                return JudgeResult(StageResult.PASS,
                                   f'초록 신호 {self.required_frames}프레임 연속 인식')
        else:
            self._green_count = 0

        elapsed = now - self._enter
        if elapsed > self.time_limit_sec:
            self._green_count = 0
            return JudgeResult(StageResult.FAIL,
                               f'{elapsed:.1f}초간 재출발 실패 (제한 {self.time_limit_sec:g}초)')
        return JudgeResult(StageResult.IN_PROGRESS, '')
