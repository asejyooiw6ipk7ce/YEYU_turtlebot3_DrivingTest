"""교체용 주행기 예시 (참고/테스트용). 센서를 쓰지 않고 직진만 한다."""
from yeyu_control.course.base import CourseDriver, DriveCommand, DriveOutput


class StraightDriver(CourseDriver):
    def __init__(self, speed: float = 0.05):
        self.speed = speed

    def reset(self, now: float = 0.0) -> None:
        pass

    def step(self, now, sensors) -> DriveOutput:
        return DriveOutput(cmd=DriveCommand(self.speed, 0.0))


from yeyu_control.course.recognizers import FrameRecognizer, UNKNOWN   # noqa: E402


class NeverDetectRecognizer(FrameRecognizer):
    """교체용 인식기 예시: 아무것도 검출하지 못한다."""

    def detect(self, frame) -> str:
        return UNKNOWN


class AlwaysDetectRecognizer(FrameRecognizer):
    """교체용 인식기 예시: 항상 label 을 돌려준다 (신호 'green' / 표지판 'blue')."""

    def __init__(self, label: str = 'green'):
        self.label = label

    def detect(self, frame) -> str:
        return self.label
