"""교체용 주행기 예시 (참고/테스트용). 센서를 쓰지 않고 직진만 한다."""
from yeyu_control.course.base import CourseDriver, DriveCommand, DriveOutput


class StraightDriver(CourseDriver):
    def __init__(self, speed: float = 0.05):
        self.speed = speed

    def reset(self, now: float = 0.0) -> None:
        pass

    def step(self, now, sensors) -> DriveOutput:
        return DriveOutput(cmd=DriveCommand(self.speed, 0.0))
