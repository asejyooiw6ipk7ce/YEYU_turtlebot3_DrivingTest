"""가상 로봇 폐루프 테스트: 주행기 + 판정기를 함께 돌려 구조를 검증한다.

센서 모델은 가정값이므로 '게인/임계값이 실로봇에서 맞는지'는 검증하지 않는다.
"""
import math

from yeyu_control.course.arrival_judge import ArrivalJudge
from yeyu_control.course.base import CourseDriver, DriveCommand, DriveOutput
from yeyu_control.course.crank_driver import CrankDriver
from yeyu_control.course.s_course_driver import SCourseDriver
from yeyu_control.course.sim import (
    CRANK_PATH, DiffDriveSim, dist_to_polyline, make_camera_sensor,
    make_ir_sensor, run_closed_loop, s_course_path)
from yeyu_control.states.linecourse_state import LineCourseState
from yeyu_control.states.stage_result import StageResult as R

CRANK_END = CRANK_PATH[-1]
S_PATH = s_course_path()
S_START_YAW = math.atan(0.25 * 2 * math.pi / 2.0)   # 시작점 접선 방향


def crank_run(driver=None, judge=None, robot=None, **kw):
    return run_closed_loop(
        driver or CrankDriver(),
        judge or ArrivalJudge(*CRANK_END, 0.15),
        make_ir_sensor(CRANK_PATH), robot or DiffDriveSim(0, 0, 0), **kw)


def s_run(driver=None, judge=None, robot=None, sensor=None, **kw):
    return run_closed_loop(
        driver or SCourseDriver(),
        judge or ArrivalJudge(2.0, 0.0, 0.3),
        sensor or make_camera_sensor(S_PATH),
        robot or DiffDriveSim(0, 0, S_START_YAW), **kw)


# ---------- 크랭크 ----------
def test_crank_completes_with_both_turns():
    r = crank_run()
    assert r.result == R.PASS, r.reason
    assert {LineCourseState.CREEPING, LineCourseState.TURNING} <= r.states
    # 끝까지 라인에서 크게 벗어나지 않음
    assert max(dist_to_polyline((x, y), CRANK_PATH) for _, x, y in r.trace) < 0.12


def test_crank_judge_time_limit_fails_independent_of_driver():
    r = crank_run(judge=ArrivalJudge(*CRANK_END, 0.15, time_limit_sec=30.0))
    assert r.result == R.FAIL and '제한 시간' in r.reason


def test_crank_driver_aborts_when_off_line():
    r = crank_run(robot=DiffDriveSim(0.0, 0.5, 0.0))      # 라인에서 0.5m 떨어진 곳
    assert r.result == R.FAIL and '중단' in r.reason


# ---------- S자 ----------
def test_s_course_completes_and_stays_near_line():
    r = s_run()
    assert r.result == R.PASS, r.reason
    assert max(dist_to_polyline((x, y), S_PATH) for _, x, y in r.trace) < 0.15


def test_s_course_aborts_when_line_never_visible():
    r = s_run(robot=DiffDriveSim(0.0, 2.0, 0.0))          # 시야 밖
    assert r.result == R.FAIL and '중단' in r.reason


# ---------- 주행기 교체 (서비스 핵심) ----------
class StraightDriver(CourseDriver):
    """고객사 주행기 대역: 센서를 무시하고 직진만 한다."""
    def reset(self): pass

    def step(self, now, sensors):
        return DriveOutput(cmd=DriveCommand(0.05, 0.0))


class WaypointDriver(CourseDriver):
    """고객사 주행기 대역: 라인 센서 없이 odom 위치만으로 경로를 따라간다 (판정기는 동일)."""
    def __init__(self, robot):
        self.robot, self.i = robot, 1

    def reset(self): self.i = 1

    def step(self, now, sensors):
        tx, ty = CRANK_PATH[self.i]
        if math.hypot(tx - self.robot.x, ty - self.robot.y) < 0.03 and self.i < len(CRANK_PATH) - 1:
            self.i += 1
            tx, ty = CRANK_PATH[self.i]
        err = math.atan2(math.sin(math.atan2(ty - self.robot.y, tx - self.robot.x) - self.robot.yaw),
                         math.cos(math.atan2(ty - self.robot.y, tx - self.robot.x) - self.robot.yaw))
        return DriveOutput(cmd=DriveCommand(0.05 if abs(err) < 0.5 else 0.0, 1.5 * err))


def test_swapped_driver_is_judged_by_same_judge_fail():
    judge = ArrivalJudge(*CRANK_END, 0.15, time_limit_sec=60.0)
    r = crank_run(driver=StraightDriver(), judge=judge)
    assert r.result == R.FAIL and '제한 시간' in r.reason


def test_swapped_driver_is_judged_by_same_judge_pass():
    robot = DiffDriveSim(0, 0, 0)
    r = crank_run(driver=WaypointDriver(robot), robot=robot,
                  judge=ArrivalJudge(*CRANK_END, 0.15, time_limit_sec=200.0))
    assert r.result == R.PASS, r.reason
