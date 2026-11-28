import pytest

from yeyu_control.course.arrival_judge import ArrivalJudge
from yeyu_control.course.base import CourseDriver
from yeyu_control.course.crank_driver import CrankDriver, CrankParams
from yeyu_control.course.examples import StraightDriver
from yeyu_control.course.parking_driver import ParkingDriver
from yeyu_control.course.registry import (
    create_driver, register_driver, resolve_driver_factory)
from yeyu_control.course.s_course_driver import SCourseDriver
from yeyu_control.course.sim import CRANK_PATH, DiffDriveSim, make_ir_sensor, run_closed_loop
from yeyu_control.states.stage_result import StageResult as R


def test_default_drivers_per_stage():
    assert isinstance(create_driver('TRACING_CRANK'), CrankDriver)
    assert isinstance(create_driver('TRACING_S', 'default'), SCourseDriver)
    assert isinstance(create_driver('PARKING', ''), ParkingDriver)


def test_default_receives_params():
    d = create_driver('TRACING_CRANK', 'default', params=CrankParams(linear_speed=0.09))
    assert d.p.linear_speed == 0.09


def test_import_path_driver():
    d = create_driver('TRACING_CRANK', 'yeyu_control.course.examples:StraightDriver')
    assert isinstance(d, StraightDriver)


def test_registered_name_driver():
    register_driver('TRACING_S', 'straight', StraightDriver)
    assert isinstance(create_driver('TRACING_S', 'straight'), StraightDriver)


def test_errors_are_explicit():
    with pytest.raises(KeyError):
        resolve_driver_factory('TRACING_CRANK', 'nope')
    with pytest.raises(KeyError):
        resolve_driver_factory('SIGNAL_WAIT', 'default')
    with pytest.raises(ModuleNotFoundError):
        resolve_driver_factory('TRACING_CRANK', 'no.such.module:X')
    with pytest.raises(TypeError):
        create_driver('TRACING_CRANK', 'yeyu_control.course.arrival_judge:ArrivalJudge')


def test_swap_driver_by_name_changes_outcome_with_same_judge():
    """노드 코드 변경 없이 이름만 바꿔 같은 판정기로 채점."""
    def run(name):
        return run_closed_loop(
            create_driver('TRACING_CRANK', name),
            ArrivalJudge(2.0, 1.0, 0.15, time_limit_sec=150.0),
            make_ir_sensor(CRANK_PATH), DiffDriveSim(0, 0, 0))
    assert run('default').result == R.PASS
    assert run('yeyu_control.course.examples:StraightDriver').result == R.FAIL
