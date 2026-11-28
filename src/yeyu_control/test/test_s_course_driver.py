import pytest

from yeyu_control.course.base import SensorFrame
from yeyu_control.course.s_course_driver import SCourseDriver, SCourseParams

P = SCourseParams()


def run(offset, now=10.0, last_seen=10.0):
    return SCourseDriver(P).step(now, SensorFrame(line_offset=offset, line_last_seen=last_seen))


def cmd(out):
    return (out.cmd.linear, out.cmd.angular)


def test_deadband_goes_straight_at_max_speed():
    assert cmd(run(0.0)) == (P.linear_speed_max, 0.0)
    assert cmd(run(0.049)) == (P.linear_speed_max, 0.0)
    assert cmd(run(-0.049)) == (P.linear_speed_max, 0.0)


def test_proportional_steering_and_slowdown():
    lin, ang = cmd(run(0.1))
    assert lin == pytest.approx(0.07 * 0.9)
    assert ang == pytest.approx(-0.09)
    lin, ang = cmd(run(-0.3))
    assert lin == pytest.approx(0.049)
    assert ang == pytest.approx(0.27)


def test_deadband_boundary_is_exclusive():
    lin, ang = cmd(run(0.05))
    assert ang == pytest.approx(-0.045)


def test_linear_has_min_floor():
    lin, _ = cmd(run(0.5))
    assert lin == P.linear_speed_min
    lin, _ = cmd(run(3.0))        # |offset| > 1 도 최저속도
    assert lin == P.linear_speed_min


def test_angular_is_clamped():
    _, ang = cmd(run(0.8))
    assert ang == -P.angular_max
    _, ang = cmd(run(-0.8))
    assert ang == P.angular_max


def test_line_missing_creeps_then_aborts():
    out = run(None, now=20.0, last_seen=10.0)         # 10초 경과 < 15초
    assert cmd(out) == (P.linear_speed_min, 0.0) and not out.abort_reason
    out = run(None, now=25.1, last_seen=10.0)         # 15.1초 경과
    assert out.abort_reason and out.cmd is None
    out = run(None, now=25.0, last_seen=10.0)         # 정확히 15초는 아직 아님(> 비교)
    assert not out.abort_reason
