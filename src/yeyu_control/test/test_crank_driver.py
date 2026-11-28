import math

from yeyu_control.course.base import SensorFrame
from yeyu_control.course.crank_driver import CrankDriver, CrankParams
from yeyu_control.states.linecourse_state import LineCourseState

P = CrankParams()


def sf(ir, yaw=0.0, odom=True):
    return SensorFrame(ir=ir, yaw=yaw, odom_received=odom)


def cmd(out):
    return (out.cmd.linear, out.cmd.angular) if out.cmd else None


def test_straight_and_steer():
    d = CrankDriver(P)
    assert cmd(d.step(0.0, sf((0, 1, 0)))) == (P.linear_speed, 0.0)
    assert cmd(d.step(0.1, sf((1, 0, 0)))) == (P.recovery_speed, P.steer_angular)
    assert cmd(d.step(0.2, sf((0, 0, 1)))) == (P.recovery_speed, -P.steer_angular)


def test_unexpected_ir_warns_and_publishes_nothing():
    d = CrankDriver(P)
    out = d.step(0.0, sf((1, 0, 1)))
    assert out.cmd is None and out.warns


def test_line_lost_grace_then_recover_then_abort():
    d = CrankDriver(P)
    d.step(0.0, sf((1, 0, 0)))                    # last meaningful = left
    assert d.step(1.0, sf((0, 0, 0))).cmd is None   # 손실 시작, grace 내
    assert cmd(d.step(1.1, sf((0, 0, 0)))) is None
    assert cmd(d.step(1.3, sf((0, 0, 0)))) == (P.recovery_speed, P.steer_angular)
    out = d.step(1.0 + P.line_lost_timeout_sec + 0.1, sf((0, 0, 0)))
    assert out.abort_reason and out.cmd is None


def test_line_lost_without_history_goes_straight_slowly():
    d = CrankDriver(P)
    d.step(0.0, sf((0, 0, 0)))
    assert cmd(d.step(0.5, sf((0, 0, 0)))) == (P.recovery_speed, 0.0)


def test_creep_then_turn_then_follow():
    d = CrankDriver(P)
    out = d.step(0.0, sf((1, 1, 0)))
    assert d.state == LineCourseState.CREEPING
    assert cmd(out) == (P.linear_speed, 0.0)
    creep = P.creep_distance_m / P.linear_speed
    assert d.step(creep - 0.01, sf((1, 1, 0))).cmd is None
    assert d.state == LineCourseState.CREEPING
    out = d.step(creep, sf((0, 0, 0), yaw=0.0))
    assert d.state == LineCourseState.TURNING and cmd(out) == (0.0, 0.0)
    out = d.step(creep + 0.1, sf((0, 0, 0), yaw=0.2))
    assert cmd(out) == (0.0, P.turn_angular_speed)           # 왼쪽(+90)
    out = d.step(creep + 0.2, sf((0, 0, 0), yaw=math.radians(89)))
    assert d.state == LineCourseState.LINE_FOLLOWING and cmd(out) == (0.0, 0.0)


def test_right_turn_direction_and_yaw_wrap():
    d = CrankDriver(P)
    d.step(0.0, sf((0, 1, 1)))
    d.step(5.0, sf((0, 0, 0), yaw=math.radians(170)))        # 회전 시작
    out = d.step(5.1, sf((0, 0, 0), yaw=math.radians(160)))
    assert cmd(out) == (0.0, -P.turn_angular_speed)
    d.step(5.2, sf((0, 0, 0), yaw=math.radians(170) - math.radians(89)))
    assert d.state == LineCourseState.LINE_FOLLOWING
    # 170도에서 시작해 +90도 -> -100도(랩어라운드) 도달
    d2 = CrankDriver(P)
    d2.step(0.0, sf((1, 1, 0)))
    d2.step(5.0, sf((0, 0, 0), yaw=math.radians(170)))
    d2.step(5.1, sf((0, 0, 0), yaw=math.radians(-100)))
    assert d2.state == LineCourseState.LINE_FOLLOWING


def test_turn_held_until_odom_received():
    d = CrankDriver(P)
    d.step(0.0, sf((1, 1, 0), odom=False))
    out = d.step(5.0, sf((1, 1, 0), odom=False))
    assert d.state == LineCourseState.CREEPING and out.cmd is None and out.warns
    d.step(5.1, sf((1, 1, 0), odom=True))
    assert d.state == LineCourseState.TURNING


def test_turn_timeout_aborts():
    d = CrankDriver(P)
    d.step(0.0, sf((1, 1, 0)))
    d.step(5.0, sf((0, 0, 0)))
    out = d.step(5.0 + P.turn_timeout_sec + 0.1, sf((0, 0, 0), yaw=0.0))
    assert out.abort_reason


def test_reset_restores_initial_state():
    d = CrankDriver(P)
    d.step(0.0, sf((1, 1, 0)))
    d.reset()
    assert d.state == LineCourseState.LINE_FOLLOWING
