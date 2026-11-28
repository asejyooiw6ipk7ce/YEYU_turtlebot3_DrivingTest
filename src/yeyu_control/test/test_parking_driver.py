import math

import pytest

from yeyu_control.course.base import ArucoObservation, SensorFrame
from yeyu_control.course.parking_driver import ParkingDriver, ParkingParams
from yeyu_control.states.parking_state import ParkingState as PS

P = ParkingParams()


def obs(x=0.0, z=1.0, bearing=None):
    return ArucoObservation(
        marker_id=5, x_m=x, y_m=0.0, z_m=z,
        bearing_rad=math.atan2(x, z) if bearing is None else bearing,
        marker_normal_yaw_rad=0.0, center_x=0.0, center_y=0.0,
        image_width=640, image_height=480, area=0.0)


def frame(o=None, seen=None):
    return SensorFrame(marker=o, marker_time=seen)


def cmd(out):
    return (out.cmd.linear, out.cmd.angular) if out.cmd else None


def driver_in(state, now=100.0, o=None):
    """SEARCH 에서 마커를 잡아 APPROACH 로 만든 뒤 원하는 상태까지 이동시키는 헬퍼."""
    d = ParkingDriver(P)
    d.reset(now)
    d.step(now, frame(o or obs(0.0, 1.0), now))        # -> APPROACH_PRE_DOCK
    assert d.state == PS.APPROACH_PRE_DOCK
    if state == PS.ALIGN_AXIS:
        d.step(now, frame(obs(0.0, P.pre_dock_distance_m), now))
    elif state == PS.FINAL_APPROACH:
        d.step(now, frame(obs(0.0, P.pre_dock_distance_m), now))
        d.step(now, frame(obs(0.0, 0.5, bearing=0.0), now))
    assert d.state == state
    return d


# ---------- SEARCH ----------
def test_search_rotates_left_first_then_reverses_after_2s():
    d = ParkingDriver(P)
    d.reset(0.0)
    assert cmd(d.step(0.5, frame())) == (0.0, pytest.approx(0.12))
    assert cmd(d.step(2.5, frame())) == (0.0, pytest.approx(-0.12))


def test_search_starts_opposite_to_last_tracking_direction():
    d = ParkingDriver(P)
    d.last_tracking_angular_z = 0.1
    d.reset(0.0)
    assert cmd(d.step(0.5, frame())) == (0.0, pytest.approx(-0.12))


def test_reset_keeps_last_tracking_angular_z():
    d = ParkingDriver(P)
    d.last_tracking_angular_z = -0.05
    d.reset(5.0)
    assert d.last_tracking_angular_z == -0.05 and d.retry_count == 0 and d.state == PS.SEARCH_MARKER


def test_search_acquires_marker_and_stops():
    d = ParkingDriver(P)
    d.reset(0.0)
    out = d.step(1.0, frame(obs(), 1.0))
    assert d.state == PS.APPROACH_PRE_DOCK and cmd(out) == (0.0, 0.0)
    assert any('marker acquired' in m for m in out.infos)


def test_search_ignores_stale_marker():
    d = ParkingDriver(P)
    d.reset(0.0)
    d.step(10.0, frame(obs(), 7.0))                     # 3초 묵은 관측 > 2초
    assert d.state == PS.SEARCH_MARKER


# ---------- APPROACH ----------
def test_approach_speed_clamped_and_steers_toward_marker():
    d = driver_in(PS.APPROACH_PRE_DOCK)
    out = d.step(100.1, frame(obs(0.2, 2.0), 100.1))
    bearing = math.atan2(0.2, 2.0)
    assert cmd(out) == (P.max_approach_speed_mps, pytest.approx(-1.8 * bearing))
    assert d.last_tracking_angular_z == pytest.approx(-1.8 * bearing)


def test_approach_reverses_when_too_close_with_clamp():
    d = driver_in(PS.APPROACH_PRE_DOCK)
    out = d.step(100.1, frame(obs(0.0, 0.2), 100.1))        # err=-0.3 -> -0.135 -> -0.04
    assert cmd(out)[0] == -P.max_reverse_speed_mps


def test_approach_within_tolerance_moves_to_align_and_stops():
    d = driver_in(PS.APPROACH_PRE_DOCK)
    out = d.step(100.1, frame(obs(0.0, 0.52), 100.1))
    assert d.state == PS.ALIGN_AXIS and cmd(out) == (0.0, 0.0)


# ---------- ALIGN ----------
def test_align_rotates_with_clamped_angular_and_slow_creep():
    d = driver_in(PS.ALIGN_AXIS)
    out = d.step(100.2, frame(obs(0.1, 0.5, bearing=0.1), 100.2))
    assert cmd(out) == (0.012, pytest.approx(-0.08))
    assert d.last_tracking_angular_z == pytest.approx(-0.08)
    out = d.step(100.3, frame(obs(0.1, 0.5, bearing=0.3), 100.3))
    assert cmd(out) == (0.0, pytest.approx(-0.08))          # bearing 큼 -> 제자리 회전


def test_align_done_moves_to_final():
    d = driver_in(PS.ALIGN_AXIS)
    out = d.step(100.2, frame(obs(0.01, 0.5, bearing=0.01), 100.2))
    assert d.state == PS.FINAL_APPROACH and cmd(out) == (0.0, 0.0)


# ---------- FINAL ----------
def test_final_approach_then_done_once():
    d = driver_in(PS.FINAL_APPROACH)
    out = d.step(100.3, frame(obs(0.0, 0.4, bearing=0.0), 100.3))
    assert cmd(out) == (P.final_approach_speed_mps, pytest.approx(0.0)) and not out.done
    out = d.step(100.4, frame(obs(0.0, 0.18, bearing=0.0), 100.4))
    assert out.done and d.state == PS.DONE and cmd(out) == (0.0, 0.0)
    out = d.step(100.5, frame(obs(0.0, 0.18, bearing=0.0), 100.5))
    assert not out.done and cmd(out) == (0.0, 0.0)           # 이후에는 정지만


def test_final_goes_back_to_align_on_large_errors():
    d = driver_in(PS.FINAL_APPROACH)
    d.step(100.3, frame(obs(0.08, 0.4, bearing=0.0), 100.3))   # 0.08 > 0.035*2
    assert d.state == PS.ALIGN_AXIS
    d2 = driver_in(PS.FINAL_APPROACH)
    d2.step(100.3, frame(obs(0.0, 0.4, bearing=0.2), 100.3))   # 0.2 > 0.06*2
    assert d2.state == PS.ALIGN_AXIS


# ---------- 마커 소실 / 복구 / 실패 ----------
def test_stale_marker_stops_without_state_change():
    d = driver_in(PS.APPROACH_PRE_DOCK)
    out = d.step(101.0, frame(obs(0.0, 1.0), 100.0))          # age 1.0 (0.8 < age < 2.0)
    assert d.state == PS.APPROACH_PRE_DOCK and cmd(out) == (0.0, 0.0) and out.throttled_infos


def test_lost_marker_starts_recovery_and_backs_up_then_researches():
    d = driver_in(PS.APPROACH_PRE_DOCK)
    out = d.step(103.0, frame(obs(0.0, 1.0), 100.0))          # age 3.0 > 2.0
    assert d.state == PS.RECOVERY and d.retry_count == 1 and cmd(out) == (0.0, 0.0)
    out = d.step(103.5, frame())
    assert cmd(out) == (-P.max_reverse_speed_mps, 0.0)
    d.step(104.3, frame())                                    # backup 1.2초 경과
    assert d.state == PS.SEARCH_MARKER


def test_retries_exhausted_leads_to_failed_with_reason():
    d = ParkingDriver(P)
    d.reset(0.0)
    d.retry_count = P.max_retry_count
    d.state = PS.RECOVERY
    d._state_enter = 0.0
    d.step(2.0, frame())                                      # backup 끝 -> FAILED
    out = d.step(2.1, frame())
    assert d.state == PS.FAILED and out.failed
    assert out.fail_reason == '재시도 3/3회 소진, 마커 정렬 실패'
    assert cmd(out) == (0.0, 0.0)


def test_max_parking_time_fails():
    d = ParkingDriver(P)
    d.reset(0.0)
    out = d.step(60.5, frame())
    assert d.state == PS.FAILED and out.failed
    assert any('max parking time exceeded' in m for m in out.infos)


def test_max_time_does_not_override_done():
    d = driver_in(PS.FINAL_APPROACH, now=0.0)
    d.step(0.1, frame(obs(0.0, 0.18, bearing=0.0), 0.1))
    assert d.state == PS.DONE
    out = d.step(500.0, frame())
    assert d.state == PS.DONE and not out.failed
