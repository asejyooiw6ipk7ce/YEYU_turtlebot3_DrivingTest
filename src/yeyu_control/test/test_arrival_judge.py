from yeyu_control.course.arrival_judge import ArrivalJudge
from yeyu_control.states.stage_result import StageResult as R


def make(**kw):
    # 목표 (1,0), 허용 0.15m -> 근접 구간 0.225m
    return ArrivalJudge(1.0, 0.0, 0.15, **kw)


def at(j, t, dist):
    return j.update(t, 1.0 - dist, 0.0)


def test_far_is_in_progress():
    j = make()
    j.reset(0.0)
    assert at(j, 0.1, 2.0).result == R.IN_PROGRESS


def test_pass_within_tolerance():
    j = make()
    j.reset(0.0)
    assert at(j, 0.1, 0.10).result == R.PASS


def test_pass_when_closest_point_passed():
    j = make()
    j.reset(0.0)
    assert at(j, 0.1, 0.22).result == R.IN_PROGRESS   # 근접 구간 진입, min=0.22
    assert at(j, 0.2, 0.21).result == R.IN_PROGRESS   # min 갱신
    assert at(j, 0.3, 0.22).result == R.IN_PROGRESS   # min+0.05 이내
    assert at(j, 0.4, 0.2249).result == R.IN_PROGRESS  # 0.21+0.05=0.26 이내
    j2 = make()
    j2.reset(0.0)
    assert at(j2, 0.1, 0.16).result == R.IN_PROGRESS  # min=0.16
    assert at(j2, 0.2, 0.22).result == R.PASS         # 0.16+0.05=0.21 초과 -> 통과 판정


def test_no_timeout_by_default():
    j = make()
    j.reset(0.0)
    assert at(j, 10_000.0, 2.0).result == R.IN_PROGRESS


def test_time_limit_fail():
    j = make(time_limit_sec=60.0)
    j.reset(100.0)
    assert at(j, 159.0, 2.0).result == R.IN_PROGRESS
    r = at(j, 160.5, 2.0)
    assert r.result == R.FAIL and '60' in r.reason


def test_pass_takes_priority_over_timeout():
    j = make(time_limit_sec=60.0)
    j.reset(0.0)
    assert at(j, 999.0, 0.05).result == R.PASS


def test_reset_clears_min_dist_and_timer():
    j = make(time_limit_sec=60.0)
    j.reset(0.0)
    at(j, 0.1, 0.16)
    j.reset(500.0)
    assert at(j, 500.1, 0.22).result == R.IN_PROGRESS
    assert at(j, 559.0, 2.0).result == R.IN_PROGRESS
