from yeyu_control.course.accel_judge import AccelZoneJudge
from yeyu_control.course.frame_trigger import ConsecutiveFrameTrigger
from yeyu_control.states.stage_result import StageResult as R

DT = 0.05


def feed(judge, speeds, t0=0.0):
    """(시각, 판정) 리스트를 돌려준다."""
    out = []
    for i, v in enumerate(speeds):
        t = t0 + i * DT
        out.append((t, judge.update(t, v)))
    return out


def first_pass(results):
    return next(((t, v) for t, v in results if v.result == R.PASS), None)


def test_constant_fast_speed_passes_after_sustain():
    j = AccelZoneJudge()
    res = feed(j, [0.22] * 40)
    t, v = first_pass(res)
    assert abs(t - 0.5) < 1e-9 and '0.50초간' in v.reason and '최고 0.220' in v.reason
    assert sum(1 for _, x in res if x.result == R.PASS) == 1     # PASS 는 한 번만


def test_never_reaching_target_fails_on_finalize_with_max_speed():
    j = AccelZoneJudge()
    assert first_pass(feed(j, [0.17] * 40)) is None
    v = j.finalize()
    assert v.result == R.FAIL and '0.5초 연속 유지 실패' in v.reason and '최고 0.170' in v.reason


def test_short_dip_is_tolerated():
    j = AccelZoneJudge()
    speeds = [0.2] * 6 + [0.1] * 2 + [0.2] * 30     # 0.3초 유지 후 0.1초 하락
    t, _ = first_pass(feed(j, speeds))
    assert abs(t - 0.5) < 1e-9


def test_long_dip_restarts_sustain_timer():
    j = AccelZoneJudge()
    speeds = [0.2] * 6 + [0.1] * 6 + [0.2] * 30     # 0.3초 유지 후 0.3초 하락
    t, _ = first_pass(feed(j, speeds))
    assert abs(t - 1.1) < 1e-9                       # 복귀 시점(0.6)부터 다시 0.5초


def test_idle_clears_sustain_but_keeps_max_speed():
    j = AccelZoneJudge()
    feed(j, [0.2] * 6)
    j.idle()
    assert j.max_speed == 0.2
    t, _ = first_pass(feed(j, [0.2] * 20, t0=10.0))
    assert abs(t - 10.5) < 1e-9


def test_reset_clears_everything():
    j = AccelZoneJudge()
    feed(j, [0.22] * 20)
    j.reset()
    assert j.max_speed == 0.0 and j.finalize().result == R.FAIL


def ramp(accel, v_max, n):
    return [min(v_max, accel * i * DT) for i in range(n)]


def test_fast_accelerating_driver_passes_within_zone():
    j = AccelZoneJudge()
    res = feed(j, ramp(0.3, 0.22, int(3.0 / DT)))     # 0.22 m/s 를 ~0.7초에 도달
    assert first_pass(res) is not None


def test_slow_accelerating_driver_fails_at_zone_end():
    j = AccelZoneJudge()
    assert first_pass(feed(j, ramp(0.05, 0.22, int(3.0 / DT)))) is None   # 3초간 0.15 m/s 까지만
    assert j.finalize().result == R.FAIL


def test_frame_trigger_requires_consecutive_hits():
    t = ConsecutiveFrameTrigger(3)
    assert [t.update(x) for x in (True, True, False, True, True, True)] == \
        [False, False, False, False, False, True]
    assert t.update(True) is False                    # 트리거 후 카운트 초기화
    t.update(True)
    t.reset()
    assert t.update(True) is False
