from yeyu_control.course.signal_judge import SignalJudge
from yeyu_control.states.stage_result import StageResult as R


def test_pass_after_three_consecutive_greens():
    j = SignalJudge()
    j.reset(0.0)
    assert j.update(0.1, 'green').result == R.IN_PROGRESS
    assert j.update(0.2, 'green').result == R.IN_PROGRESS
    v = j.update(0.3, 'green')
    assert v.result == R.PASS and '3프레임' in v.reason


def test_non_green_resets_count():
    j = SignalJudge()
    j.reset(0.0)
    j.update(0.1, 'green')
    j.update(0.2, 'green')
    assert j.update(0.3, 'unknown').result == R.IN_PROGRESS
    assert j.update(0.4, 'green').result == R.IN_PROGRESS
    assert j.update(0.5, 'green').result == R.IN_PROGRESS
    assert j.update(0.6, 'green').result == R.PASS


def test_timeout_fail_is_strict_greater_than_five_seconds():
    j = SignalJudge()
    j.reset(10.0)
    assert j.update(15.0, 'unknown').result == R.IN_PROGRESS      # 정확히 5.0초는 아직
    v = j.update(15.1, 'unknown')
    assert v.result == R.FAIL and '5.1초' in v.reason and '제한 5초' in v.reason


def test_pass_takes_priority_over_timeout_on_same_frame():
    j = SignalJudge()
    j.reset(0.0)
    j.update(1.0, 'green')
    j.update(2.0, 'green')
    assert j.update(9.0, 'green').result == R.PASS


def test_reset_clears_green_count_and_timer():
    j = SignalJudge()
    j.reset(0.0)
    j.update(0.1, 'green')
    j.update(0.2, 'green')
    j.reset(100.0)
    assert j.update(100.1, 'green').result == R.IN_PROGRESS
    assert j.update(103.0, 'unknown').result == R.IN_PROGRESS
