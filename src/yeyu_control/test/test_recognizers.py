import numpy as np
import pytest

from yeyu_control.course.accel_judge import AccelZoneJudge
from yeyu_control.course.examples import AlwaysDetectRecognizer, NeverDetectRecognizer
from yeyu_control.course.frame_trigger import ConsecutiveFrameTrigger
from yeyu_control.course.recognizers import ColorThresholdParams, ColorThresholdRecognizer
from yeyu_control.course.registry import (
    RECOGNIZER_STAGES, create_recognizer, register_recognizer, resolve_recognizer_factory)
from yeyu_control.course.signal_judge import SignalJudge
from yeyu_control.states.stage_result import StageResult as R

GREEN = ColorThresholdParams('green', (35, 40, 40), (90, 255, 255), 300)
BLUE = ColorThresholdParams('blue', (95, 80, 50), (130, 255, 255), 300)


def image_with(bgr, size=30, shape=(120, 160)):
    img = np.zeros((*shape, 3), np.uint8)
    img[:size, :size] = bgr
    return img


def test_default_recognizers_come_from_registry():
    assert RECOGNIZER_STAGES == ('SIGNAL_WAIT', 'ACCEL_ZONE')
    assert isinstance(create_recognizer('SIGNAL_WAIT', 'default', GREEN), ColorThresholdRecognizer)
    assert create_recognizer('ACCEL_ZONE', '', BLUE).p.label == 'blue'


@pytest.mark.parametrize('params,bgr,expected', [
    (GREEN, (0, 255, 0), 'green'),
    (GREEN, (255, 0, 0), 'unknown'),      # 파란색은 초록으로 인식하지 않음
    (BLUE, (255, 0, 0), 'blue'),
    (BLUE, (0, 255, 0), 'unknown'),
])
def test_color_recognizer_on_synthetic_images(params, bgr, expected):
    pytest.importorskip('cv2')
    assert ColorThresholdRecognizer(params).detect(image_with(bgr)) == expected


def test_color_recognizer_pixel_threshold():
    pytest.importorskip('cv2')
    r = ColorThresholdRecognizer(GREEN)
    assert r.detect(image_with((0, 255, 0), size=10)) == 'unknown'   # 100px < 300
    assert r.detect(image_with((0, 255, 0), size=18)) == 'green'     # 324px > 300


def test_errors_are_explicit():
    with pytest.raises(KeyError):
        resolve_recognizer_factory('PARKING', 'default')
    with pytest.raises(KeyError):
        resolve_recognizer_factory('SIGNAL_WAIT', 'nope')
    with pytest.raises(TypeError):
        create_recognizer('SIGNAL_WAIT', 'yeyu_control.course.signal_judge:SignalJudge')


def test_import_path_and_registered_name():
    r = create_recognizer('SIGNAL_WAIT', 'yeyu_control.course.examples:NeverDetectRecognizer')
    assert isinstance(r, NeverDetectRecognizer)
    register_recognizer('ACCEL_ZONE', 'always_blue', lambda: AlwaysDetectRecognizer('blue'))
    assert create_recognizer('ACCEL_ZONE', 'always_blue').detect(None) == 'blue'


# ---- 노드 흐름 재현: 인식기 -> 판정기 (인식기만 바꿔 같은 판정기로 채점) ----
def run_signal(recognizer, frames=100, dt=0.1):
    judge = SignalJudge()
    judge.reset(0.0)
    for i in range(frames):
        v = judge.update(i * dt, recognizer.detect(None))
        if v.result != R.IN_PROGRESS:
            return v
    return v


def test_swapped_signal_recognizer_same_judge():
    assert run_signal(AlwaysDetectRecognizer('green')).result == R.PASS
    assert run_signal(NeverDetectRecognizer()).result == R.FAIL       # 5초 초과


def test_swapped_speed_sign_recognizer_changes_trigger():
    def triggered(recognizer):
        trigger = ConsecutiveFrameTrigger(3)
        return any(trigger.update(recognizer.detect(None) == 'blue') for _ in range(5))
    assert triggered(AlwaysDetectRecognizer('blue')) is True
    assert triggered(NeverDetectRecognizer()) is False


def test_speed_judge_ignores_recognizer_and_uses_measured_speed_only():
    judge = AccelZoneJudge()
    results = [judge.update(i * 0.05, 0.22) for i in range(30)]
    assert any(r.result == R.PASS for r in results)
