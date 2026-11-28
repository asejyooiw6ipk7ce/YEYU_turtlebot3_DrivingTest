"""코스별 주행기 / 구간별 인식기 선택 (노드 코드를 고치지 않고 바꿔 끼우기 위한 최소 레지스트리).

이름 규칙 (주행기, 인식기 공통)
- 'default' (또는 빈 값) : 기본 구현
- 등록된 이름           : register_driver() / register_recognizer() 로 등록한 것
- 'pkg.module:ClassName' : 해당 클래스를 import 해서 사용 (인자 없이 생성 가능해야 함)

기본 구현만 노드가 만든 파라미터(params)를 받는다. 그 외 구현은 스스로 설정을 가진다.
"""
import importlib
from typing import Callable, Dict, Optional

from yeyu_control.course.base import CourseDriver
from yeyu_control.course.crank_driver import CrankDriver
from yeyu_control.course.parking_driver import ParkingDriver
from yeyu_control.course.recognizers import ColorThresholdRecognizer, FrameRecognizer
from yeyu_control.course.s_course_driver import SCourseDriver


class _Registry:
    def __init__(self, kind: str, base: type, defaults: Dict[str, Callable]):
        self.kind, self.base, self.defaults = kind, base, defaults
        self.registered: Dict[str, Dict[str, Callable]] = {s: {} for s in defaults}

    @property
    def stages(self):
        return tuple(self.defaults)

    def _check_stage(self, stage: str) -> None:
        if stage not in self.defaults:
            raise KeyError(f'알 수 없는 구간: {stage} (지원: {self.stages})')

    def register(self, stage: str, name: str, factory: Callable) -> None:
        self._check_stage(stage)
        if name in ('', 'default') or ':' in name:
            raise ValueError(f'등록할 수 없는 이름: {name!r}')
        self.registered[stage][name] = factory

    def resolve(self, stage: str, name: Optional[str]) -> Callable:
        self._check_stage(stage)
        if not name or name == 'default':
            return self.defaults[stage]
        if name in self.registered[stage]:
            return self.registered[stage][name]
        if ':' in name:
            module_name, _, attr = name.partition(':')
            return getattr(importlib.import_module(module_name), attr)
        raise KeyError(f'{stage} 에 등록되지 않은 {self.kind}: {name!r}')

    def create(self, stage: str, name: Optional[str], params=None):
        factory = self.resolve(stage, name)
        obj = factory(params) if factory is self.defaults[stage] else factory()
        if not isinstance(obj, self.base):
            raise TypeError(f'{name!r} 은 {self.base.__name__} 가 아닙니다: {type(obj).__name__}')
        return obj


_drivers = _Registry('주행기', CourseDriver, {
    'TRACING_CRANK': CrankDriver,
    'TRACING_S': SCourseDriver,
    'PARKING': ParkingDriver,
})
_recognizers = _Registry('인식기', FrameRecognizer, {
    'SIGNAL_WAIT': ColorThresholdRecognizer,
    'ACCEL_ZONE': ColorThresholdRecognizer,
})

STAGES = _drivers.stages                      # 주행기 교체 대상 구간
RECOGNIZER_STAGES = _recognizers.stages       # 인식기 교체 대상 구간


def register_driver(stage, name, factory): _drivers.register(stage, name, factory)
def resolve_driver_factory(stage, name): return _drivers.resolve(stage, name)
def create_driver(stage, name='default', params=None): return _drivers.create(stage, name, params)


def register_recognizer(stage, name, factory): _recognizers.register(stage, name, factory)
def resolve_recognizer_factory(stage, name): return _recognizers.resolve(stage, name)
def create_recognizer(stage, name='default', params=None): return _recognizers.create(stage, name, params)
