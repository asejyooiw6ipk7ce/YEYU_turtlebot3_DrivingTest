"""코스별 주행기 선택 (노드 코드를 고치지 않고 주행기를 바꿔 끼우기 위한 최소 레지스트리).

주행기 이름 규칙
- 'default' (또는 빈 값) : 기본 주행기 (CrankDriver / SCourseDriver / ParkingDriver)
- 등록된 이름           : register_driver() 로 등록한 것
- 'pkg.module:ClassName' : 해당 클래스를 import 해서 사용 (인자 없이 생성 가능해야 함)

기본 주행기만 노드가 만든 파라미터(params)를 받는다. 그 외 주행기는 스스로 설정을 가진다.
"""
import importlib
from typing import Callable, Dict, Optional

from yeyu_control.course.base import CourseDriver
from yeyu_control.course.crank_driver import CrankDriver
from yeyu_control.course.parking_driver import ParkingDriver
from yeyu_control.course.s_course_driver import SCourseDriver

STAGES = ('TRACING_CRANK', 'TRACING_S', 'PARKING')

_DEFAULTS: Dict[str, Callable[..., CourseDriver]] = {
    'TRACING_CRANK': CrankDriver,
    'TRACING_S': SCourseDriver,
    'PARKING': ParkingDriver,
}
_REGISTERED: Dict[str, Dict[str, Callable[..., CourseDriver]]] = {s: {} for s in STAGES}


def register_driver(stage: str, name: str, factory: Callable[..., CourseDriver]) -> None:
    if stage not in STAGES:
        raise KeyError(f'알 수 없는 구간: {stage} (지원: {STAGES})')
    if name in ('', 'default') or ':' in name:
        raise ValueError(f'등록할 수 없는 이름: {name!r}')
    _REGISTERED[stage][name] = factory


def resolve_driver_factory(stage: str, name: Optional[str]) -> Callable[..., CourseDriver]:
    if stage not in STAGES:
        raise KeyError(f'알 수 없는 구간: {stage} (지원: {STAGES})')
    if not name or name == 'default':
        return _DEFAULTS[stage]
    if name in _REGISTERED[stage]:
        return _REGISTERED[stage][name]
    if ':' in name:
        module_name, _, attr = name.partition(':')
        return getattr(importlib.import_module(module_name), attr)
    raise KeyError(f'{stage} 에 등록되지 않은 주행기: {name!r}')


def create_driver(stage: str, name: Optional[str] = 'default', params=None) -> CourseDriver:
    factory = resolve_driver_factory(stage, name)
    driver = factory(params) if factory is _DEFAULTS[stage] else factory()
    if not isinstance(driver, CourseDriver):
        raise TypeError(f'{name!r} 은 CourseDriver 가 아닙니다: {type(driver).__name__}')
    return driver
