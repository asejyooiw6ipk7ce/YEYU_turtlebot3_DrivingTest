"""프레임 인식기 (신호대기/가속구간의 '카메라 프레임 -> 판단' 부분). 교체 대상.

계약
- detect(frame) 은 BGR 이미지(numpy 배열) 한 장을 받아 문자열 라벨을 돌려준다.
- 신호대기 구간: 출발해도 된다고 판단하면 'green', 아니면 그 외(예: 'unknown').
- 가속구간:     가속표지판을 봤다고 판단하면 'blue', 아니면 그 외(예: 'unknown').
- 색상 검출뿐 아니라 CNN/강화학습 정책 등 어떤 방식으로 구현해도 된다.
  (프레임 이력이 필요한 방식은 reset() 에서 내부 상태를 초기화한다.)
- 판정(PASS/FAIL)은 이 클래스가 하지 않는다: SignalJudge / AccelZoneJudge 가 한다.
"""
from abc import ABC, abstractmethod
from dataclasses import dataclass
from typing import Tuple

UNKNOWN = 'unknown'


class FrameRecognizer(ABC):
    def reset(self) -> None:
        """구간 진입 시 호출. 상태가 없으면 구현하지 않아도 된다."""

    @abstractmethod
    def detect(self, frame) -> str: ...


@dataclass(frozen=True)
class ColorThresholdParams:
    label: str                         # 검출 시 돌려줄 라벨 ('green' / 'blue')
    lower_hsv: Tuple[int, int, int]
    upper_hsv: Tuple[int, int, int]
    pixel_threshold: int


class ColorThresholdRecognizer(FrameRecognizer):
    """HSV 범위 안의 픽셀 수가 임계값을 넘으면 label, 아니면 'unknown' (기존 동작 그대로)."""

    def __init__(self, params: ColorThresholdParams):
        self.p = params

    def detect(self, frame) -> str:
        import cv2   # 지연 import: cv2 가 없어도 레지스트리를 쓸 수 있게
        import numpy as np
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, np.array(self.p.lower_hsv), np.array(self.p.upper_hsv))
        return self.p.label if cv2.countNonZero(mask) > self.p.pixel_threshold else UNKNOWN
