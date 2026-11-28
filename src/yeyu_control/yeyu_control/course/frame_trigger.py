"""N프레임 연속 검출 트리거 (표지판 인식 등). rclpy 비의존."""


class ConsecutiveFrameTrigger:
    def __init__(self, required_frames: int = 3):
        self.required_frames = required_frames
        self._count = 0

    def reset(self) -> None:
        self._count = 0

    def update(self, detected: bool) -> bool:
        """검출 여부를 넣으면, 연속 required_frames 에 도달한 순간 True (이후 카운트 초기화)."""
        if not detected:
            self._count = 0
            return False
        self._count += 1
        if self._count >= self.required_frames:
            self._count = 0
            return True
        return False
