"""ArUco 마커 기반 주차 기준 주행기 (탐색 -> 접근 -> 정렬 -> 최종접근, 복구 포함). rclpy 비의존.

driving_waypoint_node.py 의 parking_control_loop / _handle_parking_* 로직을 동작 변경 없이 옮긴 것.
마커 검출(ArUco 인식)은 노드에 남기고, 이 클래스는 관측값(ArucoObservation)만 입력으로 받는다.

주의: DONE/FAILED 는 이 주행기가 스스로 선언한다 (카메라 추정 거리 기준).
      위치(tf) 기반 객관 판정은 아직 없다.
"""
import math
from dataclasses import dataclass
from typing import Optional

from yeyu_control.course.base import (
    ArucoObservation, CourseDriver, DriveCommand, DriveOutput, SensorFrame)
from yeyu_control.states.parking_state import ParkingState


@dataclass(frozen=True)
class ParkingParams:
    pre_dock_distance_m: float = 0.50
    pre_dock_tolerance_m: float = 0.06
    parking_stop_distance_m: float = 0.18
    final_lateral_limit_m: float = 0.035
    final_bearing_limit_rad: float = 0.060
    max_approach_speed_mps: float = 0.070
    min_approach_speed_mps: float = 0.018
    final_approach_speed_mps: float = 0.025
    max_angular_speed_rps: float = 0.80
    max_reverse_speed_mps: float = 0.040
    k_z: float = 0.45
    k_bearing: float = 1.80
    k_final_bearing: float = 1.20
    k_final_lateral: float = 0.90
    search_angular_speed_rps: float = 0.28
    marker_lost_timeout_sec: float = 2.0
    stale_stop_timeout_sec: float = 0.8
    recovery_backup_time_sec: float = 1.20
    max_retry_count: int = 3
    max_parking_time_sec: float = 60.0


@dataclass
class ParkingOutput(DriveOutput):
    done: bool = False            # 주차 완료 선언 (한 번만 True)
    failed: bool = False          # 주차 실패 상태 (FAILED 동안 매 step True)
    fail_reason: str = ''


def _clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


_STOP = DriveCommand(0.0, 0.0)
_TRACKING_STATES = (ParkingState.APPROACH_PRE_DOCK, ParkingState.ALIGN_AXIS,
                    ParkingState.FINAL_APPROACH)


class ParkingDriver(CourseDriver):
    def __init__(self, params: Optional[ParkingParams] = None):
        self.p = params or ParkingParams()
        self.last_tracking_angular_z = 0.0   # reset 해도 유지 (원본에서도 노드 수명 동안 유지)
        self.reset(0.0)

    def reset(self, now: float = 0.0) -> None:
        self.state = ParkingState.SEARCH_MARKER
        self._state_enter = now
        self._start = now
        self.retry_count = 0

    # ------------------------------------------------------------
    def step(self, now: float, s: SensorFrame) -> ParkingOutput:
        p = self.p
        out = ParkingOutput()
        self._obs = s.marker
        self._marker_time = s.marker_time

        if now - self._start > p.max_parking_time_sec:
            if self.state not in (ParkingState.DONE, ParkingState.FAILED):
                self._transition(now, ParkingState.FAILED, 'max parking time exceeded', out)

        if self.state == ParkingState.DONE:
            out.cmd = _STOP
            return out
        if self.state == ParkingState.FAILED:
            out.failed = True
            out.fail_reason = f'재시도 {self.retry_count}/{p.max_retry_count}회 소진, 마커 정렬 실패'
            out.cmd = _STOP
            return out

        if self.state == ParkingState.SEARCH_MARKER:
            self._search(now, out)
        elif self.state == ParkingState.APPROACH_PRE_DOCK:
            self._approach_pre_dock(now, out)
        elif self.state == ParkingState.ALIGN_AXIS:
            self._align(now, out)
        elif self.state == ParkingState.FINAL_APPROACH:
            self._final(now, out)
        elif self.state == ParkingState.RECOVERY:
            self._recovery(now, out)
        return out

    # ---- helpers ----
    def _age(self, now: float) -> float:
        return float('inf') if self._marker_time is None else now - self._marker_time

    def _valid_observation(self, now: float) -> Optional[ArucoObservation]:
        if self._obs is None:
            return None
        if self._age(now) > self.p.marker_lost_timeout_sec:
            return None
        return self._obs

    def _tracking_observation(self, now, lost_reason, out) -> Optional[ArucoObservation]:
        if self._obs is None:
            out.cmd = _STOP
            self._start_recovery(now, lost_reason, out)
            return None
        age = self._age(now)
        if age > self.p.marker_lost_timeout_sec:
            out.cmd = _STOP
            self._start_recovery(now, lost_reason, out)
            return None
        if age > self.p.stale_stop_timeout_sec:
            out.cmd = _STOP
            out.throttled_infos.append(f'waiting for marker reacquisition, age={age:.2f}s')
            return None
        return self._obs

    def _publish(self, out: ParkingOutput, linear: float, angular: float) -> None:
        p = self.p
        linear = _clamp(linear, -p.max_reverse_speed_mps, p.max_approach_speed_mps)
        angular = _clamp(angular, -p.max_angular_speed_rps, p.max_angular_speed_rps)
        if self.state in _TRACKING_STATES and abs(angular) > 0.01:
            self.last_tracking_angular_z = angular
        out.cmd = DriveCommand(linear, angular)

    def _approach_angular(self, obs: ArucoObservation) -> float:
        return _clamp(-self.p.k_bearing * obs.bearing_rad,
                      -self.p.max_angular_speed_rps, self.p.max_angular_speed_rps)

    def _transition(self, now, new_state, reason, out) -> None:
        if self.state == new_state:
            return
        old = self.state
        self.state = new_state
        self._state_enter = now
        out.infos.append(f'PARKING STATE: {old.value} -> {new_state.value}. reason={reason}')

    def _start_recovery(self, now, reason, out) -> None:
        self.retry_count += 1
        self._transition(now, ParkingState.RECOVERY, reason, out)

    # ---- states ----
    def _search(self, now, out) -> None:
        if self._valid_observation(now) is not None:
            out.cmd = _STOP
            self._transition(now, ParkingState.APPROACH_PRE_DOCK, 'marker acquired', out)
            return

        elapsed = now - self._state_enter
        if self.last_tracking_angular_z > 0.0:
            initial_direction = -1.0
        elif self.last_tracking_angular_z < 0.0:
            initial_direction = 1.0
        else:
            initial_direction = 1.0

        if elapsed < 2.0:
            direction = initial_direction
        else:
            search_phase = int((elapsed - 2.0) / 60.0)
            direction = -initial_direction if search_phase % 2 == 0 else initial_direction

        angular = direction * min(self.p.search_angular_speed_rps, 0.12)
        out.cmd = DriveCommand(0.0, angular)
        out.throttled_infos.append(
            f'SEARCH_MARKER: direction={direction:+.0f}, angular_z={angular:+.3f}')

    def _approach_pre_dock(self, now, out) -> None:
        p = self.p
        obs = self._tracking_observation(now, 'marker lost during pre-dock approach', out)
        if obs is None:
            return
        distance_error = obs.z_m - p.pre_dock_distance_m
        if abs(distance_error) <= p.pre_dock_tolerance_m:
            self._transition(now, ParkingState.ALIGN_AXIS, 'pre-dock distance reached', out)
            out.cmd = _STOP
            return
        linear = p.k_z * distance_error
        if linear > 0.0:
            linear = max(p.min_approach_speed_mps, linear)
        linear = _clamp(linear, -p.max_reverse_speed_mps, p.max_approach_speed_mps)
        angular = self._approach_angular(obs)
        self._publish(out, linear, angular)
        out.throttled_infos.append(
            f'APPROACH_PRE_DOCK: z={obs.z_m:.3f}, x={obs.x_m:.3f}, '
            f'bearing={obs.bearing_rad:.3f}, cmd=({linear:.3f}, {angular:.3f})')

    def _align(self, now, out) -> None:
        p = self.p
        obs = self._tracking_observation(now, 'marker lost during align', out)
        if obs is None:
            return
        aligned = (abs(obs.x_m) <= p.final_lateral_limit_m
                   and abs(obs.bearing_rad) <= p.final_bearing_limit_rad)
        if aligned:
            self._transition(now, ParkingState.FINAL_APPROACH, 'axis aligned', out)
            out.cmd = _STOP
            return
        angular = _clamp(self._approach_angular(obs), -0.08, 0.08)
        linear = 0.012 if abs(obs.bearing_rad) <= 0.12 else 0.0
        self._publish(out, linear, angular)
        self.last_tracking_angular_z = angular

    def _final(self, now, out) -> None:
        p = self.p
        obs = self._tracking_observation(now, 'marker lost during final approach', out)
        if obs is None:
            return
        if abs(obs.x_m) > p.final_lateral_limit_m * 2:
            self._transition(now, ParkingState.ALIGN_AXIS, 'final lateral error too large', out)
            out.cmd = _STOP
            return
        if abs(obs.bearing_rad) > p.final_bearing_limit_rad * 2:
            self._transition(now, ParkingState.ALIGN_AXIS, 'final bearing error too large', out)
            out.cmd = _STOP
            return

        if obs.z_m <= p.parking_stop_distance_m:
            out.cmd = _STOP
            self._transition(now, ParkingState.DONE, 'parking distance reached', out)
            out.done = True
            return

        angular = -p.k_final_bearing * obs.bearing_rad - p.k_final_lateral * obs.x_m
        angular = _clamp(angular, -p.max_angular_speed_rps * 0.5, p.max_angular_speed_rps * 0.5)
        self._publish(out, p.final_approach_speed_mps, angular)
        out.throttled_infos.append(
            f'FINAL_APPROACH: z={obs.z_m:.3f}, x={obs.x_m:.3f}, '
            f'bearing={obs.bearing_rad:.3f}, cmd=({p.final_approach_speed_mps:.3f}, {angular:.3f})')

    def _recovery(self, now, out) -> None:
        p = self.p
        elapsed = now - self._state_enter
        if elapsed < p.recovery_backup_time_sec:
            self._publish(out, -p.max_reverse_speed_mps, 0.0)
            out.throttled_infos.append(
                f'RECOVERY_BACKUP: backing up, retry={self.retry_count}/{p.max_retry_count}')
            return
        if self.retry_count >= p.max_retry_count:
            self._transition(now, ParkingState.FAILED, 'retry count exceeded', out)
            out.cmd = _STOP
            return
        self._transition(now, ParkingState.SEARCH_MARKER, 'recovery finished', out)
