"""가상 차동구동 로봇 + 폐루프 하네스 (rclpy 비의존).

주행기(CourseDriver)와 판정기(CourseJudge)를 실로봇 없이 PC에서 함께 돌려 보기 위한 도구.
센서 모델(IR 배치, 카메라 시야)은 가정값이라 '구조가 맞는지' 확인하는 용도이지,
실제 게인/임계값 튜닝 검증용이 아니다.
"""
import math
from dataclasses import dataclass, field
from typing import Callable, List, Optional, Sequence, Tuple

from yeyu_control.course.base import ArucoObservation, CourseDriver, CourseJudge, SensorFrame
from yeyu_control.states.stage_result import StageResult

Point = Tuple[float, float]


class DiffDriveSim:
    def __init__(self, x=0.0, y=0.0, yaw=0.0):
        self.x, self.y, self.yaw = x, y, yaw

    def step(self, linear: float, angular: float, dt: float) -> None:
        self.x += linear * math.cos(self.yaw) * dt
        self.y += linear * math.sin(self.yaw) * dt
        self.yaw = math.atan2(math.sin(self.yaw + angular * dt),
                              math.cos(self.yaw + angular * dt))


def _seg_dist(p: Point, a: Point, b: Point) -> float:
    ax, ay = a
    bx, by = b
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / L2))
    return math.hypot(p[0] - (ax + t * dx), p[1] - (ay + t * dy))


def dist_to_polyline(p: Point, path: Sequence[Point]) -> float:
    return min(_seg_dist(p, path[i], path[i + 1]) for i in range(len(path) - 1))


def _sensor_world(r: DiffDriveSim, forward: float, lateral: float) -> Point:
    c, s = math.cos(r.yaw), math.sin(r.yaw)
    return (r.x + forward * c - lateral * s, r.y + forward * s + lateral * c)


# ---------------- 코스 / 센서 모델 ----------------
CRANK_PATH: List[Point] = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (2.0, 1.0)]   # 좌회전 후 우회전


def s_course_path(amplitude=0.25, wavelength=2.0, n=200) -> List[Point]:
    return [(wavelength * i / n, amplitude * math.sin(2 * math.pi * i / n)) for i in range(n + 1)]


def make_ir_sensor(path: Sequence[Point], line_width=0.02, forward=0.045, spacing=0.03):
    """IR 3센서. 센서-차축 거리(forward)를 creep 거리(0.045m)와 맞춰 둔 가정."""
    half = line_width / 2

    def sensor(r: DiffDriveSim, t: float) -> SensorFrame:
        ir = tuple(int(dist_to_polyline(_sensor_world(r, forward, lat), path) < half)
                   for lat in (+spacing, 0.0, -spacing))     # (좌, 중, 우)
        return SensorFrame(ir=ir, yaw=r.yaw, odom_received=True)
    return sensor


def make_camera_sensor(path: Sequence[Point], lookahead=0.25, half_view=0.25):
    """카메라 라인 오프셋. +는 라인이 로봇 오른쪽에 있음(드라이버: angular=-gain*offset)."""
    last_seen = [None]

    def sensor(r: DiffDriveSim, t: float) -> SensorFrame:
        if last_seen[0] is None:
            last_seen[0] = t
        look = _sensor_world(r, lookahead, 0.0)
        c, s = math.cos(r.yaw), math.sin(r.yaw)
        # 룩어헤드 지점에서 가장 가까운 라인 점의 로봇 좌표계 횡방향 성분
        best = min(path, key=lambda q: math.hypot(q[0] - look[0], q[1] - look[1]))
        lat_left = -(best[0] - r.x) * s + (best[1] - r.y) * c
        offset = None
        if math.hypot(best[0] - look[0], best[1] - look[1]) <= half_view and abs(lat_left) <= half_view:
            offset = max(-1.0, min(1.0, -lat_left / half_view))
            last_seen[0] = t
        return SensorFrame(yaw=r.yaw, odom_received=True,
                           line_offset=offset, line_last_seen=last_seen[0])
    return sensor


def make_marker_sensor(marker_xy: Point, fov_half_rad=0.5, max_range=4.0, min_range=0.05):
    """ArUco 관측 모델. 시야에서 벗어나도 마지막 관측과 시각을 유지한다 (노드의 latest_observation 과 동일)."""
    last = {'obs': None, 'time': None}

    def sensor(r: DiffDriveSim, t: float) -> SensorFrame:
        dx, dy = marker_xy[0] - r.x, marker_xy[1] - r.y
        c, s = math.cos(r.yaw), math.sin(r.yaw)
        forward = dx * c + dy * s
        left = -dx * s + dy * c
        x_m, z_m = -left, forward
        bearing = math.atan2(x_m, max(z_m, 1e-6))
        if min_range < z_m < max_range and abs(bearing) <= fov_half_rad:
            last['obs'] = ArucoObservation(
                marker_id=5, x_m=x_m, y_m=0.0, z_m=z_m, bearing_rad=bearing,
                marker_normal_yaw_rad=0.0, center_x=0.0, center_y=0.0,
                image_width=640, image_height=480, area=0.0)
            last['time'] = t
        return SensorFrame(yaw=r.yaw, odom_received=True,
                           marker=last['obs'], marker_time=last['time'])
    return sensor


# ---------------- 폐루프 하네스 ----------------
@dataclass
class RunResult:
    result: StageResult
    reason: str
    elapsed_sec: float
    trace: List[Tuple[float, float, float]] = field(default_factory=list)   # (t, x, y)
    states: set = field(default_factory=set)                                  # 방문한 driver.state


def run_closed_loop(driver: CourseDriver, judge: Optional[CourseJudge], sensor: Callable,
                    robot: DiffDriveSim, *, dt=0.02, control_dt=0.05,
                    max_sec=400.0, t0=1000.0) -> RunResult:
    driver.reset(t0)
    if judge is not None:
        judge.reset(t0)
    t = t0
    cmd = (0.0, 0.0)
    next_ctl = t0
    res = RunResult(StageResult.IN_PROGRESS, '', 0.0)
    while t - t0 < max_sec:
        if t >= next_ctl:
            next_ctl += control_dt
            out = driver.step(t, sensor(robot, t))
            if hasattr(driver, 'state'):
                res.states.add(driver.state)
            if out.cmd is not None:
                cmd = (out.cmd.linear, out.cmd.angular)
            if out.abort_reason:
                res.result, res.reason = StageResult.FAIL, f'주행기 중단: {out.abort_reason}'
                break
            if getattr(out, 'done', False):
                res.result, res.reason = StageResult.PASS, '주행기 완료 선언'
                break
            if getattr(out, 'failed', False):
                res.result, res.reason = StageResult.FAIL, f'주행기 실패 선언: {getattr(out, "fail_reason", "")}'
                break
            if judge is not None:
                v = judge.update(t, robot.x, robot.y)
                if v.result != StageResult.IN_PROGRESS:
                    res.result, res.reason = v.result, v.reason
                    break
        robot.step(cmd[0], cmd[1], dt)
        res.trace.append((t - t0, robot.x, robot.y))
        t += dt
    else:
        res.reason = '시뮬레이션 최대 시간 초과'
    res.elapsed_sec = t - t0
    return res
