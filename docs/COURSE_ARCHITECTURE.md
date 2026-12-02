# 코스 주행기/판정기 분리 구조

`driving_waypoint_node.py` 한 파일에 섞여 있던 **코스별 주행 로직**과 **성공/실패 판정 로직**을
ROS와 무관한 순수 Python 패키지 `yeyu_control/course/` 로 분리한 결과를 정리한 문서입니다.

> **현재 상태**: 순수 로직은 PC에서 pytest 81개로 검증됨. **노드(`driving_waypoint_node.py`)는 실로봇/`rclpy` 환경에서 실행해 보지 못했습니다.**
> 실로봇 회귀 확인 전에는 `main` 에 합치지 않는 것을 권장합니다.

---

## 1. 왜 분리했나

서비스 목적은 **자체 주행을 개발하는 로봇 회사가 실도로 테스트 전에 주행 능력을 사전 검증**하는 것입니다.
검증 구조가 성립하려면 다음이 분리되어야 합니다.

| 역할 | 성격 | 이 프로젝트에서 |
|---|---|---|
| **주행기** (센서 → 속도 명령) | 고객사가 바꿔 끼우는 대상 | `CourseDriver` 구현체 |
| **판정기** (객관 입력 → PASS/FAIL) | 고정된 채점 기준 | `ArrivalJudge`, `AccelZoneJudge` 등 |
| **노드** (ROS 입출력, 구간 진행, 보고) | 서비스 골격 | `driving_waypoint_node.py` |

분리 전에는 위 셋이 한 클래스(2,174줄)에 섞여 있어 주행 코드를 교체할 수 없었습니다.

---

## 2. 폴더 구조

```
src/yeyu_control/
├── yeyu_control/
│   ├── driving_waypoint_node.py     # 노드 1개 (2,174줄 → 1,898줄, 커밋 13d05a0 기준). 구간 진행/보고/TTS/LED/Nav2
│   ├── states/                      # 기존 enum (변경 없음)
│   │   ├── driving_mode.py
│   │   ├── linecourse_state.py
│   │   ├── parking_state.py
│   │   └── stage_result.py          # IN_PROGRESS / PASS / FAIL
│   └── course/                      # ★ 신규: rclpy 비의존 순수 Python
│       ├── base.py                  # 인터페이스와 데이터 타입
│       ├── crank_driver.py          # 크랭크 주행기 (IR 3센서)
│       ├── s_course_driver.py       # S자 주행기 (카메라 오프셋 P제어)
│       ├── parking_driver.py        # 주차 주행기 (ArUco 상태머신)
│       ├── arrival_judge.py         # 위치 기반 도착 판정 (크랭크/S자 공용)
│       ├── signal_judge.py          # 신호대기 판정
│       ├── accel_judge.py           # 가속구간 속도 판정
│       ├── frame_trigger.py         # N프레임 연속 검출 트리거
│       ├── recognizers.py           # 프레임 인식기 인터페이스 + 색상 검출 기본 구현
│       ├── registry.py              # 코스별 주행기 / 구간별 인식기 선택 (파라미터로 교체)
│       ├── examples.py              # 교체용 예시 주행기 (직진만 하는 StraightDriver)
│       └── sim.py                   # 가상 차동구동 로봇 + 폐루프 하네스 (테스트용)
└── test/
    ├── test_crank_driver.py
    ├── test_s_course_driver.py
    ├── test_parking_driver.py
    ├── test_arrival_judge.py
    ├── test_signal_judge.py
    ├── test_registry.py
    ├── test_recognizers.py
    ├── test_accel_judge.py
    └── test_closed_loop_sim.py      # 주행기+판정기 폐루프 (크랭크/S자/주차/주행기 교체)
```

---

## 3. 구간별 역할 배치

| 구간 | 주행기 (교체 대상) | 판정기 (고정 기준) | 노드에 남은 것 |
|---|---|---|---|
| 크랭크 | `CrankDriver` | `ArrivalJudge` (위치) | IR/odom 수집, tf 조회, 결과 보고, 다음 waypoint 전환 |
| S자 | `SCourseDriver` | `ArrivalJudge` (위치) | 카메라 인식(`_detect_s_line_offset`), tf 조회, 보고 |
| 신호대기 | **인식기** `ColorThresholdRecognizer` (`signal_recognizer`) | `SignalJudge` | 보고, TTS |
| 가속구간 | **인식기** `ColorThresholdRecognizer` (`speed_sign_recognizer`) + Nav2 속도 설정 | `AccelZoneJudge` (오도메트리 속도) | `ConsecutiveFrameTrigger` 호출, 속도/팽창반경 설정 |
| 주차 | `ParkingDriver` | **없음** (주행기가 DONE/FAILED 선언) | ArUco 검출, 보고, 다음 waypoint 전환 |

노드는 여전히 **하나**입니다. 코스별 ROS 노드가 생긴 것이 아니라, 노드가 호출하는 **일반 Python 클래스**가 늘어난 구조입니다.

---

## 4. 인터페이스 (`course/base.py`)

```python
@dataclass(frozen=True)
class SensorFrame:                 # 주행기 입력
    ir: (int,int,int)              # IR 좌/중/우
    yaw: float; odom_received: bool
    line_offset: float | None      # 카메라 라인 오프셋
    line_last_seen: float | None
    marker: ArucoObservation | None
    marker_time: float | None

DriveCommand(linear, angular)      # 속도 명령

@dataclass
class DriveOutput:                 # 주행기 출력
    cmd: DriveCommand | None       # None 이면 이번 tick 발행 안 함
    abort_reason: str | None       # 주행기 자체 중단 사유 (크랭크/S자)
    infos, warns, throttled_infos  # 노드가 로그로 출력
# ParkingOutput(DriveOutput) 는 done / failed / fail_reason 추가

JudgeResult(result: StageResult, reason: str)

class CourseDriver(ABC):  reset(now) ; step(now, SensorFrame) -> DriveOutput
class CourseJudge(ABC):   reset(now) ; update(now, x, y)      -> JudgeResult
```

입력이 위치가 아닌 판정기는 별도 시그니처를 씁니다.

| 클래스 | 호출 |
|---|---|
| `SignalJudge` | `update(now, color) -> JudgeResult` |
| `AccelZoneJudge` | `update(now, linear_x)`, `idle()`, `finalize()`, `reset()` |
| `ConsecutiveFrameTrigger` | `update(detected: bool) -> bool` |

시간은 모두 **초 단위 숫자**로 전달합니다 (`rclpy` Clock 비의존).

---

## 5. 노드 안에서의 흐름 (크랭크 예)

```
on_ir_sensor / on_odom ──► self.ir_*, self.current_yaw
                                  │
crank_control_loop (타이머)       ▼
  SensorFrame(ir, yaw, ...) ──► CrankDriver.step(now, frame) ──► DriveOutput
        │                                                          │ cmd → publish_cmd
        │                                                          │ abort_reason → _on_crank_failed
        └─ tf(map→base_link) ──► ArrivalJudge.update(now, x, y) ──► PASS → _on_crank_done
                                                                    FAIL → _on_crank_failed
```

- 주행기는 "계산기"입니다. 토픽 발행, 타이머, tf, 결과 보고, TTS, 다음 구간 전환은 노드가 합니다.
- 주행기/판정기 인스턴스는 `_reset_crank_state()`, `_reset_s_course_state()`, `_reset_parking_state()` 에서 만들어집니다. 주행기는 `registry.create_driver()` 로 **파라미터 이름**에 따라 선택됩니다 (아래 5.1).

### 5.1 주행기 교체 방법 (노드 코드 수정 불필요)

ROS 파라미터로 코스별 주행기를 고릅니다. 기본값은 모두 `default`.

| 파라미터 | 대상 구간 |
|---|---|
| `crank_driver` | 크랭크 |
| `s_course_driver` | S자 |
| `parking_driver` | 주차 |

값 형식: `default` / `register_driver()` 로 등록한 이름 / `패키지.모듈:클래스명` (인자 없이 생성 가능해야 함).

```bash
ros2 run yeyu_control driving_waypoint_node --ros-args \
  -p crank_driver:=yeyu_control.course.examples:StraightDriver
```

- 잘못된 이름/경로는 **노드 시작 시점에 바로 실패**합니다.
- 교체 주행기는 `CourseDriver` 를 상속해야 하며(아니면 `TypeError`), 판정기는 그대로 적용됩니다.
- 크랭크: 교체 주행기에 `state` 속성이 없으면 도착 판정은 항상 수행됩니다.
- 주차: 교체 주행기는 `ParkingOutput`(`done`/`failed`) 을 반환해야 구간이 끝납니다. `retry_count`, `state` 는 있으면 대시보드/디버그 이미지에 표시됩니다.
- 기본 주행기만 노드가 만든 설정값(`CrankParams` 등)을 받습니다. 교체 주행기는 자체 설정을 가집니다.
- 신호대기/가속구간은 주행기가 아니라 **인식기** 를 교체합니다 (아래 5.2).

### 5.2 인식기 교체 (신호대기 / 가속구간)

두 구간의 "카메라 프레임 → 판단" 부분(기존 HSV 색상 검출)을 `FrameRecognizer` 로 분리했습니다.
색상 검출 대신 CNN, 강화학습 정책 등 다른 방식으로 바꿔 끼울 수 있습니다.

| 파라미터 | 대상 구간 | 계약 |
|---|---|---|
| `signal_recognizer` | 신호대기 | 출발해도 된다고 판단하면 `'green'`, 아니면 그 외 문자열 |
| `speed_sign_recognizer` | 가속구간 | 가속표지판을 봤다고 판단하면 `'blue'`, 아니면 그 외 문자열 |

```python
class MyRecognizer(FrameRecognizer):
    def reset(self): ...                 # 구간 진입 시 호출 (프레임 이력 초기화 등, 선택)
    def detect(self, frame) -> str: ...  # BGR numpy 이미지 1장 -> 라벨
```

```bash
ros2 run yeyu_control driving_waypoint_node --ros-args \
  -p signal_recognizer:=my_pkg.my_module:MyRecognizer
```

- 인식기는 **판단만** 하고 PASS/FAIL 은 `SignalJudge` / `AccelZoneJudge` 가 합니다.
- 인식기 안에서 예외가 나면 노드가 로그를 남기고 `'unknown'`(미검출)으로 처리합니다.
- 가속구간의 PASS/FAIL 은 인식기와 무관하게 **오도메트리 실측 속도**로만 정해집니다.
- 강화학습 정책처럼 **행동(속도 명령)을 내는 방식**을 그대로 쓰려면 인식기가 아니라 주행기 수준의 제어권 이양이 필요합니다. 현재는 정책의 "출발/가속 결정"을 라벨로 변환해 쓰는 방식만 지원합니다.

---

## 6. 테스트

| 파일 | 내용 |
|---|---|
| 단위 테스트 6개 파일 | 주행기/판정기 규칙 (IR 조합별 명령, 회전, 라인 이탈, 주차 상태 전이, 속도 유지/하락, 제한시간 등) |
| `test_recognizers.py` | 색상 인식기(합성 이미지), 인식기 선택/오류, **인식기만 바꿔 같은 판정기로 채점** |
| `test_registry.py` | 이름/임포트 경로로 주행기 선택, 오류 처리, **이름만 바꿔 같은 판정기로 채점** |
| `test_closed_loop_sim.py` | 가상 로봇 폐루프: 크랭크 완주, S자 완주, 주차 4종, **대체 주행기(직진/웨이포인트)를 동일 판정기로 채점** |

실행 (`rclpy` 불필요):

```bash
cd src/yeyu_control
python3 -m pytest test -q --ignore=test/test_copyright.py --ignore=test/test_flake8.py --ignore=test/test_pep257.py
```

`sim.py` 의 센서 모델(IR 배치, 카메라 시야, 마커 관측)은 **가정값**입니다. 구조 검증용이며 게인/임계값 튜닝 검증이 아닙니다.

---

## 7. 원본과 달라진 동작 (전수)

| # | 변경 | 영향 |
|---|---|---|
| 1 | 크랭크: 주행기 실패 직후 같은 tick 의 도착 판정을 건너뜀 | FAIL 직후 PASS 중복 보고 가능성 제거 (드문 경우) |
| 2 | `CRANK_TIME_LIMIT_SEC`, `S_TIME_LIMIT_SEC` 추가 (기본 `None` = 비활성) | 기본값에서는 변화 없음. 켜면 판정기가 제한시간 FAIL |
| 3 | S자: 도착 판정 후 `DONE`/`FAILED` 모두 확인 | 제한시간 비활성 상태에서는 변화 없음 |
| 4 | 주차: 일부 정지 명령이 `enable_motion=False` 일 때 발행되지 않음 | 디버그 모드에서만 차이 |
| 5 | 주차: 탐색 회전 명령도 `publish_cmd` 클램프를 거침 | 기본 최대 각속도 0.8 에서는 영향 없음 |
| 6 | `CourseDriver.reset()` → `reset(now)` | 내부 API 변경 |
| 7 | 신호대기/가속구간 인식기 예외를 노드가 잡아 `'unknown'`(미검출)으로 처리 (`_run_recognizer`) | 기본 색상 검출은 예외가 거의 없어 영향 작음. 교체 인식기 보호용 |
| 8 | 구간 진입 시 `signal_recognizer.reset()` / `speed_sign_recognizer.reset()` 호출 | 기본 구현은 `reset()` 이 비어 있어 영향 없음 |
| 9 | 주차 주행기를 노드 수명 동안 1개만 만들고 `reset(now)` 로 재사용 | 원본의 `last_tracking_angular_z` 재시도 간 유지 동작을 보존하려는 것 |
| 10 | 판정기가 FAIL 을 낼 수 있는 경로(`time_limit_sec`) 추가 | 기본 `None` 이라 비활성 |

---

## 8. 미해결 / 후속 과제

1. **실로봇 회귀 확인** (노드 연결부, 타이머/락, 센서 타이밍은 미검증).
2. **주차에는 객관 판정기가 없음.** DONE/FAILED 를 주행기가 카메라 추정 거리(`z <= 0.18m`)로 선언합니다.
   마커 법선 방향(`marker_normal_yaw_rad`)은 원본에서도 쓰이지 않아 "직각"은 검증되지 않습니다.
   위치(tf) 기반 판정기를 만들려면 주차 칸의 정답 위치 데이터가 필요합니다.
3. **신호대기 PASS 는 인식기 출력에 의존.** 객관 판정에는 신호등의 실제 상태(정답값)가 필요합니다.
4. **가속구간 대기에 제한시간이 없음.** 표지판을 인식하지 못하면 `IN_PROGRESS` 로 무한 대기합니다.
5. **크랭크/S자의 주행기 자체 중단(`abort_reason`)은 레거시.** 외부 주행기에는 `abort_reason` 이 없으므로 판정기의 제한시간(실측 후 설정)이 필요합니다.
6. **외부(고객사) 주행기 연결(ROS 토픽 어댑터)은 미구현.** 현재 교체는 같은 프로세스의 Python 클래스만 가능합니다. 고객사 주행기의 형태가 정해지면 `CourseDriver` 구현체로 어댑터를 추가하면 됩니다.
7. 가속구간의 가속 동작은 Nav2 최대 속도 설정(`set_speed(0.22)`)이라 교체할 주행기 클래스가 없음. 인식기만 교체 가능.
8. 신호대기 PASS 는 인식기 출력에 의존함 (3번과 동일 문제). 가속구간 표지판 대기에는 제한시간이 없음 (4번).
