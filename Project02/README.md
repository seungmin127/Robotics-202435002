# Behavior Tree 기반 자율주행 Recovery 설계 프로젝트 (Project #2)

Nav2의 기본 Behavior Tree를 수정하여 자율주행 중 **Localization 실패** 또는 **장애물**로 경로 계획·주행에 실패했을 때 실패 원인에 맞는 Recovery 행동을 신속하게 수행하도록 설계한 프로젝트이다.

## 1. 개요

- 테스트 환경은 Gazebo `custom_world`, 로봇은 TurtleBot3 Burger이다.
- 실패 상황은 두 가지로 재현한다.
  1. RViz2에서 **Initial Pose를 의도적으로 잘못 설정** (Localization 실패)
  2. Gazebo에서 **주행 경로에 장애물 추가** (장애물)
- 원본 트리의 **주행 부분(1 Hz 재계획 + 응급처치)은 그대로 두고** 실패 후 실행되는 **Recovery 부분을 실패 원인별 두 가지로 재설계**했다.
  - `LocalizationRecovery`: 위치 추정 실패가 확실한 경우 → 즉시 위치 재추정
  - `ObstacleRecovery`: 경로가 안 나오거나 경로를 따라가지 못하는 경우 → 지도 정리 → 후진 → 위치 재추정 순서로 단계적 복구

## 2. 개발 환경 및 의존성

| 항목 | 내용 |
|---|---|
| OS | Ubuntu 24.04 |
| ROS | ROS 2 Jazzy |
| 시뮬레이터 | Gazebo Harmonic |
| 내비게이션 | Nav2 (NavFn 플래너, MPPI 컨트롤러, AMCL) |
| 로봇 모델 | TurtleBot3 Burger (`TURTLEBOT3_MODEL=burger`) |
| BT 편집 | Groot2 (BT.CPP v4) |

## 3. 패키지 구조

```text
11_bt/
├── behavior_trees/
│   ├── original/                 # /opt에서 복사한 원본 (수정하지 않음, 복구·참고용)
│   │   ├── nav2_tree_nodes.xml
│   │   ├── navigate_to_pose_w_replanning_and_recovery.xml
│   │   └── navigate_through_poses_w_replanning_and_recovery.xml
│   └── edit/
│       ├── nav2_tree_nodes.xml   # Groot2에서 Nav2 노드를 인식시키기 위한 노드 정의
│       ├── nav_to.xml            # 수정한 Behavior Tree
│       └── nav_thru.xml          # 원본 그대로 (수정 대상 아님)
├── config/
│   └── nav2_params.yaml          # Nav2 전체 파라미터 (BT 경로, Costmap 수정)
├── launch/
│   └── nav_bringup_bt.launch.py  # 11_bt 파라미터로 Nav2 실행
├── package.xml
├── setup.py
└── README.md
```

## 4. 실행 방법

### 빌드

```bash
cd ~/robot_navigation/colcon_ws
colcon build --packages-select 6_gazebo 9_navigation 11_bt
source install/setup.bash
```

### 실행 (터미널 3개)

```bash
# 터미널 1: Gazebo 월드 + 로봇 스폰
ros2 launch 9_navigation my_nav_world.launch.py

# 터미널 2: RViz2
rviz2

# 터미널 3: Nav2
ros2 launch 11_bt nav_bringup_bt.launch.py map:=$HOME/robot_navigation/colcon_ws/map/custom_world.yaml use_sim_time:=true autostart:=true
```

> Nav2 실행 후 RViz2에서 **2D Pose Estimate**를 지정한다.

### 시나리오 1: Localization 실패

1. **2D Pose Estimate**를 로봇 실제 위치 위쪽의 벽 위에 지정한다.
2. **2D Goal Pose**를 지도 오른쪽 위 빈 공간에 지정한다.
3. 예상 동작: 경로 계획 실패 → 지도 정리 + 1초 대기 → 후진 → 위치 재추정(두 바퀴 회전) → 경로 재계획 → 목표 도착

### 시나리오 2: 장애물

1. **2D Pose Estimate**를 로봇 실제 위치에 정확히 지정한다.
2. **2D Goal Pose**를 지정해 주행을 시작한다.
3. Gazebo에서 로봇 진행 방향 앞에 상자를 놓는다.
4. 예상 동작: 경로 없음 또는 주행 정체 → 지도 정리 + 1초 대기 → 후진 → 경로 재계획 → 우회 주행

### 비상 종료
pkill -9 gz; pkill -9 gz_sim; pkill -9 ruby

## 5. 적용 이론

### Behavior Tree

- 트리는 `bt_navigator`가 주기적으로 보내는 **tick**으로 실행된다.
- 각 노드는 `SUCCESS` / `FAILURE` / `RUNNING` 중 하나를 반환한다.
- 노드 간 데이터는 **Blackboard**(`{goal}`, `{path}`, `{compute_path_error_code}` 등)로 주고받는다.

본 트리에서 사용한 제어 노드:

| 노드 | 동작 |
|---|---|
| `RecoveryNode` | 첫 번째 자식이 실패하면 두 번째 자식(복구)을 실행하고 다시 첫 번째 자식을 시도한다. `number_of_retries`만큼 반복 |
| `PipelineSequence` | 뒤쪽 자식이 `RUNNING`이어도 앞쪽 자식을 매 tick 다시 실행한다 → 주행 중 경로 재계획 |
| `RateController` | 자식을 지정한 주기(1 Hz)로만 실행한다 |
| `ReactiveFallback` | 매 tick 첫 번째 자식부터 다시 확인한다 → 복구 중 새 목표가 오면 즉시 중단 |
| `Fallback` | 자식을 차례로 실행하다 하나라도 `SUCCESS`면 `SUCCESS` (조건에 맞는 첫 가지만 실행) |
| `Sequence` | 자식을 차례로 실행하다 하나라도 `FAILURE`면 `FAILURE` (조건 → 동작) |
| `RoundRobin` | 실행할 때마다 지난번 다음 순서의 자식부터 시작 → 실패가 반복될수록 다음 단계 복구 |
| `SubTree` | 다른 `BehaviorTree`를 노드처럼 불러 쓴다 |

### Nav2 에러 코드

`ComputePathToPose`와 `FollowPath`는 실패 이유를 Blackboard의 에러 코드에 기록한다.

| 출처 | 코드 | 의미 |
|---|---|---|
| 플래너 | 200 / 207 / 208 | 알 수 없음 / 시간 초과 / **경로 없음** |
| 플래너 | 203 / 205 | **시작점이 지도 밖** / **시작점이 장애물 안** |
| 플래너 | 204 / 206 | 목표가 지도 밖 / 목표가 장애물 안 |
| 컨트롤러 | 104 / 105 / 106 | 대기 초과 / **진전 없음** / 유효한 제어 없음 |

- `WouldAPlannerRecoveryHelp`: 플래너 코드가 200, 207, 208이면 `SUCCESS`
- `WouldAControllerRecoveryHelp`: 컨트롤러 코드가 복구로 해결될 수 있는 종류(100, 104, 105, 106 등)면 `SUCCESS`
- `AreErrorCodesPresent`: 지정한 코드 목록에 포함되면 `SUCCESS`

### AMCL 위치 다시 찾기

- AMCL은 "로봇이 여기 있을 것 같다"는 후보 점(파티클)을 여러 개 들고 위치를 추정한다. 라이다로 본 모습과 지도가 잘 맞는 후보만 살아남고 그 후보들이 모인 곳이 로봇 위치가 된다.
- ReinitializeGlobalLocalization은 후보 점을 지도 전체에 골고루 다시 뿌려서 지금까지 믿던 위치를 버리고 처음부터 다시 찾게 한다.
- AMCL은 로봇이 0.2 rad(약 11°) 이상 돌거나 0.25 m 이상 움직여야 위치를 새로 계산한다. 그래서 후보를 다시 뿌린 뒤 제자리에서 돌아야 계산이 여러 번 일어나고 후보가 실제 위치로 모인다.
- 이 설정(AMCL의 자동 복구:recovery_alpha_fast/slow: 0.0)에서는 AMCL이 위치를 잃어도 스스로 다시 찾지 않는다. 그래서 트리에서 직접 다시 뿌리라고 시켜야 한다.

## 6. 원본 Behavior Tree의 문제점

![원본 nav_to.xml](images/original_tree.png)

원본의 Recovery 부분

```
Sequence
├─ Fallback: WouldAControllerRecoveryHelp / WouldAPlannerRecoveryHelp
└─ ReactiveFallback
    ├─ GoalUpdated
    └─ RoundRobin: 코스트맵 전체 정리 → 90° 회전 → 5초 대기 → 30cm 후진
```

1. **Localization 실패를 복구하지 못한다.** 시작점이 지도 밖(203)이거나 장애물 안(205)이면 `WouldAPlannerRecoveryHelp`가 `FAILURE`가 되어 복구 없이 바로 내비게이션이 실패한다. 위치 재추정 동작 자체가 없다.
2. **원인과 상관없이 같은 순서로 복구한다.** 장애물에 붙어 막혔는데 5초 대기를 하는 등 상황에 맞지 않는 복구에 재시도 기회를 쓴다.

## 7. 수정한 Behavior Tree

![수정한 nav_to.xml](images/main_tree.png)

### 전체 구조

```
RecoveryNode "NavigateRecovery" (최대 6회)
│
├─ 1. PipelineSequence "NavigateWithReplanning"(재설계 없음)
│   ├─ ControllerSelector (FollowPath)
│   ├─ PlannerSelector    (GridBased)
│   ├─ RateController 1Hz
│   │   └─ RecoveryNode(1) ComputePathToPose  | 실패 시 전역 코스트맵 정리 후 1회 재시도
│   └─ RecoveryNode(1) FollowPath             | 실패 시 지역 코스트맵 정리 후 1회 재시도
│
└─ 2. ReactiveFallback "RecoveryFallback"      (재설계)
    ├─ GoalUpdated
    └─ Fallback "SelectRecoveryByCause"
        ├─ Sequence "LocalizationRecovery"
        │   ├─ AreErrorCodesPresent {compute_path_error_code} ∈ {203, 205}
        │   └─ SubTree "Relocalize"
        └─ Sequence "ObstacleRecovery"
            ├─ Fallback "IsObstacleFailure"
            │   ├─ WouldAPlannerRecoveryHelp    {compute_path_error_code}
            │   └─ WouldAControllerRecoveryHelp {follow_path_error_code}
            └─ RoundRobin "ObstacleActions"
                ├─ 1차 Sequence "ClearAndWait": 전역 코스트맵 정리 → Wait 1초
                ├─ 2차 Sequence "BackOff":      로봇 주변 1m 정리 → BackUp 0.30m (0.15m/s)
                └─ 3차 SubTree "Relocalize"
```
       
![수정한 nav_to.xml](images/relocalize_tree.png)

```
BehaviorTree "Relocalize"
└─ Sequence "RelocalizeSteps"
    ├─ ReinitializeGlobalLocalization
    ├─ Spin 12.56 rad (두 바퀴, 제한 30초)
    ├─ ClearEntireCostmap (전역)
    └─ ClearEntireCostmap (지역)
```

### Behavior Tree 해석

**1. 주행 (원본 유지)**

- 1 Hz로 경로를 다시 계산하면서 경로를 따라간다.
- 경로 계산과 경로 추종이 각각 실패하면 해당 노드가 사용하는 코스트맵(플래너는 전역, 컨트롤러는 지역)을 정리하고 한 번 더 시도한다.
- 그래도 실패하면 `FAILURE`가 위로 올라가 2. 복구가 실행된다.

**2. 복구: `SelectRecoveryByCause`**

`Fallback`이므로 **조건에 맞는 첫 번째 가지 하나만** 실행된다. 어느 가지에도 해당하지 않는 실패(목표가 장애물 안=206 등)는 복구해도 해결되지 않으므로 바로 `FAILURE` → 내비게이션 종료.

**`LocalizationRecovery`**

- 플래너 에러가 203(시작점이 지도 밖) 또는 205(시작점이 장애물 안)이면 로봇이 있을 수 없는 곳에 있다고 믿는 상태이므로 **위치 추정 실패가 확실하다**고 판단한다.
- 장애물 복구를 거치지 않고 즉시 `Relocalize`를 실행한다.

**`ObstacleRecovery`**

- 플래너가 경로를 찾지 못했거나(200/207/208) 컨트롤러가 경로를 따라가지 못한 경우(진전 없음 등)에 실행된다.
- `RoundRobin`이므로 이 가지가 실행될 때마다 다음 단계로 넘어간다.
  1. **ClearAndWait**: 지도에 남은 잘못된 장애물 흔적을 지우고 전역 코스트맵이 다시 갱신될 때까지(1 Hz) 1초 기다린 뒤 재계획한다.
  2. **BackOff**: 로봇 주변 1 m만 정리하고 30 cm 후진한다. 장애물에 붙어 로봇 위치가 위험 구역(inflation) 안에 들어가 있으면 경로를 만들 수 없으므로 빠져나온 뒤 재계획한다.
  3. **Relocalize**: 장애물 복구로 해결되지 않으면 위치 추정이 틀렸을 가능성을 의심하고 위치를 재추정한다.
- 후진할 공간이 없어 `BackUp`이 실패하면 `RoundRobin`이 같은 tick에서 다음 단계(`Relocalize`)를 바로 실행한다.

**`Relocalize` (SubTree)**

1. AMCL 파티클을 지도 전체에 다시 뿌린다.
2. 두 바퀴(12.56 rad) 제자리 회전하며 AMCL 갱신을 약 60회 반복시켜 실제 위치로 수렴시킨다.
3. 위치가 틀린 동안 엉뚱한 자리에 그려진 장애물을 지우기 위해 전역·지역 코스트맵을 정리한다.

### 상황별 동작 흐름

| 상황 | 에러 | 실행 가지 | 흐름 |
|---|---|---|---|
| 우회 가능한 장애물 | — | (복구 없음) | 1 Hz 재계획으로 우회 |
| 로봇 바로 앞 장애물 | 208 또는 105 | ObstacleRecovery | 정리 + 1초 대기 → **후진** → 재계획 |
| Initial Pose를 벽 안에 지정 | 208 (NavFn) | ObstacleRecovery | 정리 + 1초 대기 → 후진 → **위치 재추정** → 재계획 |
| Initial Pose를 지도 밖에 지정 | 203 | LocalizationRecovery | **즉시 위치 재추정** → 재계획 |
| 목표를 장애물 안에 지정 | 206 | (해당 없음) | 즉시 실패 |
| 복구 중 새 목표 지정 | — | GoalUpdated | 복구 중단 → 새 목표로 주행 |

## 8. 설계 관점

### 에러 코드로 구분 가능한 것을 구분
 
- 203/205는 위치 추정 실패라는 것이 확실하므로 바로 위치를 재추정한다.
- 208은 `ObstacleRecovery`에서 받아 장애물부터 확인하고 해결되지 않을 때만 위치를 의심한다.

### 싸고 안전한 복구부터 진행

| 단계 | 소요 시간 | 부작용 |
|---|---|---|
| 정리 + 대기 | 약 1초 | 없음 |
| 후진 | 약 2초 | 로봇이 조금 움직임 |
| 위치 재추정 | 약 15초 | 맞던 위치도 다시 추정해야 함 |

위치 재추정을 먼저 하면 장애물 상황에서도 매번 멀쩡한 위치를 흔들게 되므로 마지막에 둔다.

### 1초 대기

- 전역 코스트맵을 정리한 직후 바로 재계획하면 실제 장애물이 아직 다시 그려지지 않은 상태라 장애물을 통과하는 경로가 나올 수 있다. 
- 따라서 전역 코스트맵 갱신 주기(`update_frequency: 1.0`)만큼 기다린다.

### 후진을 위치 재추정보다 먼저

장애물 바로 앞에서 멈추면 로봇 위치가 장애물 주변 위험 구역(inflation) 안에 들어가 플래너가 경로를 만들지 못한다. 이때 필요한 것은 위치 재추정을 하지 않고 위험 구역에서 빠져나오는 것을 우선 수행한다. 후진 전에는 지도 전체가 아니라 로봇 주변 1 m만 정리해 먼 곳의 정상 정보는 유지한다.

### 두 바퀴 회전

- TurtleBot3의 LiDAR는 원래 360°를 보므로 회전하는 목적은 새로운 방향을 보는 것이 아니라 AMCL 갱신을 여러 번 일으키기 위함이다.
- 한 바퀴(약 31회 갱신)만 돌면 비슷하게 생긴 두 위치 후보가 함께 남은 채 끝날 수 있어 두 바퀴(약 62회 갱신)로 수렴을 확정한다.
- `behavior_server`의 최대 회전 속도가 1.0 rad/s이므로 두 바퀴에 약 13초 이상 걸린다. `time_allowance`는 30초로 여유를 두었다.

### SubTree로 재사용

위치 재추정은 두 가지에서 모두 사용하므로 `Relocalize` SubTree로 분리해 한 곳에서만 관리한다.

## 9. 파일 세부 설명

### `config/nav2_params.yaml`

`10_costmap/config/nav2_params.yaml`을 복사한 뒤 아래 항목을 수정했다.

**1. `bt_navigator`: 수정한 BT 연결**

```yaml
bt_navigator:
  ros__parameters:
    ...
    default_nav_to_pose_bt_xml: "/home/<user>/robot_navigation/colcon_ws/src/11_bt/behavior_trees/edit/nav_to.xml"
    default_nav_through_poses_bt_xml: "/home/<user>/robot_navigation/colcon_ws/src/11_bt/behavior_trees/edit/nav_thru.xml"
    error_code_names:
      - compute_path_error_code
      - follow_path_error_code
```

**2. `local_costmap` / `global_costmap`: 로봇 크기와 팽창 영역 축소**

| 파라미터 | 원래 | 수정 | 이유 |
|---|---|---|---|
| `robot_radius` | 0.22 | **0.12** | Burger의 실제 반지름(약 0.105 m)에 맞춤. 0.22는 좁은 통로를 지나치게 막았다 |
| `inflation_radius` | 0.70 | **0.45** | 벽 주변 위험 구역이 통로 대부분을 덮어 지나치게 보수적으로 주행했다 |

**3. 수정하지 않았지만 BT 동작에 직접 관련된 파라미터**

| 섹션 | 파라미터 | 값 | BT와의 관계 |
|---|---|---|---|
| `planner_server` | `GridBased.plugin` | `NavfnPlanner` | 시작점이 벽 안이어도 208을 반환 (8장) |
| | `tolerance` | 0.5 | 목표에 정확히 도달하지 못해도 0.5 m 안까지 허용 |
| `controller_server` | `FollowPath.plugin` | `MPPIController` | 경로 추종 |
| | `progress_checker` | 10초 동안 0.5 m | 이 기준을 못 넘으면 `FAILED_TO_MAKE_PROGRESS`(105) → `ObstacleRecovery` |
| `behavior_server` | `max_rotational_vel` | 1.0 rad/s | `Spin` 속도 → 두 바퀴 소요 시간 |
| | `simulate_ahead_time` | 2.0 s | `Spin`/`BackUp` 전 충돌 예측 시간. 충돌 예상 시 실패 |
| `amcl` | `max_particles` / `min_particles` | 2000 / 500 | 재초기화 시 지도 전체에 뿌리는 파티클 수 |
| | `update_min_a` / `update_min_d` | 0.2 rad / 0.25 m | AMCL 갱신 조건 → 회전량 결정 근거 |
| | `recovery_alpha_fast/slow` | 0.0 | 자동 무작위 파티클 주입 없음 → 명시적 재초기화 필요 |
| `global_costmap` | `update_frequency` | 1.0 Hz | `ClearAndWait`의 대기 시간 근거 |

### `launch/nav_bringup_bt.launch.py`

| Launch 인자 | 기본값 | 설명 |
|---|---|---|
| `map` | `''` | 불러올 지도 yaml 경로 (필수) |
| `use_sim_time` | `false` | Gazebo 시계 사용 여부 → 시뮬레이션에서는 `true` |
| `autostart` | `true` | Nav2 lifecycle 노드 자동 활성화 |
| `params_file` | `11_bt/config/nav2_params.yaml` | Nav2 전체 파라미터 |
| `use_composition` | `True` | 모든 노드를 `nav2_container` 하나에서 실행 |
| `slam` | `False` | `True`면 AMCL 대신 SLAM Toolbox 사용 |
| `use_localization` | `True` | 위치 추정(map_server + AMCL) 실행 여부 |

### `9_navigation/launch/my_nav_world.launch.py` (함께 사용)

- `6_gazebo`의 `custom_world.world`로 `gz sim` 서버와 GUI를 실행한다.
- `robot_state_publisher`와 `spawn_my_burger_edit.launch.py`로 Burger를 (-2.0, -0.5)에 스폰한다.
- `9_navigation/config/turtlebot3_burger_bridge.yaml`로 ROS–Gazebo 토픽 브리지를 실행한다.

## 10. 구현 중 발견한 문제와 해결

### NavFn이 Localization 실패를 208로 보고하는 문제

**문제**: Initial Pose를 벽 안에 지정했는데 위치 재추정 가지(203/205 조건)가 한 번도 실행되지 않고 경로 없음 복구만 반복하다 6회 후 실패했다.

**원인**: NavFn은 시작점의 점유 여부를 따로 검사하지 않고 경로 탐색 실패를 `NO_VALID_PATH`(208)로만 보고했다.

**해결**: 208이 반복되면 마지막 단계에서 위치를 재추정하도록 `ObstacleRecovery`의 `RoundRobin`에 `Relocalize`를 추가했다.

### SubTree 로드 실패

**문제**: `Relocalize`를 SubTree로 분리하자 `bt_navigator`가 `Blackboard::get() error. Missing key [node]`로 트리를 불러오지 못했다.

**원인**: BT.CPP v4 SubTree는 부모와 분리된 Blackboard를 사용해 Nav2 노드가 필요로 하는 공용 값에 접근할 수 없다.

**해결**: `<SubTree ID="Relocalize" _autoremap="true"/>`로 부모 Blackboard 값을 그대로 사용하게 했다.