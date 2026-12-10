# Robotics-202435002

Robotics AI 기술 문서 — 8일차

---

## 1. 개요

8일차에는 SLAM으로 만든 지도 위에서 목적지까지 스스로 이동하는 **Nav2(Navigation2)** 를 배웠다. 이론으로는 Nav2의 서버 구조와 Lifecycle · Costmap · 전역 경로 계획(Dijkstra · A*) · 지역 경로 계획(Look Ahead · DWB · TEB · MPPI) · 의사결정 구조(FSM · Behavior Tree)를 다뤘다. 실습에서는 7일차 `8_custom_config`를 바탕으로 Nav2용 월드 패키지 `9_navigation`을 만들고 Nav2 실행 파일과 파라미터를 내 패키지로 복사한 `10_costmap`을 만들어 RViz에서 Costmap과 경로를 확인했다.

| 항목 | 내용 |
| --- | --- |
| 작성자 | 신승민 (202435002) |
| 기간 | 8일차 |
| 개발 환경 | Ubuntu 24.04 · ROS2 Jazzy · Gazebo (gz-sim) · TurtleBot3 Burger · Nav2 |

| 실습 결과물 | 내용 |
| --- | --- |
| `9_navigation/` | 직접 만든 월드(`custom_world.world`)에 TurtleBot3를 띄우고 ROS ↔ Gazebo 토픽을 연결하는 패키지 · Nav2가 보내는 `/cmd_vel`(Twist)을 받아 Gazebo 속 로봇이 실제로 움직이는 것을 보여줌 |
| `10_costmap/` | 7일차에 만든 지도를 불러와 AMCL로 위치를 잡고 Global · Local Costmap을 만든 뒤 Planner(Dijkstra)와 Controller(MPPI)로 목표 지점까지 주행하는 패키지 · 장애물 주변에 위험 구역(Inflation)이 퍼지는 모습과 전역 경로 · 지역 궤적이 만들어지는 과정을 보여줌 |
| `costmap.rviz` | 지도 · Costmap · 파티클 · 경로를 한 화면에 보는 RViz 설정 파일 |

---

## 2. 이론: Nav2

### 2.1 Nav2란

Nav2는 **지도 위에서 장애물을 피해 목적지까지 이동하는 자율주행 소프트웨어 패키지**이다.

- Localization과 마찬가지로 지도가 필요하다. (7일차에 만든 `map.yaml`)
- 실시간 Localization이 필요하다. (6일차 AMCL)
- 정적 · 동적 장애물을 인식하고 피한다.
- 여러 서버가 Action 통신으로 일하고 Behavior Tree가 전체 흐름을 정한다.

| Action 서버 | 역할 |
| --- | --- |
| Planner Server | 전체 경로 계획 (전역 경로) |
| Controller Server | 경로를 따라가는 속도 명령 계산 |
| Behavior Server | 위기 탈출 (제자리 회전 · 후진 · 대기 등) |
| BT Navigator Server | Behavior Tree로 위 서버들을 총괄 |

### 2.2 Lifecycle Node

Lifecycle은 Nav2의 모든 서버가 **정해진 순서와 전제 조건에 맞춰 안전하게 켜지도록** 상태를 관리하는 시스템이다.

| 상태 | 의미 |
| --- | --- |
| Unconfigured | 노드가 메모리에 올라왔지만 아무것도 하지 않고 대기 |
| Inactive | 설정 파일을 읽고 메모리를 할당한 준비 완료 상태 · 아직 데이터를 주고받지 않음 |
| Active | 실제로 동작하며 데이터를 주고받는 상태 |
| Finalized | 종료된 상태 |


7일차 `online_async_custom.launch.py`에서 SLAM 노드를 `LifecycleNode`로 띄우고 `TRANSITION_CONFIGURE` → `TRANSITION_ACTIVATE` 이벤트를 차례로 보낸 것이 바로 이 과정이다. Nav2에서는 `lifecycle_manager`가 `autostart: true`일 때 이 일을 대신 해 준다.

```bash
ros2 lifecycle get /planner_server      # 현재 상태 확인 (active [3] 이면 정상)
ros2 lifecycle get /controller_server
ros2 lifecycle get /bt_navigator
ros2 lifecycle get /behavior_server
```

---

## 3. 이론: 계획 (Planning)

### 3.1 Global Planner와 Global Costmap

- **Global Planner** : 시작점에서 목표점까지 가는 경로를 계산하는 모듈
- **Global Path** : Global Planner가 계산한 전체 경로
- **Global Costmap** : 경로를 안전하게 계획할 수 있도록 주변 환경을 2차원 격자에 비용(cost)으로 표시한 지도

7일차 Occupancy Grid Map은 장애물인지 아닌지만 표시했다. Costmap은 여기에 **로봇 크기와 위험도**를 비용으로 더한 지도이다. 각 셀은 1바이트(0 ~ 255)이다.

| 값 | 이름 | 의미 |
| --- | --- | --- |
| 255 | NO_INFORMATION | 알 수 없는 영역 · Global Planner는 기본적으로 지나가지 않으려 함 |
| 254 | LETHAL_OBSTACLE | 장애물 그 자체 · 로봇이 닿으면 무조건 충돌 |
| 253 | INSCRIBED | 로봇 중심이 이 셀에 오면 로봇 몸체가 장애물에 닿는 영역 |
| 1 ~ 252 | Inflated (팽창 영역) | 장애물에 가까울수록 점수가 높아지는 구역 · Planner는 이 점수를 보고 벽에서 최대한 떨어진 경로를 계산 |
| 0 | FREE_SPACE | 장애물이 전혀 없어 최고 속도로 달릴 수 있는 공간 |

### 3.2 Costmap Layer

Costmap은 여러 층(layer)을 겹쳐서 만든다.

| Layer | 내용 |
| --- | --- |
| Static Layer | SLAM으로 미리 만들어 둔 고정된 지도(`map.yaml`)를 그대로 가져옴 |
| Obstacle Layer | 센서(LiDAR) 측정값을 실시간으로 반영 · 새로 보이는 장애물은 marking · 사라진 장애물은 clearing |
| Inflation Layer | 장애물 주위에 위험 구역을 동심원처럼 퍼뜨림 |

| Static Layer | Obstacle Layer | Voxel Layer |
| --- | --- | --- |
| ![static](images/static_layer.png) | ![obstacle](images/obstacle_layer.png) | ![voxel](images/voxel_layer.png) |

### 3.3 Global Costmap vs Local Costmap

| 구분 | Global Costmap | Local Costmap |
| --- | --- | --- |
| 범위 | 지도 전체 | 로봇을 중심으로 한 작은 사각형 (실습 설정 3 m × 3 m) |
| 기준 좌표계 | `map` | `odom` (로봇을 따라 움직임) |
| 쓰는 곳 | Global Planner (전체 경로) | Controller (가까운 구간의 움직임) |

| Global Costmap | Local Costmap |
| --- | --- |
| ![global](images/global_costmap.png) | ![local](images/local_costmap.png) |

### 3.4 전역 경로 알고리즘: Dijkstra와 A*

Global Planner는 Global Costmap을 바탕으로 전체 경로를 계획한다. 연산량이 많기 때문에 매 순간 다시 계산하지 않고 일정 주기마다 다시 계산한다.

```latex
\text{Dijkstra}: f(n) = g(n) \qquad\qquad \text{A*}: f(n) = g(n) + h(n)
```

- g(n) : 시작점에서 현재 노드 n까지 실제로 이동한 비용
- h(n) : 현재 노드 n에서 목표까지의 예상 비용 (Heuristic)

| 구분 | Dijkstra | A* |
| --- | --- | --- |
| 탐색 방식 | 출발지부터 모든 방향으로 넓게 탐색하며 모든 격자에 비용 부여 | 목적지 방향을 우선으로 탐색 |
| 사용하는 비용 | g(n)만 | g(n) + h(n) |
| Heuristic | 없음 | 맨해튼 거리 또는 유클리드 거리 |
| 장점 | 항상 최적 경로를 찾음 | 빠르고 연산량과 메모리가 적음 |
| 단점 | 연산량과 메모리가 많음 | Heuristic에 따라 비교적 덜 최적화된 경로가 나올 수 있음 |

```latex
\text{Manhattan}: |x_b - x_a| + |y_b - y_a| \qquad \text{Euclidean}: \sqrt{(x_b - x_a)^2 + (y_b - y_a)^2}
```

---

## 4. 이론: 행동 (Action)

### 4.1 Frontier Exploration

지도가 없는 곳을 스스로 탐색하며 지도를 넓혀 가는 방법이다.

1. **Frontier 후보 생성** : Free 셀 바로 옆에 있는 Unknown 셀을 찾는다. (이미 아는 곳과 모르는 곳의 경계)
2. **목표점 선택** : 거리 · 예상 비용 · 새로 탐색할 수 있는 영역의 크기 등을 기준으로 하나를 고른다.
3. **Global Path 생성** : 그 목표점까지 전역 경로를 만든다.
4. **Local Planner로 모터 제어** : 경로를 따라 이동하며 다시 1번으로 돌아간다.

### 4.2 Local Planner / Controller

- 현재 위치와 주변 환경을 고려해 가까운 구간의 움직임을 계획한다.
- Local Costmap을 바탕으로 실시간으로 장애물을 피한다.
- Global Path를 따라가도록 모터(속도)를 제어한다.
- 실시간성을 위해 빠른 주기로 계산한다. (실습 설정 20 Hz)
- 대표 알고리즘 : DWA / DWB · TEB · MPPI

**Local Path**는 Local Planner가 지금 움직임을 정하기 위해 쓰는 가까운 구간의 경로이다. **Trajectory**는 시작 상태에서 목표 상태까지 가기 위한 시간에 따른 로봇의 움직임 경로이다.

### 4.3 Look Ahead (Pure Pursuit 방식)

경로 위에서 조금 앞쪽에 있는 점을 따라가도록 바퀴 속도를 정하는 방법이다.

1. **로봇 위치 파악** : 현재 로봇 좌표에서 가장 가까운 경로 위의 점(waypoint)을 유클리드 거리로 찾는다.
2. **Look Ahead Point 설정** : 그 점에서 경로를 따라(직선 거리가 아닌 경로 거리로) 정해진 거리만큼 앞의 점을 목표로 잡는다.
3. **로봇 좌표계로 변환** : 로봇 위치를 원점으로 놓고 로봇 heading이 0°(x축)가 되도록 회전한다. 그러면 x는 로봇과의 앞뒤 거리 · y는 좌우 거리가 된다. (5 · 6일차 TF와 같은 좌표 변환)
4. **곡률 계산** : 곡률은 경로가 휘어진 정도이다.
5. **바퀴 속도 계산 및 전달**

```latex
\kappa = \frac{2y}{L^2}, \qquad \omega = v \cdot \kappa, \qquad v_{L} = v - \omega \cdot \frac{b}{2}, \quad v_{R} = v + \omega \cdot \frac{b}{2}
```

L은 Look Ahead 거리이고 b는 바퀴 사이 거리(Burger는 0.160 m)이다. 6일차 차동 구동 오도메트리 공식을 거꾸로 쓴 것과 같다.

| Look Ahead 거리 | 문제 |
| --- | --- |
| 너무 길 때 | 경로에서 크게 벗어날 수 있음 · 급커브에서 경로 안쪽을 가로지름 |
| 너무 짧을 때 | 커브에서 주행이 불안정함 · 지그재그로 움직임 |

점 하나만 보는 Single Look Ahead는 경로가 크게 꺾이거나 되돌아올 때 엉뚱한 점을 목표로 잡을 수 있다. 이때는 Look Ahead 거리 줄이기 · Look Ahead 점의 방향 검사 · 속도에 따라 거리를 바꾸는 Adaptive Look Ahead로 대응한다.

### 4.4 Local Planner 알고리즘 비교

| 알고리즘 | 방식 | 장점 | 단점 |
| --- | --- | --- | --- |
| DWA / DWB | 지금 위치에서 짧은 시간 동안 갈 수 있는 모든 (선속도 · 각속도) 조합을 샘플링해서 비교 후 가장 좋은 것으로 모터 제어 | 연산이 쉬움 | Greedy 탐색이라 눈앞의 장애물만 피하다가 쉽게 갇힘 |
| TEB | 로봇과 waypoint를 고무줄처럼 연결 · 장애물이 고무줄을 밀어내고 고무줄의 탄성으로 최적 경로를 찾음 | 제자리 회전이 어려운 로봇에게도 매끄러운 궤적 | 비선형 최적화라 연산량이 많음 |
| MPPI | 예측 제어(로봇 무게 · 최대 속도 등을 고려) + 확률적 시뮬레이션(노이즈를 더한 가상 시나리오 수천 개 생성) · 점수(Critic)가 좋은 시나리오들을 가중 평균해서 모터 제어 | 먼 미래까지 고려 · 복잡한 수식을 풀지 않음 | GPU나 CPU 멀티스레딩을 많이 사용 |

| 구분 | DWB | MPPI |
| --- | --- | --- |
| 내다보는 범위 | 짧은 미래 | 먼 미래 |
| 후보 만드는 방법 | 선속도 · 각속도 조합 | 노이즈를 포함한 무작위 시나리오 |

### 4.5 MPPI Critic

Critic은 MPPI가 만든 시나리오마다 점수를 매기는 기준이다. 실습 `nav2_params.yaml`에 들어 있는 Critic과 가중치는 다음과 같다.

| Critic | 역할 | 실습 가중치 |
| --- | --- | --- |
| ConstraintCritic | 속도 · 가속도 제약을 벗어나는 궤적에 페널티 | 4.0 |
| CostCritic | Costmap 값으로 장애물 회피 | 3.81 |
| GoalCritic | 목표 위치로 이동하도록 유도 | 5.0 |
| GoalAngleCritic | 목표 방향을 맞추도록 유도 | 3.0 |
| PathAlignCritic | 전역 경로에 정렬하도록 유도 | 14.0 |
| PathFollowCritic | 경로를 따라 전진하도록 유도 | 5.0 |
| PathAngleCritic | 경로와 각도 차이가 크면 회전하도록 유도 | 2.0 |
| PreferForwardCritic | 후진보다 전진을 선호 | 5.0 |

ObstaclesCritic(장애물까지의 거리로 회피)도 있지만 실습 설정에서는 CostCritic을 대신 쓰고 있다. Critic 값은 실행 중에 바꿔 볼 수 있다.

```bash
ros2 param list /controller_server
ros2 param get /controller_server FollowPath.PathAlignCritic.cost_weight
ros2 param set /controller_server FollowPath.PathAlignCritic.cost_weight 10.0
```

---

## 5. 이론: 의사결정 (Decision Making)

### 5.1 FSM과 Behavior Tree

| 구분 | 유한 상태 머신 (FSM) | Behavior Tree |
| --- | --- | --- |
| 구조 | 그래프 (State와 Transition) | 트리 (실행 노드와 제어 노드) |
| 잘 맞는 경우 | 동작 과정이 단순하고 순차적이며 상태 개수가 적을 때 | 다양한 조건과 예외 처리가 복잡하게 얽혀 있을 때 |
| 확장성 | 상태와 전이가 늘어날수록 복잡도가 기하급수적으로 증가 | 노드를 추가하거나 바꿔도 기존 로직에 주는 영향이 적음 |

5일차 장애물 회피 노드의 MOVE / TURN / ESCAPE가 FSM의 예이다. Nav2는 복잡한 예외 상황을 다루기 위해 Behavior Tree를 쓴다.

### 5.2 Behavior Tree 노드의 공통 특징

- 모든 노드는 **SUCCESS / FAILURE / RUNNING** 중 하나를 돌려준다.
- 자식(Child)의 결과에 따라 다음 실행 흐름이 정해진다.
- Tick 단위로 평가하고 실행한다.
- 결과는 부모(Parent)로 전달된다(bubble up).

### 5.3 제어 노드 종류

| 노드 | SUCCESS | FAILURE | RUNNING | 특징 |
| --- | --- | --- | --- | --- |
| Selector (= Fallback) | 자식 하나라도 성공 | 자식이 전부 실패 | 자식 하나라도 RUNNING | 왼쪽부터 차례로 실행 · 다음 Tick에서 RUNNING이던 자식부터 다시 검사 (메모리 기반) |
| Sequence | 자식이 전부 성공 | 자식 하나라도 실패 | 자식 하나라도 RUNNING | 왼쪽부터 차례로 실행 · 다음 Tick에서 RUNNING이던 자식부터 다시 검사 |
| Parallel | 성공한 자식 수가 기준 이상 | 실패한 자식 수가 기준 이상 | 둘 다 아닐 때 | 순서 없이 모든 자식 실행 · 매 Tick 모든 자식을 다시 평가 (메모리 기반 아님) |
| Reactive Fallback | Selector와 같음 | | | 매 Tick마다 처음 자식부터 다시 평가 |
| Reactive Sequence | Sequence와 같음 | | | 매 Tick마다 처음 자식부터 다시 평가 |
| Pipeline Sequence | Reactive Sequence와 같은 논리 | | | RUNNING 자식을 만나도 앞쪽 작업을 계속 진행해서 지연(latency)이 있어도 흐름이 끊기지 않음 |
| Recovery Node | | | | 자식이 2개로 제한 (주 행동 + 실패 시 회복 행동) · 주 행동이 계속 실패하거나 회복 행동이 실패하면 FAILURE |
| Round Robin | | | | 다음 Tick에서 RUNNING 자식부터 검사 · 자식이 SUCCESS/FAILURE를 돌려주면 다음 Tick에서 다음 자식 실행 |

---

## 6. 실습 1: Nav2용 월드 패키지 (`9_navigation`)

### 6.1 패키지 구조

```
9_navigation/
├── config/turtlebot3_burger_bridge.yaml
├── launch/
│   ├── my_nav_world.launch.py
│   └── spawn_my_burger_edit.launch.py
├── models/turtlebot3_burger/
│   ├── model.sdf
│   ├── model-1_4.sdf
│   └── model.config
├── setup.py
└── package.xml
```

### 6.2 파일별 출처 · 용도 · 수정 내용

7일차 `8_custom_config`를 복사해서 만든 패키지이다.

**`my_nav_world.launch.py`** : 월드 실행
- 원본 : `8_custom_config/launch/my_world_edit.launch.py` (그 원본은 `turtlebot3_gazebo/launch/turtlebot3_world.launch.py`)
- 용도 : Gazebo를 켜고 `6_gazebo/worlds/custom_world.world`를 불러온 뒤 로봇을 넣음
- 수정 :
    - 패키지 경로 : `8_custom_config` → `9_navigation`
    - 로봇 스폰 : `spawn_my_burger.launch.py` → `spawn_my_burger_edit.launch.py`

**`spawn_my_burger_edit.launch.py`** : 로봇 스폰
- 원본 : `8_custom_config/launch/spawn_my_burger.launch.py` (그 원본은 `turtlebot3_gazebo/launch/spawn_turtlebot3.launch.py`)
- 용도 : `model.sdf`로 로봇을 Gazebo에 넣고 ROS ↔ Gazebo 토픽을 연결
- 수정 :
    - 모델 경로 : `8_custom_config/models/...` → `9_navigation/models/turtlebot3_burger/model.sdf`
    - 브리지 설정 경로 : `turtlebot3_gazebo/params/...` (원본) → **`9_navigation/config/turtlebot3_burger_bridge.yaml`**

**`turtlebot3_burger_bridge.yaml`** : 브리지 설정
- 원본 : `turtlebot3_gazebo/params/turtlebot3_burger_bridge.yaml`
- 용도 : Gazebo 토픽(`/scan` · `/odom` · `/tf` · `/imu` · `/cmd_vel` 등)을 ROS 토픽과 연결
- 수정 :
    - `cmd_vel` 타입 : `geometry_msgs/msg/TwistStamped` → **`geometry_msgs/msg/Twist`**
    - 실습에서 쓴 Nav2가 `/cmd_vel`을 `Twist`로 보내기 때문에 브리지 타입도 맞춰야 로봇이 움직인다.

**`model.sdf` · `model-1_4.sdf` · `model.config`** : 로봇 모델
- 원본 : `8_custom_config/models/turtlebot3_burger/` (그 원본은 `turtlebot3_gazebo/models/turtlebot3_burger/`)
- 용도 : 로봇 모양 · 바퀴 · LiDAR · IMU · 주행 플러그인 정의
- 수정 : 없음 (8의 파일과 완전히 같음)

**`setup.py`**
- 원본 : `ros2 pkg create`로 자동 생성
- 용도 : 패키지 설치 정보
- 수정 : `glob`으로 launch · config · models 파일을 한 번에 설치

    ```python
    ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ('share/' + package_name + '/config', glob('config/*.yaml')),
    ('share/' + package_name + '/models/turtlebot3_burger', glob('models/turtlebot3_burger/*')),
    ```

    - 8에서는 모델 설치 경로가 `models/`라서 스폰 파일이 찾는 `models/turtlebot3_burger/model.sdf`와 맞지 않았다. 9에서는 경로 끝에 `/turtlebot3_burger`를 붙여서 고쳤다.

---

## 7. 실습 2: Nav2 실행 패키지 (`10_costmap`)

### 7.1 패키지 구조

```
10_costmap/
├── config/nav2_params.yaml                  # Nav2 전체 파라미터
├── launch/nav_bringup_costmap.launch.py     # Nav2 실행 파일
├── setup.py
└── package.xml
```

### 7.2 파일별 출처 · 용도 · 수정 내용

원본은 `/opt/ros/jazzy/share/` 아래에 있는 파일이다.

**`nav_bringup_costmap.launch.py`** : Nav2 실행
- 원본 : `nav2_bringup/launch/bringup_launch.py`
- 용도 : AMCL(Localization) · Map Server · Planner · Controller · BT Navigator 등 Nav2 전체를 실행
- 수정 :
    - `bringup_dir2 = get_package_share_directory('10_costmap')` 추가
    - `params_file` 기본값 : `nav2_bringup/params/nav2_params.yaml` → **`10_costmap/config/nav2_params.yaml`**
    - 실제 노드 실행은 원본 `nav2_bringup/launch/` 의 `localization_launch.py` · `navigation_launch.py`를 그대로 include

**`nav2_params.yaml`** : Nav2 파라미터
- 원본 : `nav2_bringup/params/nav2_params.yaml`
- 용도 : AMCL · Costmap · Planner · Controller(MPPI) · Behavior 등 모든 서버의 설정
- 실습에서 확인한 주요 값 :

    | 구분 | 항목 | 값 |
    | --- | --- | --- |
    | Global Costmap | `robot_radius` | 0.5 |
    | | `plugins` | static_layer · obstacle_layer · inflation_layer |
    | | `inflation_radius` · `cost_scaling_factor` | 0.7 · 3.0 |
    | Local Costmap | `robot_radius` | 0.22 |
    | | 크기 · 해상도 | 3 m × 3 m · 0.05 |
    | | `plugins` | voxel_layer · inflation_layer |
    | Planner | 플러그인 · `use_astar` | NavfnPlanner · false (Dijkstra) |
    | Controller | 플러그인 · 주기 | MPPIController · 20 Hz |
    | | `vx_max` · `wz_max` | 0.5 m/s · 1.9 rad/s |
    | | `batch_size` · `time_steps` | 2000개 시나리오 · 56 스텝 |

    - Global Costmap의 `robot_radius`가 Local(0.22)보다 큰 0.5로 되어 있다. 로봇을 실제보다 크게 보고 경로를 짜기 때문에 벽에서 더 떨어진 경로가 나오지만 좁은 통로는 지나가지 못하는 경로로 판단될 수 있다.
    - `use_astar: false`이므로 Global Planner는 Dijkstra로 동작한다. `true`로 바꾸면 A*로 바뀐다.

**`setup.py`**
- 수정 : `glob`으로 launch와 config 파일을 설치하도록 등록

---

## 8. 실습 3: RViz 설정 (`costmap.rviz`)

Nav2 상태를 한 화면에서 보도록 RViz 화면 구성을 저장한 파일이다. `Fixed Frame`은 `map`이다.

| Display | 토픽 | 보이는 것 | 켜짐 |
| --- | --- | --- | --- |
| Map | `/map` | SLAM으로 만든 지도 (Durability **Transient Local**) | O |
| Map (costmap) | `/global_costmap/costmap` | 전역 Costmap | O |
| Map (costmap) | `/local_costmap/voxel_layer` | 지역 Costmap의 장애물 층 | O |
| Map (costmap) | `/local_costmap/costmap` · `/global_costmap/obstacle_layer` · `static_layer` | 층별 Costmap | X (필요할 때 켬) |
| LaserScan | `/scan` | LiDAR 점 (Reliability **Best Effort**) | O |
| ParticleCloud | `/particle_cloud` | AMCL 파티클 (6일차) | O |
| PoseWithCovariance | `/amcl_pose` | AMCL이 추정한 위치 | O |
| Pose | `/goal_pose` | 목표 위치 | O |
| Path (초록) | `/plan` | Global Path | O |
| Path (노랑) | `/transformed_global_plan` | Controller가 쓰는 로봇 근처 구간의 전역 경로 | O |
| Path (빨강) | `/optimal_trajectory` | MPPI가 고른 최적 궤적 | O |
| RobotModel · TF | `/robot_description` · TF | 로봇 모양과 좌표계 | O |

- `/map`은 한 번만 발행되기 때문에 Durability를 Transient Local로 해야 RViz를 늦게 켜도 지도가 보인다. 
- `/scan`은 Gazebo가 Best Effort로 보내므로 RViz도 Best Effort로 맞췄다. 
- 툴바의 **2D Pose Estimate**는 `/initialpose`로 AMCL에 초기 위치를 알려 주고 **2D Goal Pose**는 `/goal_pose`로 목표를 보낸다.

---

## 9. 실행 순서와 연결 구조

```bash
export TURTLEBOT3_MODEL=burger      # 스폰 파일이 이 환경 변수를 읽음

# 터미널 1 : 월드 + 로봇
ros2 launch 9_navigation my_nav_world.launch.py

# 터미널 2 : Nav2 (월드와 같은 지도 사용)
ros2 launch 10_costmap nav_bringup_costmap.launch.py map:=$HOME/robot_navigation/colcon_ws/map/custom_world.yaml use_sim_time:=true

# 터미널 3 : RViz
rviz2 -d costmap.rviz
```

RViz에서 **2D Pose Estimate**로 로봇의 처음 위치를 알려 준 뒤 **2D Goal Pose**로 목표를 찍으면 로봇이 이동한다.