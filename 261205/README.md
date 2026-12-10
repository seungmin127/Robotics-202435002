# Robotics-202435002

Robotics AI 기술 문서 — 7일차

---

## 1. 개요

7일차에는 SLAM의 Mapping 원리(Occupancy Grid Map과 베이지안 업데이트)와 지도 파일 형식, SLAM이 실패하는 원인 · Frontend / Backend 구조 · 센서 융합(EKF)을 배웠다. 실습에서는 Gazebo 시뮬레이션에서 TurtleBot3로 SLAM을 돌려 지도를 만들고 저장했다. 그리고 IMU와 오도메트리를 EKF로 융합하는 `7_sensor_fusion` 패키지를 만들었다. 마지막으로 `/opt`에 있는 원본 설정 파일을 직접 고치지 않고 내 패키지로 복사해서 쓰는 방식 또한 배웠다.

| 항목 | 내용 |
| --- | --- |
| 작성자 | 신승민 (202435002) |
| 기간 | 7일차 |
| 개발 환경 | Ubuntu 24.04 · ROS2 Jazzy · Gazebo (gz-sim) · TurtleBot3 Burger |
| 사용 패키지 | `turtlebot3_gazebo` · `slam_toolbox` · `robot_localization` · `nav2_map_server` · `ros_gz_sim` · `ros_gz_bridge` |

| 실습 결과물 | 내용 |
| --- | --- |
| `map/` | SLAM으로 만든 지도 3개 (`.pgm` + `.yaml`) |
| `7_sensor_fusion/` | EKF 센서 융합 + SLAM을 한 번에 실행하는 패키지 (`/opt` 원본을 직접 수정한 상태에서 사용) |
| `8_custom_config/` | `/opt` 원본 파일을 복사해 와서 내 패키지 안에서 수정하고 연결한 패키지 |

---

## 2. 이론

### 2.1 Occupancy Grid Map

Occupancy Grid Map은 지도를 일정한 크기의 격자(grid)로 나누고 각 칸(cell)의 상태를 정의한 지도이다.

| 상태 | 의미 |
| --- | --- |
| Free | 빈 공간 |
| Occupied | 장애물 |
| Unknown | 아직 관측하지 못했거나 데이터가 부족한 곳 |

셀 한 칸은 현실에서는 거리(m)이고 지도에서는 픽셀 하나이다. 해상도(resolution)가 0.05이면 픽셀 한 칸이 현실의 5 cm × 5 cm를 뜻한다.

### 2.2 각 셀의 Occupancy 계산

각 셀이 장애물일 확률은 지금까지의 관측값과 로봇 자세로 계산한다.

```latex
p(c_i = occ \mid z_{1:t},\ x_{1:t})
```

- c_i : i번째 격자 셀
- z_{1:t} : 1 ~ t 시점의 관측값 (LiDAR)
- x_{1:t} : 1 ~ t 시점의 로봇 자세 (알고 있다고 가정)

**Hit 업데이트 예시**

조건은 p(hit | occ) = 0.8 · p(hit | free) = 0.02 · 초기값 p_prev(occ) = 0.5이다. LiDAR 빔이 그 셀에 맞을(hit) 때마다 베이즈 정리로 확률을 갱신한다.

```latex
p(occ \mid hit) = \frac{0.8 \cdot p_{prev}}{0.8 \cdot p_{prev} + 0.02 \cdot (1 - p_{prev})}
```

| 관측 횟수 | 계산 | p(occ) |
| --- | --- | --- |
| 초기값 | - | 0.5 |
| hit 1번 | 0.40 / 0.41 | 0.9756 |
| hit 2번 | 0.78049 / 0.78098 | 0.9994 |
| hit 3번 | 0.8 × 0.9994 / (0.8 × 0.9994 + 0.02 × 0.0006) | 0.99998 |

오검출 확률 p(hit | free) = 0.02가 매우 낮기 때문에 hit 한 번만으로도 확률이 0.5에서 약 0.98까지 크게 올라간다.

### 2.3 Occupancy 데이터 관리 방식

| 방식 | 범위 | 장점 | 단점 |
| --- | --- | --- | --- |
| 확률값 보존 | 0 ~ 1 | 원본 정보를 직관적으로 보존 | 고정밀도 실수라 데이터 부담 · underflow 위험 |
| Log Space 변환 | -∞ ~ 0 | underflow 방지 · 작은 확률을 안정적으로 표현 · 곱셈이 덧셈이 되어 처리량 향상 | 사람이 값을 바로 읽기 어려움 |
| 정수형 Scaling | 0 ~ 100 | 메모리 절감 · 연산 단순화 | 정밀도 손실 |
| Trinary | 0 / 100 / -1 | 센서 노이즈 제거(강제로 영역 분리) · 판단이 빠름 | 정보 유실 (분석과 디버깅이 어려움) |

ROS2의 `nav_msgs/msg/OccupancyGrid`는 정수형 Scaling 방식을 써서 0 ~ 100은 점유 확률이고 -1은 Unknown이다.

### 2.4 지도 파일 형식

`map_saver_cli`로 지도를 저장하면 파일 두 개가 생긴다.

- `map.pgm` : 흑백(grayscale) 지도 이미지 (흰색 Free · 검은색 Occupied · 회색 Unknown)
- `map.yaml` : 이미지를 어떻게 해석할지 적은 설명서

| 항목 | 의미 | 실습 지도 값 |
| --- | --- | --- |
| `image` | 연결된 이미지 파일 | `world_map.pgm` |
| `mode` | 픽셀 해석 방식 | `trinary` |
| `resolution` | 픽셀 한 칸의 실제 크기 (m) | `0.050` |
| `origin` | 이미지 왼쪽 아래 픽셀의 실제 좌표 (x · y · yaw) | `[-0.949, -2.095, 0]` |
| `negate` | 흑백 반전 여부 | `0` |
| `occupied_thresh` | 이 값보다 어두우면 Occupied | `0.65` |
| `free_thresh` | 이 값보다 밝으면 Free (그 사이는 Unknown) | `0.196` |

### 2.5 SLAM Cycle

SLAM(Simultaneous Localization And Mapping)은 **현재 tick에서 위치 추정과 지도 작성이 둘 다 끝나야** 한다는 뜻이다. 한 번의 반복은 다음과 같다.

```
LiDAR / 엔코더 / IMU 오도메트리 → 자세 예측(Pose Prediction) → 스캔과 지도 맞추기(Scan to Map Optimization) → 자세 갱신(Pose Update) → 반복
```

수업 시뮬레이션은 로봇을 들어서 옮기는 상황(Kidnapped Robot Problem)은 다루지 않고 초기 위치를 알고 시작한다는 전제가 있다.

**RViz QoS 주의점:** 지도(`/map`)가 이미 publish된 뒤에 RViz를 켜면 지도가 안 보일 수 있다. 이때는 RViz에서 Map 토픽의 Durability를 **Transient Local**로 바꿔야 마지막으로 publish된 지도를 받을 수 있다. 3일차 QoS와 5일차 `/tf_static`과 같은 원리이다.

### 2.6 SLAM Failure

SLAM이 실패하는 원인은 다음과 같다.

- 고속 주행 · 고속 회전 (스캔 사이에 너무 많이 움직여서 스캔 매칭이 어려움)
- 센서(LiDAR · IMU) 오차
- 오도메트리(엔코더) 노이즈
- 대칭 구조 (비슷하게 생긴 곳이 많아 위치를 헷갈림 → 랜드마크 배치나 초기 위치 설정으로 해결)

### 2.7 Frontend / Backend와 Loop Closure

| 구분 | 하는 일 |
| --- | --- |
| Frontend | 센서 처리와 그래프 구축 (스캔 매칭 · ICP · NDT 등으로 로봇 위치와 랜드마크 추정) |
| Backend | 그래프 최적화 · Loop Closure |

**Robot Factor Graph**는 SLAM의 위치 추정과 최적화 문제를 그래프로 표현해서 푸는 수학 모델이다.

- State (Node) : 로봇 자세 · 랜드마크
- Factor (Edge) : 움직임(Motion) · 관측(Observation)

**Loop Closure**는 로봇이 한 바퀴 돌아 이전에 왔던 곳을 다시 알아봤을 때 "여기는 아까 그곳"이라는 연결(edge)을 추가하는 것이다. 그동안 쌓인 오차가 그래프 최적화로 한꺼번에 보정되어서 휘어진 지도가 바르게 펴진다.

### 2.8 Sensor Fusion과 EKF

센서 데이터는 관측값일 뿐 진실(ground truth)이 아니다.

| 센서 | 역할 | 특징 |
| --- | --- | --- |
| LiDAR | 주변 구조 파악 | 거리는 정확하지만 누적 위치 정보는 없음 |
| Odometry | 이동 추적 | 부드럽게 추적하지만 drift 발생 |
| IMU | 순간 변화 감지 | 반응이 빠르지만 bias 존재 |

센서 융합의 목적은 각 센서의 약점을 서로 보완하고 믿을 수 있는 정보에 더 큰 가중치를 주어 평균을 내는 것이다. 그래서 **IMU + Odom + LiDAR → Best Estimate Pose**를 얻는다.

- **KF (칼만 필터)** : 선형 모델에만 쓸 수 있다.
- **EKF (확장 칼만 필터)** : 로봇 이동처럼 cos θ · sin θ가 들어가는 비선형 모델을 미분해서 선형으로 근사한 뒤 칼만 필터를 적용한다.
- **EKF와 AMCL의 관계** : EKF는 30 ~ 100 Hz로 빠르게 돌면서 미세한 움직임을 반영하고 AMCL은 1 ~ 5 Hz로 느리게 LiDAR를 지도와 대조해 큰 오차를 바로잡는다.

### 2.9 config 파일(`/opt`)을 직접 수정하면 안 되는 이유

ROS2 패키지를 apt로 설치하면 설정 파일이 `/opt/ros/jazzy/share/...`에 들어간다. 이 파일을 `sudo nano`로 직접 고치면 두 가지 문제가 생긴다.

- 내 컴퓨터에서만 동작하고 다른 컴퓨터에서는 같은 결과가 나오지 않는다.
- `sudo apt update` / `upgrade`로 패키지가 갱신되면 파일이 덮어써져서 설정이 모두 사라진다.

그래서 원본은 그대로 두고 **내 패키지로 복사해서 수정하고 launch 파일에서 내 파일을 가리키도록** 바꿔야 한다. 이것이 `8_custom_config` 패키지를 만든 이유이다.

---

## 3. 실습 1: SLAM으로 지도 만들기 (`map/`)

```bash
ros2 launch slam_toolbox online_async_launch.py                     # 맵핑 시작
ros2 run nav2_map_server map_saver_cli -f $HOME/robot_navigation/colcon_ws/map/world_map   # 지도 저장
```

| 파일 | 지도 대상 | resolution | 크기 (픽셀) | 비고 |
| --- | --- | --- | --- | --- |
| `world_map.pgm/.yaml` | TurtleBot3 기본 월드 (`turtlebot3_world`) | 0.05 | 112 × 103 | 기본 해상도 |
| `more_detail_map.pgm/.yaml` | TurtleBot3 기본 월드 | 0.01 | 557 × 516 | 해상도를 5배 높여서 다시 맵핑 |
| `custom_world.pgm/.yaml` | 직접 만든 월드 (`6_gazebo/worlds/custom_world.world`) | 0.05 | 96 × 95 | `8_custom_config`로 만든 지도 |

| world_map (0.05) | more_detail_map (0.01) | custom_world (0.05) |
| --- | --- | --- |
| ![world_map](images/world_map.png) | ![more_detail_map](images/more_detail_map.png) | ![custom_world](images/custom_world.png) |

`more_detail_map`은 `mapper_params_online_async.yaml`의 `resolution`을 0.05에서 0.01로 바꿔서 만들었다. 칸이 5배 작아져 벽과 기둥 윤곽은 더 정밀해졌다. 하지만 LiDAR 빔(360개 · 1° 간격)이 작은 칸을 다 채우지 못해서 빈 공간 안에 회색(Unknown) 줄무늬가 많이 남았다. 해상도를 무조건 높인다고 좋은 지도가 되는 것은 아니라는 것을 확인했다.

만든 지도는 Nav2에서 이렇게 불러와 사용한다.

```bash
ros2 launch nav2_bringup bringup_launch.py map:=$HOME/robot_navigation/colcon_ws/map/world_map.yaml use_sim_time:=true
```

---

## 4. 실습 2: 센서 융합 SLAM (`7_sensor_fusion`)

### 4.1 패키지 구조

```
7_sensor_fusion/
├── config/ekf.yaml                        # EKF 설정 (robot_localization 원본을 복사해 와서 내용 교체)
├── launch/sensor_fusion_slam.launch.py    # Gazebo + EKF + SLAM + RViz + 주행 노드를 한 번에 실행
├── setup.py                               # launch와 config를 install 폴더로 복사하도록 등록
└── package.xml
```

### 4.2 파일별 출처와 용도

| 파일 | 원본 출처 | 용도 | 수정한 내용 |
| --- | --- | --- | --- |
| `config/ekf.yaml` | `/opt/ros/jazzy/share/robot_localization/params/ekf.yaml` | `ekf_node`에 넣을 파라미터 | 원본을 `cp`로 복사한 뒤 전체 교체 |
| `launch/sensor_fusion_slam.launch.py` | 수업 가이드 "SLAM Launch 파일 예시" | 실습 전체를 한 번에 실행 | 수업 가이드 EKF 노드 추가 · RViz 설정 파일과 주행 노드 이름 채움 |

### 4.3 ekf.yaml: 어떤 센서의 어떤 값을 쓰는가

```yaml
frequency: 30.0                  # 30 Hz로 융합 결과 계산
two_d_mode: true                 # 바닥을 달리는 로봇이라 z · roll · pitch 무시
world_frame: odom                # odom 기준으로 융합 (map은 SLAM이 담당)
base_link_frame: base_footprint
publish_tf: true                 # 융합 결과로 odom → base_footprint TF를 직접 발행

odom0: /odom                     # 입력 1: 바퀴 엔코더 오도메트리 (Gazebo DiffDrive)
imu0: /imu                       # 입력 2: IMU
```

`odom0_config`와 `imu0_config`는 15칸짜리 true/false 배열이다. 순서는 위치(x · y · z) · 자세(roll · pitch · yaw) · 선속도(3) · 각속도(3) · 선가속도(3)이다.

| 센서 | 사용하는 값 (true) | 이유 |
| --- | --- | --- |
| `/odom` | x · y 위치 · x · y 선속도 | 바퀴는 이동 거리를 잘 잰다 · yaw는 바퀴가 미끄러지면 틀어지므로 IMU에 맡김 |
| `/imu` | z축 각속도(yaw 회전 속도) · x축 선가속도 | IMU는 회전을 빠르고 정확하게 감지 · 절대 각도는 bias가 쌓이므로 속도만 사용 |

### 4.4 sensor_fusion_slam.launch.py: 무엇을 실행하는가

```python
set_model = SetEnvironmentVariable(name='TURTLEBOT3_MODEL', value='burger')   # 1. 로봇 모델 지정

gazebo = IncludeLaunchDescription(...                                         # 2. Gazebo 월드 + 로봇
    FindPackageShare('turtlebot3_gazebo'), 'launch', 'turtlebot3_world.launch.py')

robot_localization_node = Node(                                               # [추가] EKF 센서 융합
    package='robot_localization', executable='ekf_node', name='ekf_filter_node',
    parameters=[PathJoinSubstitution([FindPackageShare('7_sensor_fusion'), 'config', 'ekf.yaml'])])

slam_toolbox = IncludeLaunchDescription(...                                   # 3. SLAM
    FindPackageShare('slam_toolbox'), 'launch', 'online_async_launch.py')

rviz = ExecuteProcess(cmd=['rviz2', '-d', '~/.rviz2/class_default.rviz'])    # 4. RViz (저장해 둔 화면 설정)

navigate = ExecuteProcess(cmd=['gnome-terminal', '--', 'bash', '-c',          # 5. 5일차 장애물 회피 노드
    'source ...; ros2 run 3_lidar simple_oa; exec bash'])
```

`name='ekf_filter_node'`가 `ekf.yaml` 맨 위의 `ekf_filter_node:`와 같아야 파라미터가 적용된다.

---

## 5. 실습 3: 원본을 복사해서 쓰는 패키지 (`8_custom_config`)

### 5.1 패키지 구조

```
8_custom_config/
├── config/
│   ├── ekf.yaml                           # robot_localization 원본 → 7_sensor_fusion과 같은 내용
│   ├── mapper_params_online_async.yaml    # slam_toolbox 원본 → 수정함
│   └── turtlebot3_burger_bridge.yaml      # turtlebot3_gazebo 원본 → 그대로
├── launch/
│   ├── custom_slam.launch.py              # 전체 실행 (7_sensor_fusion의 launch를 바탕으로 작성)
│   ├── my_world_edit.launch.py            # turtlebot3_gazebo의 turtlebot3_world.launch.py 복사 → 수정
│   ├── spawn_my_burger.launch.py          # turtlebot3_gazebo의 spawn_turtlebot3.launch.py 복사 → 수정
│   └── online_async_custom.launch.py      # slam_toolbox의 online_async_launch.py 복사 → 수정
├── models/turtlebot3_burger/
│   ├── model.sdf                          # turtlebot3_gazebo 원본 모델 (gz-sim용)
│   ├── model-1_4.sdf                      
│   └── model.config                       
├── setup.py                               # glob으로 launch · config · models 폴더 통째로 설치
└── package.xml
```

### 5.2 파일별 출처 · 용도 · 수정 내용

원본은 모두 `/opt/ros/jazzy/share/` 아래에 있는 파일이다.

#### launch 폴더

**`custom_slam.launch.py`** : 전체 실행 파일
- 원본 : `7_sensor_fusion/launch/sensor_fusion_slam.launch.py`
- 용도 : Gazebo · SLAM · RViz · 주행 노드를 한 번에 실행
- 수정 :
    - Gazebo 실행 → `my_world_edit.launch.py`로 변경
    - SLAM 실행 → `online_async_custom.launch.py`로 변경
    - EKF 노드는 넣지 않음

**`my_world_edit.launch.py`** : 월드 실행
- 원본 : `turtlebot3_gazebo/launch/turtlebot3_world.launch.py`
- 용도 : Gazebo를 켜고 TurtleBot3 기본 월드를 불러온 뒤 로봇을 넣음
- 수정 :
    - 월드 파일 : `turtlebot3_world.world` → `6_gazebo/worlds/custom_world.world`
    - 로봇 스폰 : 원본 스폰 파일 → `spawn_my_burger.launch.py`

**`spawn_my_burger.launch.py`** : 로봇 스폰
- 원본 : `turtlebot3_gazebo/launch/spawn_turtlebot3.launch.py`
- 용도 : `model.sdf`로 로봇을 Gazebo에 넣고 ROS ↔ Gazebo 토픽을 연결
- 수정 :
    - 모델 경로 : `turtlebot3_gazebo/models/...` → `8_custom_config/models/turtlebot3_burger/model.sdf`
    - 브리지 설정 경로는 원본 그대로

**`online_async_custom.launch.py`** : SLAM 실행
- 원본 : `slam_toolbox/launch/online_async_launch.py`
- 용도 : 비동기 SLAM 노드 실행
- 수정 :
    - 파라미터 파일 : `slam_toolbox/config/...` → `8_custom_config/config/mapper_params_online_async.yaml`

#### config 폴더

**`mapper_params_online_async.yaml`** : SLAM 설정
- 원본 : `slam_toolbox/config/mapper_params_online_async.yaml`
- 용도 : SLAM 파라미터
- 수정 :

    | 항목 | 원본 | 수정 |
    | --- | --- | --- |
    | `minimum_time_interval` | 0.5 | 0.1 |
    | `minimum_travel_distance` | 0.5 | 0.05 |
    | `minimum_travel_heading` | 0.5 | 0.05 |
    | `resolution` | 0.05 | 0.05 (그대로) |

**`ekf.yaml`** : EKF 설정
- 원본 : `robot_localization/params/ekf.yaml`
- 용도 : 센서 융합 파라미터
- 수정 : 수업 가이드 내용으로 전체 교체 (`7_sensor_fusion`의 파일과 같음)

**`turtlebot3_burger_bridge.yaml`** : 브리지 설정
- 원본 : `turtlebot3_gazebo/params/turtlebot3_burger_bridge.yaml`
- 용도 : Gazebo 토픽(`/scan` · `/odom` · `/tf` · `/imu` · `/cmd_vel` 등)을 ROS 토픽과 연결
- 수정 : 없음 (원본 그대로)

#### models 폴더

**`model.sdf`** : 로봇 모델
- 원본 : `turtlebot3_gazebo/models/turtlebot3_burger/model.sdf`
- 용도 : 로봇 모양 · 바퀴 · LiDAR · IMU · 주행 플러그인 정의
- 수정 :
    - LiDAR 노이즈 `stddev 0.01` 

#### setup 파일

**`setup.py`**
- 원본 : `ros2 pkg create`로 자동 생성
- 용도 : 패키지 설치 정보
- 수정 : `glob`으로 폴더 안의 파일을 한 번에 install 폴더로 복사하도록 등록