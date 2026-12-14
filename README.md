# 최종 프로젝트: 시뮬레이션 자율주행 파이프라인의 실제 PCB 로봇 적용

신승민 (202435002) · 로봇 자율주행: 고수준 판단 및 저수준 제어

Gazebo 시뮬레이션에서 완성한 장애물 회피 · SLAM · Nav2 자율주행 파이프라인을 실제 PCB 로봇(ESP32 + LD06 LiDAR + 4륜 Encoder 모터)에 적용했다.
시뮬레이션에서 Gazebo가 대신 만들어 주던 `/scan`, `/odom`, TF를 실제 로봇에서는 MCU와 PC가 직접 계산하고 발행하도록 설계 · 구현했다.

## 목차

1. [실행 방법](#1-실행-방법)
2. [필수 의존성](#2-필수-의존성)
3. [이론적 배경](#3-이론적-배경)
4. [프로젝트 1: 장애물 회피 알고리즘](#4-프로젝트-1-장애물-회피-알고리즘)
5. [프로젝트 2: Nav2 튜닝과 Behavior Tree](#5-프로젝트-2-nav2-튜닝과-behavior-tree)
6. [최종 프로젝트 개요](#6-최종-프로젝트-개요)
7. [최종 프로젝트 소스 코드 및 기타 파일 세부 설명](#7-최종-프로젝트-소스-코드-및-기타-파일-세부-설명)
8. [최종 프로젝트 결과 설명](#8-최종-프로젝트-결과-설명)
9. [최종 프로젝트 시연 영상](#9-최종-프로젝트-시연-영상)
10. [기타 참고 사항](#10-기타-참고-사항)

---

## 1. 실행 방법

### 1.1 설치 (git clone 후 파일 배치)

```bash
cd ~
git clone <이 저장소 주소> FinalProject_repo
R=~/FinalProject_repo/FinalProject/robot_navigation

# ROS2 패키지
mkdir -p ~/robot_navigation/colcon_ws/src
cp -r $R/colcon_ws/src/final_project ~/robot_navigation/colcon_ws/src/

# 지도 · RViz 설정 · Behavior Tree (launch / nav2_params.yaml 이 이 위치를 사용)
mkdir -p ~/robot_navigation/colcon_ws/{map,rviz,behavior_trees}
cp $R/colcon_ws/map/final_map.{pgm,yaml}        ~/robot_navigation/colcon_ws/map/
cp $R/colcon_ws/rviz/final_config.rviz          ~/robot_navigation/colcon_ws/rviz/
cp $R/colcon_ws/behavior_trees/nav_{to,thru}.xml ~/robot_navigation/colcon_ws/behavior_trees/

# 펌웨어
mkdir -p ~/robot_navigation/firmware
cp -r $R/firmware/esp32 ~/robot_navigation/firmware/

cd ~/robot_navigation/colcon_ws
colcon build --packages-select final_project
source install/setup.bash
```

| 파일 | 사용하는 곳 | 위치 |
|---|---|---|
| 지도 | `full_navigation.launch.py` (`map` 인자 기본값) | `~/robot_navigation/colcon_ws/map/final_map.yaml` |
| RViz 설정 | `full_navigation.launch.py` (`rviz_config` 인자 기본값) | `~/robot_navigation/colcon_ws/rviz/final_config.rviz` |
| Behavior Tree | `nav2_params.yaml` → `bt_navigator.default_nav_to_pose_bt_xml` | `/home/ssm/robot_navigation/colcon_ws/behavior_trees/nav_to.xml` |

> Behavior Tree 경로는 `nav2_params.yaml`에 절대 경로로 적혀 있다. 사용자 이름이 `ssm`이 아니면 아래처럼 경로를 바꾼다.
> ```bash
> sed -i "s|/home/ssm/|$HOME/|" ~/robot_navigation/colcon_ws/src/final_project/config/nav2_params.yaml
> cd ~/robot_navigation/colcon_ws && colcon build --packages-select final_project
> ```

### 1.2 펌웨어 빌드 · 업로드

`main/main.cpp`의 `ROS_DOMAIN_ID`(기본 49)를 PC의 `ROS_DOMAIN_ID`와 같게 맞춘다.

```bash
idfsh                                   # ESP-IDF 환경 활성화 (scripts/idfsh)
cd ~/robot_navigation/firmware/esp32
idf.py build                            # 처음 빌드 시 micro-ROS 라이브러리까지 빌드 (약 15분)
idf.py -p /dev/ttyUSB0 flash
```

- WSL에서는 PowerShell에서 `usbipd attach --wsl --busid <BUSID>`로 ESP32(CH340)를 먼저 연결한다.
- micro-ROS는 USB 시리얼(UART0, 921600 baud)로 통신한다. Agent가 포트를 쓰므로 `idf.py monitor`는 꺼 둔다.

### 1.3 맵핑

```bash
# 터미널 1: micro-ROS Agent
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0 -b 921600

# 터미널 2: Static TF + Dynamic TF
ros2 launch final_project pcb_robot_state_publisher.launch.py &
ros2 run final_project odom_dynamic_tf

# 터미널 3: SLAM
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=false \
  slam_params_file:=$(ros2 pkg prefix final_project)/share/final_project/config/mapper_params_online_async.yaml

# 터미널 4: 원격 조종 (z 키로 속도를 0.2 이하로 낮춘 뒤 i / j / l / k)
ros2 run teleop_twist_keyboard teleop_twist_keyboard

# 지도 저장
ros2 run nav2_map_server map_saver_cli -f ~/robot_navigation/colcon_ws/map/final_map
```

Agent가 연결 로그(`session established`)를 출력하지 않으면 ESP32의 리셋(EN) 버튼을 누른다.

### 1.4 자율주행 (단일 명령어)

```bash
ros2 launch final_project full_navigation.launch.py
```

micro-ROS Agent, `pcb_robot_state_publisher`, `odom_dynamic_tf`, Nav2(map_server + AMCL + MPPI + BT), RViz2가 한 번에 실행된다.
RViz2에서 `2D Pose Estimate`로 초기 위치를 지정한 뒤 `Goal Pose`로 목표를 지정한다.

| 인자 | 기본값 | 설명 |
|---|---|---|
| `map` | `~/robot_navigation/colcon_ws/map/final_map.yaml` | 사용할 지도 |
| `rviz_config` | `~/robot_navigation/colcon_ws/rviz/final_config.rviz` | RViz 설정 |
| `start_agent` | `true` | Agent를 따로 띄운 경우 `false` |

---

## 2. 필수 의존성

| 구분 | 항목 |
|---|---|
| OS | Ubuntu 24.04 (WSL2 포함) |
| ROS2 | Jazzy |
| ROS2 패키지 | `nav2_bringup`, `slam_toolbox`, `robot_state_publisher`, `teleop_twist_keyboard`, `tf2_ros`, `rviz2` |
| micro-ROS | `micro_ros_agent` (colcon_ws에서 소스 빌드), `micro-ros/micro_ros_espidf_component ^24.0.0` |
| MCU | ESP-IDF v5.5 (EIM 설치), ESP32 + CH340 USB-Serial |
| 센서 · 구동 | LD06 LiDAR (UART 230400), 엔코더 DC 모터 4개 (2083 PPR), 모터 드라이버 |
| Windows (WSL 사용 시) | `usbipd-win` |

```bash
sudo apt install ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox \
                 ros-jazzy-robot-state-publisher ros-jazzy-teleop-twist-keyboard
```

---

## 3. 이론적 배경

### 3.1 차동 구동 기구학

좌우 바퀴 선속도 `v_L`, `v_R`, 바퀴 간격 `L`에 대해

```
v = (v_R + v_L) / 2          ω = (v_R − v_L) / L          (정기구학: 바퀴 → 로봇)
v_L = v − ω·L/2              v_R = v + ω·L/2              (역기구학: /cmd_vel → 바퀴)
```

4륜 로봇이지만 같은 쪽 앞뒤 바퀴를 하나로 묶어 차동 구동으로 다룬다.

### 3.2 Odometry

엔코더 변위로 로봇 위치를 누적 적분한다. 한 주기 동안 이동 거리 `ds = (d_L + d_R)/2`, 회전 `dθ = (d_R − d_L)/L`이고, 중간 각도 `θ + dθ/2` 방향으로 이동했다고 보고

```
x += ds·cos(θ + dθ/2)     y += ds·sin(θ + dθ/2)     θ += dθ
```

를 적분한다. 미끄러짐과 오차가 누적(drift)되므로 Localization으로 보정해야 한다.

### 3.3 TF 트리

```
map ──(AMCL / slam_toolbox)──▶ odom ──(odom_dynamic_tf)──▶ base_footprint ──(URDF, static)──▶ base_link ──▶ base_scan
```

- `map → odom`: 지도 기준 보정량. Odometry 누적 오차를 흡수한다.
- `odom → base_footprint`: Odometry 적분 결과. 연속적이지만 drift가 있다.
- `base_footprint → base_scan`: 로봇 구조로 정해지는 고정 변환.

### 3.4 SLAM과 Localization

- **slam_toolbox (online async)**: 스캔 매칭으로 pose graph를 만들고 loop closure로 최적화해 Occupancy Grid 지도를 만든다.
- **AMCL**: 입자 필터. 입자마다 Odometry 모델로 이동시키고 스캔과 지도의 일치도로 가중치를 갱신 · 재샘플링해 위치를 추정한다. 추정 결과를 `map → odom` TF로 발행한다.

### 3.5 Nav2

| 구성 | 사용한 것 | 역할 |
|---|---|---|
| Global Planner | NavFn (Dijkstra) | 전역 지도에서 목표까지 경로 |
| Controller | MPPI | 샘플링한 여러 궤적을 critic 비용으로 평가해 최적 속도 명령 생성 |
| Costmap | Static / Obstacle(Voxel) / Inflation Layer | 지도 + 실시간 장애물 + 안전 거리 |
| BT Navigator | Behavior Tree | 계획 · 추종 · 복구 동작의 실행 순서 결정 |

### 3.6 micro-ROS와 FreeRTOS

- **micro-ROS**: MCU용 ROS2. MCU의 XRCE-DDS Client가 PC의 Agent를 통해 ROS2(DDS) 네트워크에 참여한다.
- **FreeRTOS**: 센서 수신, Odometry 적분, 모터 제어, 통신을 각각 독립 Task로 나누고 우선순위와 코어를 지정해 주기를 보장한다.

---

## 4. 프로젝트 1: 장애물 회피 알고리즘

패키지: `colcon_ws/src/3_lidar`

### 4.1 프로젝트 #1: LiDAR 기반 저수준 장애물 회피 (실제 로봇)

![프로젝트 1 알고리즘](docs/images/1_project01_algorithm.png)

전방 거리 판단과 좌우 여유 공간 비교로 실시간 회피 주행을 한다.

| 단계 | 동작 |
|---|---|
| 01 거리 측정 | LiDAR 거리값에서 전방 · 좌 · 우 구간의 최소 거리를 계산 |
| 02 전진 또는 정지 | 전방 안전거리가 확보되면 전진, 아니면 정지 |
| 03 회피 방향 결정 | 좌우 거리를 비교해 여유 공간이 큰 방향으로 회전 |
| 04 회전 안정화 | 회피 중에는 회전 방향을 유지하고, 회전 직후 스캔 1회를 건너뛰어 좌우 판단이 흔들리지 않게 함 |

같은 아이디어를 ROS2로 옮긴 것이 `3_lidar`의 `simple_oa.py`(정면 ±30° 최소 거리 0.25 m 기준 직진 / 넓은 쪽 회전)와 `simple_yaw_oa.py`(`/odom` yaw로 목표 각도 30°만큼 정확히 회전하는 `MOVE` / `TURN` 상태 기계)다.

시연 영상 (실제 로봇, 7초): [1_LiDAR_Obstacle_Avoidance_시연 영상.mp4](docs/videos/1_LiDAR_Obstacle_Avoidance_시연%20영상.mp4)

### 4.2 탈출 기재를 포함한 장애물 회피 (`simple_escape_oa.py`)

![FSM Diagram](docs/images/2_FSM%20Diagram.png)

| State | 동작 | Transition |
|---|---|---|
| `MOVE` | 직진 | 정면이 막히면 → `TURN` (연속 회전 횟수 +1) / 연속 회전이 6회 이상이면 → `ESCAPE` |
| `TURN` | 목표 yaw(±30°)까지 제자리 회전 | 목표 yaw 도달(오차 0.05 rad) → `MOVE` |
| `ESCAPE` | 1단계: 1초 동안 0.1 m/s 후진(뒤 150°~210°가 막히면 생략) · 2단계: 90°~180° 무작위 목표 yaw 설정 | 목표 설정 후 → `TURN` (연속 회전 횟수 0으로 초기화) |

- **갇힘 판정**: 연속 회전 횟수 `turn_count`가 `max_turns = 6`에 도달하면 좁은 구석에 갇힌 것으로 본다.
- **횟수 초기화**: 연속 회전이 시작된 위치(`anchor`)에서 0.3 m 이상 벗어나야 `turn_count`를 0으로 되돌린다. 제자리에서 직진 · 회전만 반복하는 경우를 탈출 상황으로 정확히 잡기 위해서다.
- **무작위 회전**: 같은 방향으로만 빠져나오려다 다시 갇히는 반복을 깨기 위해 탈출 각도와 방향을 무작위로 정한다.

시연 영상 (`custom_world.world` 맵핑): [2_탈출 기재 장애물 회피 주행_시연 영상.mp4](docs/videos/2_탈출%20기재%20장애물%20회피%20주행_시연%20영상.mp4)

---

## 5. 프로젝트 2: Nav2 튜닝과 Behavior Tree

### 5.1 `narrow_world.world` 자율주행: Costmap · MPPI 튜닝

패키지: `colcon_ws/src/10_costmap` (`config/nav2_params.yaml`)

**Costmap: Global은 통로 중앙 경로 유도, Local은 실제 통과 가능한 궤적 확보**

| 파라미터 | Global | Local |
|---|---|---|
| `robot_radius` | 0.22 → **0.09 m** | 0.22 → **0.09 m** |
| `inflation_radius` | 0.70 → **0.35 m** | 0.70 → **0.25 m** |
| `cost_scaling_factor` | 3.0 유지 | 3.0 → **6.0** |
| `resolution` | 0.05 m 유지 | 0.05 m 유지 |

- **Global: 넓고 완만한 비용 경사.** inflation을 Local보다 크게 scaling을 작게 두어 비용이 통로 전체에 완만하게 퍼지게 했다. 비용이 가장 낮은 통로 중앙으로 경로가 계획된다.
- **Local: 좁고 가파른 비용 경사.** inflation을 작게 scaling을 크게 두어 벽 바로 근처만 비용이 높다. 좁은 통로에서도 지나갈 수 있는 궤적이 남는다.
- Global은 **경로를 어디로 낼지**, Local은 **실제로 지나갈 수 있는지**를 판단하므로 목적에 맞게 다르게 설정했다.

**북쪽 통로 실험 (장애물 간격 0.31 m)**

| `robot_radius` | 중심 여유 | 주행 결과 |
|---|---|---|
| 0.120 m | 0.07 m | 경로 생성 불가 |
| 0.105 m | 0.10 m | 복구 7회 후 실패 |
| **0.090 m** | **0.13 m** | **37초 · 복구 0회로 통과** |

0.05 m 격자 해상도에서는 장애물 경계가 격자 단위로 부풀려 표현되어 실제보다 통과 여유가 줄어든다. 그래서 반경을 실제 로봇 크기보다 작게 잡아야 통로가 열렸다.

**MPPI: Critic 조합과 주행 안정화**

MPPI는 후보 궤적을 여러 critic의 가중 비용 합으로 평가하므로 개별 critic보다 **critic 사이의 균형**이 주행 성향을 정한다.

| 목적 | 조합 | 효과 |
|---|---|---|
| 경로 추종 | `PathAlign` 14 → **6**, `PathFollow` 5 · `PathAngle` 2 유지 | 경로에 지나치게 붙는 현상을 완화해 벽 회피 여유 확보 |
| 안전 | `CostCritic` 3.81 유지 + Local `cost_scaling_factor` 6.0 | 벽 가까이서는 안전(Cost)이 우선, 통로 중앙에서는 비용이 낮아 경로 추종이 우선 |
| 주행 방식 | `PreferForward` 5 → **2** + `vx_min` **−0.10 m/s** | 막힌 구간에서 짧게 후진한 뒤 방향을 다시 잡는 궤적 허용 |

| 파라미터 | 값 | 이유 |
|---|---|---|
| `vx_max` / `vx_min` | 0.22 / −0.10 m/s | Burger 최대 속도에 맞추고 짧은 후진만 허용 |
| `batch_size` | 2000 → 1000 | 계산량을 줄여 목표 제어 주기 20 Hz 유지 |
| Progress checker | 0.50 m / 10 s → 0.25 m / 15 s | 좁은 구간 저속 주행을 실패로 오판정하지 않도록 |

**결과**: 동 · 서 · 남 · 북 네 방을 좁은 통로와 지그재그 구간을 거쳐 주행했다. 가장 좁은 북쪽 통로는 37초, 복구 0회로 통과했다.

시연 영상: [3_narrow_world 자율 주행_시연 영상.mp4](docs/videos/3_narrow_world%20자율%20주행_시연%20영상.mp4)

### 5.2 Behavior Tree

패키지: `colcon_ws/src/11_bt` · 최종 BT: `colcon_ws/behavior_trees/nav_to.xml`

| 원본 BT | 수정한 BT |
|---|---|
| ![원본](docs/images/4_original_tree.png) | ![수정](docs/images/4_main_tree.png) |

![Relocalize SubTree](docs/images/4_relocalize_tree.png)

원본 `navigate_to_pose_w_replanning_and_recovery.xml`은 실패 원인과 상관없이 **지도 정리 → 회전 → 대기 → 후진**을 돌아가며 실행한다. 수정한 BT는 실패 원인(error code)에 따라 복구 가지를 하나만 고른다.

| 복구 가지 | 조건 | 동작 |
|---|---|---|
| `LocalizationRecovery` | 플래너 에러 203(시작점이 지도 밖) / 205(시작점이 장애물 안) | `Relocalize`: AMCL 입자를 지도 전체에 재배치(`ReinitializeGlobalLocalization`) → 두 바퀴 회전(`Spin 12.56 rad`)으로 수렴 → costmap 정리 |
| `ObstacleRecovery` | 경로 없음(플래너 복구 가능 에러) 또는 컨트롤러 실패 | `RoundRobin`: ① Global costmap 정리 + 1초 대기 ② 주변 costmap 정리 + 0.3 m 후진 ③ `Relocalize` |

- 주행 부분(1 Hz 재계획, 경로 추종, 1차 costmap 정리)은 원본과 같다.
- NavFn은 시작점이 벽 안이어도 205가 아니라 208(경로 없음)을 낼 수 있으므로 장애물 복구로도 해결되지 않으면 마지막에 위치 추정이 틀린 것으로 보고 `Relocalize`를 실행한다.

시연 영상

- 잘못된 Initial Pose → 위치 재추정: [4_Recovery_Localization_시연 영상.mp4](docs/videos/4_Recovery_Localization_시연%20영상.mp4)
- 경로 위 장애물 → 경로 재계획: [4_Recovery_Obstacle_시연 영상.mp4](docs/videos/4_Recovery_Obstacle_시연%20영상.mp4)

---

## 6. 최종 프로젝트 개요

### 6.1 시뮬레이션 데이터 → 실제 로봇 데이터

| 데이터 | 시뮬레이션 (Gazebo) | 실제 로봇 | 담당 |
|---|---|---|---|
| `/scan` | LiDAR 플러그인 | LD06 UART 패킷 파싱 → `LaserScan` | ESP32 `lidar_task` |
| `/odom` | DiffDrive 플러그인 | 엔코더 4개 → 위치 적분 → `Odometry` | ESP32 `odom_task` |
| `/cmd_vel` → 바퀴 | DiffDrive 플러그인 | 역기구학 → PWM | ESP32 `motor_task` |
| `base_footprint → base_scan` | 터틀봇 URDF | `pcb_robot.urdf` | `robot_state_publisher` |
| `odom → base_footprint` | Gazebo TF | `/odom` 구독 → TF 발행 | `odom_dynamic_tf` |
| `map → odom` | AMCL / slam_toolbox | 동일 | AMCL / slam_toolbox |
| 시간 | `/clock` (sim time) | PC 시간에 동기화한 MCU 시간 | `rmw_uros_sync_session` |

### 6.2 시스템 구조

```
[ESP32 / FreeRTOS]                                        [PC / ROS2 Jazzy]
 LD06 ─UART2─▶ lidar_task ──┐                            ┌─▶ slam_toolbox / AMCL / Costmap
                            ├─▶ micro_ros_task ═ /scan ══╡
 Encoder×4 ─ISR─▶ odom_task ┘       (Core 0)    ═ /odom ══╪─▶ odom_dynamic_tf ─▶ TF odom→base_footprint
                                                          │   robot_state_publisher ─▶ TF base_footprint→base_scan
 Motor×4 ◀─PWM─ motor_task ◀─────── micro_ros_task ◀═ /cmd_vel ═ Nav2 (MPPI + BT)
                                   USB Serial 921600 ◀═▶ micro-ROS Agent
```

### 6.3 토픽 · 발행 주기

| 토픽 | 메시지 | 방향 | 설계 주기 |
|---|---|---|---|
| `/scan` | `sensor_msgs/LaserScan` (360점, 1°) | MCU → PC | LiDAR 1회전마다 (약 10 Hz) |
| `/odom` | `nav_msgs/Odometry` | MCU → PC | 20 Hz (적분은 50 Hz) |
| `/cmd_vel` | `geometry_msgs/Twist` | PC → MCU | Nav2 controller 주기 |
| `/tf` | `odom → base_footprint` | PC | `/odom` 수신마다 |
| `/tf_static` | `base_footprint → base_link → base_scan` | PC | 1회 |

---

## 7. 최종 프로젝트 소스 코드 및 기타 파일 세부 설명

### 7.1 파일 구성

```text
robot_navigation/
├── colcon_ws/
│   ├── src/final_project/
│   │   ├── config/nav2_params.yaml                 Nav2 파라미터 (실제 로봇용 + BT 설정)
│   │   ├── config/mapper_params_online_async.yaml  slam_toolbox 파라미터
│   │   ├── final_project/odom_dynamic_tf.py        /odom → TF(odom → base_footprint)
│   │   ├── launch/full_navigation.launch.py        자율주행 단일 실행
│   │   ├── launch/nav_bringup_final.launch.py      map_server + AMCL + Nav2
│   │   ├── launch/pcb_robot_state_publisher.launch.py  URDF → Static TF
│   │   ├── urdf/pcb_robot.urdf                     PCB 로봇 모델
│   │   └── worlds/                                 보관용 (setup.py 미포함)
│   ├── behavior_trees/nav_to.xml, nav_thru.xml     프로젝트 2의 BT
│   ├── map/final_map.{pgm,yaml}                    실제 환경 지도
│   └── rviz/final_config.rviz
├── firmware/esp32/
│   ├── main/main.cpp                               RTOS Task · micro-ROS
│   ├── main/esp32_serial_transport.{c,h}           micro-ROS USB 시리얼 transport
│   ├── app-colcon.meta                             micro-ROS 빌드 옵션 (custom transport)
│   └── sdkconfig
└── scripts/idfsh, groot2, arduino-ide
```

### 7.2 `main.cpp`: RTOS Task

| Task | Core | Priority | 주기 | 역할 |
|---|---|---|---|---|
| `lidar_task` | 1 | 6 | UART 수신 대기 | 47바이트 패킷(`0x54 0x2C`, 12점) 파싱, 각도 변환, 1회전 완성 시 공유 버퍼에 commit |
| `odom_task` | 1 | 5 | 50 Hz (`vTaskDelayUntil`) | 엔코더 카운트 → 좌우 이동량 → x, y, yaw, v, ω 적분 |
| `motor_task` | 1 | 4 | 50 Hz | `/cmd_vel` → 바퀴 목표 속도 → feed-forward + P 보정 → PWM, 0.5 s 무명령 시 정지 |
| `micro_ros_task` | 0 | 5 | executor (5 ms) | 시간 동기화, `/scan` · `/odom` 발행, `/cmd_vel` 구독 |
| encoder ISR | - | - | edge마다 | A/B상 양쪽 edge로 count ±1 (4체배) |

- **Task 분리 이유**: LiDAR 수신은 230400 baud로 계속 들어오므로 가장 높은 우선순위로 놓쳐선 안 되고, 적분과 제어는 일정한 주기가 중요하며, 통신은 지연이 생겨도 다른 Task에 영향을 주면 안 된다.
- **코어 배치**: 센서 · 제어 Task는 Core 1, 통신은 Core 0에 고정해 통신 지연이 제어 주기를 흔들지 않게 했다.
- **동기화**: micro-ROS(rcl) API는 thread-safe하지 않으므로 발행 · 구독은 `micro_ros_task`에서만 하고, 다른 Task와는 mutex로 보호한 공유 변수(`scan_shared`, odom 상태, cmd 값)로 데이터를 주고받는다.

**주요 계산**

| 항목 | 식 / 값 |
|---|---|
| LiDAR 각도 변환 | LD06은 180°가 정면, 시계 방향 증가 → `ros_deg = (180 − lidar_deg + 360) % 360` |
| 엔코더 분해능 | 2083 PPR × 4 = 8332 count/rev, `1 count = 2π × 0.0325 / 8332 m` |
| 좌 · 우 이동량 | 같은 쪽 앞뒤 바퀴 평균 |
| Odometry | `ds = (d_L + d_R)/2`, `dθ = (d_R − d_L)/L`, `L = 0.145 m`, 중간 각도 적분 |
| 모터 제어 | `v_L = v − ω·L/2`, `v_R = v + ω·L/2` → `PWM = v/MAX_WHEEL_SPEED × 255 + KP × (v_목표 − v_측정)`, 최소 PWM 60 (deadzone) |

### 7.3 `odom_dynamic_tf.py`

`/odom`을 BEST_EFFORT QoS로 구독하고, 메시지의 pose를 그대로 `odom → base_footprint` TF로 발행한다. 타임스탬프는 MCU가 PC 시간에 동기화해 넣은 값을 사용한다 (`use_current_time` 파라미터로 수신 시각 사용 가능).

### 7.4 `nav2_params.yaml` (실제 로봇용 변경)

프로젝트 2(5.1)에서 튜닝한 Costmap · MPPI 설정(inflation 0.25 / 0.35, Local scaling 6.0, `PathAlign` 6, `PreferForward` 2, `batch_size` 1000, `vx_min` −0.10)을 그대로 가져오고, 실제 로봇에 맞춰 아래 항목만 바꿨다.

| 항목 | 시뮬레이션 (Burger) | 실제 로봇 | 이유 |
|---|---|---|---|
| `robot_base_frame` / AMCL `base_frame_id` | `base_link` | `base_footprint` | `pcb_robot.urdf`의 TF 루트 |
| `laser_max_range` | 100.0 | 12.0 | LD06 최대 측정 거리 |
| `vx_max` / `wz_max` | 0.22 / 1.9 | 0.20 / 1.0 | 모터 성능, 4륜 skid-steer 회전 시 미끄러짐 감소 |
| `robot_radius` (Local / Global) | 0.09 / 0.09 | 0.15 / 0.15 | PCB 로봇 크기 (바퀴 포함 약 0.15 m) |
| `transform_tolerance` (controller · behavior) | 0.1 | 0.3 | MCU 통신 지연으로 TF가 늦게 도착하는 경우 허용 |
| `bt_navigator` BT | 기본 BT | `behavior_trees/nav_to.xml`, `nav_thru.xml` | 프로젝트 2의 원인별 복구 BT 적용 |

### 7.5 `pcb_robot.urdf`

| Joint | 부모 → 자식 | 위치 (m) |
|---|---|---|
| `base_joint` | `base_footprint → base_link` | z 0.0325 (바퀴 반지름) |
| `scan_joint` | `base_link → base_scan` | x 0.064, z 0.0642 |

### 7.6 micro-ROS 통신 설정

| 파일 | 설정 | 이유 |
|---|---|---|
| `sdkconfig` | `CONFIG_MICRO_ROS_ESP_UART_TRANSPORT=y` | Wi-Fi 대신 USB 시리얼 |
| `app-colcon.meta` | `RMW_UXRCE_TRANSPORT=custom`, `RMW_UXRCE_STREAM_HISTORY=16` | 직접 구현한 시리얼 transport 사용, 송신 버퍼 확대 |
| `esp32_serial_transport.c` | UART0, 921600 baud, 버퍼 2048 | `/scan`(약 1.5 KB) + `/odom`을 지연 없이 전송 |
| `main.cpp` | `esp_log_level_set("*", ESP_LOG_WARN)` | 같은 UART로 나가는 로그가 micro-ROS 프레임을 깨뜨리지 않게 |

---

## 8. 최종 프로젝트 결과 설명

### 8.1 맵핑

![final_map](docs/images/5_final_map.png)

| 항목 | 값 |
|---|---|
| 지도 크기 | 63 × 66 셀, 해상도 0.05 m → 약 3.2 × 3.3 m |
| 결과 | 왼쪽 위 직선 벽이 회전 후에도 어긋나지 않고 한 줄로 이어짐 → Odometry, TF, 스캔 각도 변환이 일관되게 동작 |
| 한계 | 오른쪽 아래 영역은 로봇이 충분히 접근하지 못해 벽이 점으로 흩어져 있고 닫히지 않았다. USB 케이블 길이 때문에 이동 범위가 제한됐다 |
| 개선 방향 | 케이블을 늘리거나 무선 통신을 안정화해 공간 전체를 돌며 루프를 닫은 뒤 다시 저장 |

### 8.2 실제 로봇 주행

시연 영상(38초)은 teleop로 PCB 로봇을 움직이며 slam_toolbox가 RViz2에 지도를 실시간으로 그리는 과정이다.

| 항목 | 결과 |
|---|---|
| `/cmd_vel` → 모터 | teleop 명령에 따라 전진 · 회전 동작, 키를 떼면 0.5 s 후 정지 |
| `/scan` · `/odom` → SLAM | 로봇 이동에 따라 지도가 확장되고, 회전 시에도 지도가 틀어지지 않음 |
| TF 트리 | `map → odom → base_footprint → base_link → base_scan`이 끊김 없이 연결됨 |
| Nav2 자율주행 | 저장한 `final_map`으로 `full_navigation.launch.py` 실행 환경을 구성했다. Goal Pose 주행 장면은 시간 관계 상 완벽하게 마무리 하지 못했다. |

### 8.3 통신 구조 설계 과정

실제 하드웨어에서 가장 큰 문제는 MCU-PC 통신이었다. 측정값과 해결 과정은 다음과 같다.

| 단계 | 문제 | 측정 | 해결 |
|---|---|---|---|
| 1 | 휴대폰 핫스팟 경유 Wi-Fi | ping 손실 6~50 %, 최대 979 ms, 엔티티 생성 실패 | PC 핫스팟 직결, 엔티티 생성 타임아웃 1 s → 5 s, Wi-Fi 절전 해제 |
| 2 | WSL2 mirrored 모드가 Windows 핫스팟 어댑터를 공유하지 않음 | Agent에 패킷 미도달 | Windows UDP 중계 (192.168.137.1:8889 → WSL 8888) |
| 3 | reliable 스트림 송신 창(512 B × 4) 부족 | `/odom` 1.3 Hz, `/scan` 0 Hz | MTU 1024, history 16, 발행 대기 시간 조정 → `/odom` 10.4 Hz, `/scan` 5.4 Hz |
| 4 | Wi-Fi 지연으로 `/scan`이 수 초~40 s 늦게 도착 | SLAM이 TF 캐시보다 오래된 스캔을 버림 | **USB 시리얼(921600 baud)로 전환** |

유선 전환 후에는 패킷 손실과 재전송 지연이 사라져 스캔이 TF 캐시 범위 안에서 도착했고 시연 영상처럼 맵핑 중 지도가 끊김 없이 갱신됐다. 대신 로봇 이동 범위가 USB 케이블 길이로 제한되는 trade-off가 생겼다.

---

## 9. 최종 프로젝트 시연 영상

[5_로봇 하드웨어 자율주행_시연 영상.mp4](docs/videos/5_로봇%20하드웨어%20자율주행_시연%20영상.mp4)

| 영상 | 내용 |
|---|---|
| [1_LiDAR_Obstacle_Avoidance](docs/videos/1_LiDAR_Obstacle_Avoidance_시연%20영상.mp4) | 프로젝트 1 저수준 장애물 회피 |
| [2_탈출 기재 장애물 회피 주행](docs/videos/2_탈출%20기재%20장애물%20회피%20주행_시연%20영상.mp4) | 탈출 기재 포함 장애물 회피, `custom_world` 맵핑 |
| [3_narrow_world 자율 주행](docs/videos/3_narrow_world%20자율%20주행_시연%20영상.mp4) | `narrow_world` 동서남북 방 자율주행 |
| [4_Recovery_Localization](docs/videos/4_Recovery_Localization_시연%20영상.mp4) | 잘못된 Initial Pose 복구 |
| [4_Recovery_Obstacle](docs/videos/4_Recovery_Obstacle_시연%20영상.mp4) | 경로 위 장애물 복구 |
| [5_로봇 하드웨어 자율주행](docs/videos/5_로봇%20하드웨어%20자율주행_시연%20영상.mp4) | 실제 PCB 로봇 맵핑 · 자율주행 |

발표 자료: [docs/발표 자료.pdf](docs/발표%20자료.pdf)

---

## 10. 기타 참고 사항

- 펌웨어에 Agent 재접속 기능이 없다. Agent(또는 launch)를 다시 실행하면 ESP32도 리셋해야 한다.
- micro-ROS 통신 방식(UDP ↔ 시리얼)을 바꾸면 `idf.py clean-microros` 후 다시 빌드해야 한다.
- `[CALIB]` 표시 상수(`WHEEL_BASE`, `MOTOR_MIN_PWM`, `MAX_WHEEL_SPEED`, `KP_WHEEL`, 엔코더 부호)는 로봇마다 실측해 맞춘다. 4륜 skid-steer는 실제 유효 바퀴 간격이 기구 치수보다 크게 나올 수 있다.