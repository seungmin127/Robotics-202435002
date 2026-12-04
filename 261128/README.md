# Robotics-202435002

Robotics AI 기술 문서 — 5일차

---

## 1. 개요

5일차에는 고수준 제어가 하는 일을 인지 → 계획 → 행동의 흐름으로 정리하고 인지 단계에서 쓰이는 센서(GNSS, 엔코더, LiDAR)의 특징, 로봇의 자세를 표현하는 방법(오일러 각, 쿼터니언) 그리고 ROS2에서 좌표계를 관리하는 TF(Transform)를 배웠다.

| 항목 | 내용 |
| --- | --- |
| 작성자 | 신승민 (202435002) |
| 기간 | 5일차 |
| 개발 환경 | Ubuntu + ROS2, TurtleBot3 |

| 실습 | 파일 | 관련 이론 |
| --- | --- | --- |
| 단순 장애물 회피 | `simple_oa.py` | LiDAR (`LaserScan`), 인지 → 계획 → 행동 |
| yaw 기반 정확한 회전 | `simple_yaw_oa.py` | 엔코더(오도메트리), 쿼터니언 → 오일러 변환 |
| 갇힘 감지 및 탈출 | `simple_escape_oa.py` | 상태 기계, 오도메트리 위치 |

---

## 2. 피지컬 AI와 자율 이동 로봇

### 2.1 피지컬 AI 유형

피지컬 AI는 AI가 화면 속에만 있는 것이 아니라 실제 물리 세계에서 몸을 가지고 움직이며 일하는 것을 말한다. 

- 휴머노이드
- 자율주행차
- 드론
- 무인 운반차 및 자율 이동 로봇 (AGV, AMR)

### 2.2 자율 이동 로봇

- 실시간으로 환경을 인식하고, 장애물을 회피하며 최적 경로를 생성한다.
- AI, 컴퓨터 비전, LiDAR 등과 결합해 인식·판단·제어 기능을 고도화한다.
- 공장, 물류센터, 건설 현장 등 다양한 산업 현장에서 활용된다.
- 사람 작업자와 로봇이 같은 작업 공간에서 안전하게 상호작용하며 협업한다.

---

## 3. 로봇 자율주행 흐름: 인지 → 계획 → 행동

1일차에 배운 고수준 제어는 다시 **인지(데이터 수집 및 분석) → 계획(목표, 경로 계획) → 행동(동작 제어)** 의 세 단계로 나눌 수 있다.

| 단계 | 하는 일 | 3일차 장애물 회피 로봇에서는 |
| --- | --- | --- |
| 인지 | 센서로 환경 데이터 수집, 전처리 및 특징 추출, 주변 환경·객체 인식, 로봇의 위치와 주변 상태 추정 | LiDAR 패킷을 읽어 각도별 거리 저장, 전방·좌·우 최소 거리 계산 |
| 계획 | 인지 정보로 상황 분석, 목표에 따른 행동 계획 수립, 목적지까지 최적 경로 생성 | 전방이 300 mm보다 가까우면 더 넓은 쪽으로 회전하기로 결정 |
| 행동 | 경로에 따른 이동 명령 생성, 속도·방향 제어, 주행 중 위치·자세 실시간 보정, 상황 변화에 따른 동작 제어 | IN1 / IN2로 전진, 정지, 좌·우회전 |

실제 자율주행에서는 인지에서 지도와 자기 위치를 추정하고(SLAM) 계획에서 목적지까지의 전체 경로를 만들고(Navigation) 행동에서 그 경로를 따라가도록 속도 명령을 MCU에 보낸다.

---

## 4. 인지 단계의 센서

### 4.1 GNSS와 엔코더

| 구분 | GNSS (위성 항법) | 엔코더 (바퀴 회전량) |
| --- | --- | --- |
| 측정 방식 | 위성 신호로 절대 위치와 속도 계산 | 바퀴의 회전량으로 주행 거리와 속도 추정 |
| 장점 | 오래 사용해도 드리프트(오차 누적)가 적어 전역 좌표 기준 위치 보정에 유리 | 저속에서도 비교적 안정적인 이동 정보 제공 |
| 단점 | 실내에서는 신호가 막혀 정확도가 떨어짐 | 타이어 슬립이나 미끄러짐이 생기면 오차가 계속 누적됨 |

두 센서는 장단점이 서로 반대이다. 엔코더는 짧은 시간의 움직임은 정확하지만 오래 달릴수록 오차가 쌓이고 GNSS는 순간 정확도는 낮아도 오차가 쌓이지 않는다. 그래서 실제 로봇은 엔코더, IMU(3일차), GNSS, LiDAR 등 여러 센서를 함께 사용해 서로의 약점을 보완한다(센서 퓨전). 실내 로봇은 GNSS를 쓸 수 없으므로 LiDAR로 위치를 보정한다.

### 4.2 LiDAR

| 구분 | 2D LiDAR | 3D LiDAR |
| --- | --- | --- |
| 특징 | 레이저를 수평 한 줄로 스캔 | 수평 레이저를 여러 채널(16, 32, 128채널 등)로 스캔 |
| 데이터 형태 | 평면 위의 (x, y) 좌표 | 3차원 Point Cloud, Voxel |
| 용도 | 2D 지도 작성, 장애물 회피, 위치 추정 | 야외 자율주행, 객체 인식, 정밀 측량, 3D 모델링 |

실습에서 사용한 LiDAR는 2D LiDAR이다. 레이저가 한 바퀴 돌며 각도마다 거리를 재기 때문에 각도(θ)와 거리(r)를 x = r cos θ, y = r sin θ로 바꾸면 평면 좌표가 된다.

**LiDAR 데이터 구조**

ROS2에서는 2D LiDAR 데이터를 `sensor_msgs/msg/LaserScan` 메시지로 주고받는다.

| 데이터 구조 | LaserScan 필드 | 의미 |
| --- | --- | --- |
| 최소·최대 각도 | `angle_min`, `angle_max` | 스캔을 시작하고 끝내는 각도 (라디안) |
| 해상도 | `angle_increment` | 측정점 사이의 각도 간격 |
| 샘플링 주기 | `time_increment` | 측정점 사이의 시간 간격 |
| 회전 주기 | `scan_time` | 한 바퀴 스캔에 걸리는 시간 |
| 최소·최대 거리 | `range_min`, `range_max` | 측정 가능한 거리 범위 (이 밖의 값은 무시) |
| 측정 거리 | `ranges[]` | 각도별 거리값 배열 (m) |
| 측정 강도 | `intensities[]` | 각도별 반사 강도 |

ROS2에서는 LiDAR 드라이버 노드가 이 작업을 대신하고 결과를 `LaserScan` 토픽으로 발행한다.

---

## 5. 로봇의 자세 표현

### 5.1 오일러 각 (roll, pitch, yaw)

| 회전 | 회전축 | 의미 |
| --- | --- | --- |
| roll | x축 | 좌우로 기울어짐 |
| pitch | y축 | 앞뒤로 기울어짐 |
| yaw | z축 | 바라보는 방향 (좌우 회전) |

- 바닥을 달리는 이동 로봇은 거의 기울어지지 않으므로 세 값 중 **yaw**(로봇이 어느 방향을 보고 있는지)가 가장 중요하다. `RobotPose`의 `theta`가 바로 yaw이다.
- 세 축의 회전을 정해진 순서대로 차례로 적용하는 방식이라 앞 회전이 뒤 회전의 기준이 되는 부모-자식 관계가 생긴다. 사람이 직관적으로 이해하기 쉽고 순서만 지키면 자세를 정확히 표현할 수 있다.
- **문제점 — 짐벌락(Gimbal Lock):** pitch가 ±90°가 되면 roll 축과 yaw 축이 같은 방향으로 겹쳐서 두 회전이 같은 움직임이 되어 버린다. 그 결과 회전 자유도 하나가 사라지고 그 근처에서는 자세 계산이 불안정해진다.

### 5.2 쿼터니언 (x, y, z, w)

쿼터니언은 회전을 4개의 값으로 표현하는 방법으로 짐벌락이 생기지 않아 ROS2를 비롯한 대부분의 로봇 소프트웨어에서 자세를 저장하고 계산할 때 사용한다.

```latex
x^2 + y^2 + z^2 + w^2 = 1
```

네 값의 제곱의 합은 항상 1이어야 한다(단위 쿼터니언). 이 조건이 깨지면 올바른 회전이 아니므로 직접 값을 넣을 때 특히 주의해야 한다. 아무 회전도 없는 상태는 `(x, y, z, w) = (0, 0, 0, 1)`이다.

| 구분 | 오일러 각 | 쿼터니언 |
| --- | --- | --- |
| 값 개수 | 3개 (roll, pitch, yaw) | 4개 (x, y, z, w) |
| 장점 | 직관적이라 사람이 읽고 입력하기 쉬움 | 짐벌락이 없고 회전 계산이 안정적 |
| 단점 | 짐벌락, 회전 순서에 따라 결과가 달라짐 | 값만 보고 자세를 떠올리기 어려움 |
| 주 사용처 | 사람에게 보여주거나 입력받을 때 | 내부 저장·계산, ROS2 메시지 |

---

## 6. TF (Transform)

### 6.1 TF란

TF는 ROS2에서 **좌표계 사이의 변환을 관리하는 시스템**으로 로봇 프로그래밍에서는 항상 사용한다. 로봇에는 지도, 로봇 몸체, LiDAR, IMU, 바퀴 등 각자의 좌표계가 있고 예를 들어 LiDAR가 "앞쪽 1 m에 장애물"이라고 알려주면 그것이 지도에서 어디인지 알기 위해 좌표계 사이의 위치·회전 관계가 필요하다.

- **Parent frame:** 기준이 되는 좌표계
- **Child frame:** 부모 좌표계를 기준으로 표현한 위치와 회전

### 6.2 TF 트리

좌표계들은 부모-자식 관계로 이어진 트리 구조를 이룬다.

```
map
 └─ odom
     └─ base_footprint
         └─ base_link
             ├─ caster_back_link
             ├─ imu_link
             ├─ base_scan
             ├─ wheel_left_link
             └─ wheel_right_link
```

| 변환 | 의미 | 종류 |
| --- | --- | --- |
| map → odom | 지도 기준으로 오도메트리 좌표계가 어디 있는지. SLAM이나 위치 추정이 엔코더의 누적 오차를 보정한다 | 동적 |
| odom → base_footprint | 출발점 기준으로 로봇이 얼마나 움직였는지. 엔코더(+IMU)로 계산한 오도메트리 | 동적 |
| base_footprint → base_link | 바닥에 투영한 로봇 중심에서 실제 몸체 중심까지 | 정적 |
| base_link → imu_link, base_scan, caster_back_link | 몸체에 고정된 센서·부품의 장착 위치 | 정적 |
| base_link → wheel_left_link, wheel_right_link | 바퀴가 회전하면서 계속 바뀜 | 동적 |

### 6.3 Static TF와 Dynamic TF

| 구분 | Static TF (정적) | Dynamic TF (동적) |
| --- | --- | --- |
| 관계 | 로봇이 움직여도 서로 간의 위치가 절대 변하지 않는 고정된 부품 사이의 관계 | 시간에 따라 변하는 위치 관계 (실시간 위치 추적) |
| 발행 방식 | 처음 실행할 때 한 번만 broadcast | 높은 주파수로 끊임없이 발행하고 갱신 |
| 네트워크 부하 | 낮음 | 상대적으로 높음 |
| 토픽 | `/tf_static` | `/tf` |
| 예 | base_link → base_scan (LiDAR 장착 위치) | odom → base_footprint (로봇 이동) |

`/tf_static`은 한 번만 발행되기 때문에, 나중에 실행된 노드도 그 값을 받을 수 있도록 QoS 지속성 설정 중 **Transient Local**을 사용한다.

### 6.4 Broadcaster와 Listener

| 구분 | Broadcaster | Listener |
| --- | --- | --- |
| 역할 | 좌표계 정보 발행 | 좌표계 정보 수집 및 변환 계산 |
| 동작 | 각 링크 사이의 상대 위치를 실시간으로 broadcast. 동적 TF와 정적 TF를 나누어 전송 | 네트워크로 broadcast된 TF 데이터를 받아 메모리 버퍼에 저장하고 특정 시점의 두 좌표계 사이 위치 관계를 계산 |

Listener는 바로 연결된 부모-자식 사이가 아니어도 트리를 따라 변환을 이어 붙여 `map` 기준의 `base_scan` 위치처럼 멀리 떨어진 좌표계 사이의 관계도 계산해 준다.

### 6.5 TF 메시지 구조

TF는 `geometry_msgs/msg/TransformStamped` 메시지로 주고받으며, 크게 세 부분으로 이루어진다.

```
header
  stamp            # 이 변환이 측정된 시각
  frame_id         # 부모 좌표계 (예: base_link)
child_frame_id     # 자식 좌표계 (예: base_scan)
transform
  translation      # 위치 (x, y, z), 단위 m
  rotation         # 회전 (x, y, z, w), 쿼터니언
```

회전이 오일러 각이 아니라 쿼터니언으로 저장되는 것을 볼 수 있다. 시간(`stamp`)이 함께 들어 있어서 Listener는 "특정 시점"의 좌표 관계를 계산할 수 있다.

### 6.6 TF 확인 명령어

```bash

# 두 좌표계 사이의 변환을 실시간으로 출력
ros2 run tf2_ros tf2_echo base_link base_scan

# 현재 TF 트리를 PDF로 저장
ros2 run tf2_tools view_frames
```

---

## 7. 실습: ROS2 장애물 회피 노드
 
`/scan`(LiDAR)과 `/odom`(오도메트리)을 구독하고 `/cmd_vel`(속도 명령)을 발행하는 장애물 회피 노드를 세 단계로 발전시켰다.
 
**LiDAR 구역 나누기 (공통)**
 
```python
left_vals = [d for d in scan.ranges[:31] if math.isfinite(d)]    # 0~30°: 정면 왼쪽
right_vals = [d for d in scan.ranges[-30:] if math.isfinite(d)]  # 330~359°: 정면 오른쪽
front_min = min(left_vals + right_vals)                          # 정면 ±30° 최소 거리
```
 
### 7.1 단순 회피 (`simple_oa.py`)
 
정면 0.25 m 안에 장애물이 없으면 전진 있으면 더 트인 쪽으로 회전한다.
 
```python
if front_min > self.front_threshold:
    ts.twist.linear.x = self.linear_speed      # 전진 0.2 m/s
else:
    ts.twist.angular.z = self.angular_speed if left_avg > right_avg else -self.angular_speed   # 회전 ±0.5 rad/s
```
 
매 순간의 값만 보고 판단하기 때문에 좌우 거리가 비슷하면 왼쪽·오른쪽을 번갈아 돌며 흔들릴 수 있다.
 
### 7.2 yaw 기반 회전 (`simple_yaw_oa.py`)
 
`/odom`의 쿼터니언을 yaw로 바꾸고 MOVE / TURN 상태를 나눠 장애물을 만나면 정확히 30°를 회전한 뒤 다시 전진한다.
 
```python
_, _, self.current_yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])     # 쿼터니언 → yaw
 
self.target_yaw = self.normalize_angle(self.current_yaw + turn_dir * math.pi / 6)   # 30° 목표
 
def normalize_angle(self, angle):
    return math.atan2(math.sin(angle), math.cos(angle))   # -π ~ π로 정규화
```
 
yaw는 -π ~ π 범위라서 각도를 더한 뒤 `atan2`로 정규화해야 목표와의 차이가 맞게 계산된다.
 
### 7.3 갇힘 탈출 (`simple_escape_oa.py`)
 
구석에서 회전만 반복하는 문제를 해결하기 위해 ESCAPE 상태를 추가했다. 연속 회전이 6회 이상인데 회전을 시작한 위치에서 0.3 m도 벗어나지 못했으면 갇힌 것으로 판단한다.
 
```python
if self.state == "ESCAPE":
    if self.now() < self.escape_until and rear_min > self.front_threshold:
        ts.twist.linear.x = -self.linear_speed / 2                         # 1초 후진 (뒤가 막히면 생략)
    else:
        angle = random.uniform(math.pi / 2, math.pi)                       # 무작위 90°~180°
        self.target_yaw = self.normalize_angle(self.current_yaw + random.choice([-1, 1]) * angle)
        self.state = "TURN"
```
 
오도메트리의 yaw뿐 아니라 위치(x, y)까지 사용해 실제로 빠져나왔는지를 판단했고 같은 구석에 다시 갇히지 않도록 탈출 방향을 무작위로 골랐다.
 
---
 
## 8. 느낀 점
 
- **센서마다 약점이 있다:** 엔코더는 미끄러지면 오차가 쌓이고 GNSS는 실내에서 쓸 수 없다. 그래서 센서 하나만 믿지 않고 여러 센서를 합쳐 쓰는 이유를 이해했다.
- **TF가 왜 항상 쓰이는지:** LiDAR, IMU, 바퀴가 각자 다른 위치에 달려 있어서 센서 값을 지도 위에 올리려면 좌표 변환이 반드시 필요하다고 느꼈다.
