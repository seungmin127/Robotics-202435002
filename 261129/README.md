# Robotics-202435002

Robotics AI 기술 문서 — 6일차

---

## 1. 개요

6일차에는 로봇이 지도를 만들면서 동시에 자기 위치를 추정하는 SLAM과 만든 지도 위에서 위치를 추정하는 Localization 방법(오도메트리·스캔 매칭·칼만 필터·파티클 필터·AMCL)을 배웠다. 실습으로는 5일차에 배운 TF의 Broadcaster와 Listener를 직접 작성하고 LiDAR 점을 odom 좌표계로 변환해 RViz에 찍어 보았다.

| 항목 | 내용 |
| --- | --- |
| 작성자 | 신승민 (202435002) |
| 기간 | 6일차 |
| 개발 환경 | Ubuntu + ROS2 + RViz |

| 실습 | 파일 | 관련 이론 |
| --- | --- | --- |
| 정적 / 동적 TF 발행 | `tf_static.py` · `tf_dynamic.py` | TF Broadcaster |
| TF로 좌표 변환 | `tf_listener.py` | TF Listener |
| LiDAR 점 변환 및 시각화 | `lidar_point_listener.py` · `lidar_mapper.py` | LaserScan · TF · Mapping |

---

## 2. SLAM (Simultaneous Localization and Mapping)

### 2.1 SLAM이란

SLAM은 **위치 추정(Localization)과 지도 작성(Mapping)을 동시에** 하는 기술이다. 지도를 만들려면 내 위치를 알아야 하고 위치를 알려면 지도가 있어야 하는 서로 얽힌 문제를 함께 푼다.

| 구분 | 내용 |
| --- | --- |
| 입력 | 카메라 이미지 · 바퀴 엔코더 · LiDAR 스캔(`LaserScan`) · IMU 자세 · GNSS |
| 출력 | 지도 (2D 격자 지도 · Point Cloud · Mesh · 위상(Topology) 지도) + 로봇 자세 (위치 (x, y)와 쿼터니언 방향 (x, y, z, w)) |

5일차의 TF 트리에서 `map → odom` 변환을 만들어 내는 것이 바로 SLAM(또는 Localization)이다.

### 2.2 Online SLAM과 Offline SLAM

| 구분 | Online SLAM | Offline SLAM |
| --- | --- | --- |
| 데이터 | 센서 데이터를 실시간으로 처리 | 저장해 둔 로그 파일(rosbag 등)을 읽어 처리 |
| 실행 속도 | 현실 시간에 맞춰 실행 | CPU 성능에 맞춰 실행 |
| 방식 | 로봇을 직접 주행하며 SLAM | 데이터를 먼저 수집한 뒤 고품질 지도 생성 |

### 2.3 Async SLAM과 Sync SLAM

| 구분 | Async (비동기) | Sync (동기) |
| --- | --- | --- |
| 처리 방식 | 스캔이 들어오면 바로 처리 (처리 중에 온 스캔은 건너뛸 수 있음) | 스캔을 버퍼에 쌓아두고 최적화 단계가 실행될 때나 일정량이 쌓였을 때 처리 |
| 장점 | 이동 중 매핑이 자연스럽고 실시간 SLAM에 적합 | 스캔을 빠짐없이 반영해 더 정리된 지도 |
| 단점 | 노이즈가 많은 환경에서 지도 안정성이 떨어질 수 있음 | 실시간 반응성이 떨어짐 |

ROS2의 `slam_toolbox` 패키지도 `online_async`와 `online_sync` 모드를 따로 제공한다.

---

## 3. Localization (위치 추정)

Localization은 **이미 만든 지도 위에서 로봇이 자기 위치(pose)와 방향(orientation)을 추정**하는 문제이다. 방법은 크게 측정값만으로 계산하는 방법과 확률을 이용하는 베이지안 추정으로 나눌 수 있다.

### 3.1 측정값 기반 추정

#### 3.1.1 IMU와 바퀴 엔코더 (오도메트리)

차동 구동 로봇(양쪽 바퀴 속도 차이로 방향을 바꾸는 로봇)은 오른쪽·왼쪽 바퀴가 이동한 거리 d_r과 d_l로 움직임을 계산할 수 있다.

```latex
\Delta s = \frac{d_r + d_l}{2}, \qquad \Delta\theta = \frac{d_r - d_l}{L} \quad (L: \text{바퀴 사이 거리})
```

```latex
x \leftarrow x + \Delta s\cos\left(\theta + \tfrac{\Delta\theta}{2}\right), \quad y \leftarrow y + \Delta s\sin\left(\theta + \tfrac{\Delta\theta}{2}\right), \quad \theta \leftarrow \theta + \Delta\theta
```

두 바퀴가 같은 거리를 가면 직진(Δθ = 0)하고 오른쪽이 더 많이 가면 왼쪽으로 돈다. 5일차에서 배운 것처럼 바퀴가 미끄러지면 오차가 계속 누적된다.

#### 3.1.2 LiDAR 스캔 매칭

| 비교 대상 | 이름 | 결과 |
| --- | --- | --- |
| 현재 스캔 ↔ 과거 스캔 | LiDAR Odometry | 그 사이에 로봇이 얼마나 움직였는지 |
| 현재 스캔 ↔ 지도 | Localization | 지도 위의 로봇 위치 |

**ICP (Iterative Closest Point)**: 두 Point Cloud의 위치를 맞추는(정합) 대표적인 알고리즘이다.

1. 한쪽 점마다 다른 쪽에서 가장 가까운 점(Closest Point)을 찾아 짝을 짓는다.
2. 짝지은 점들의 거리가 최소가 되도록 회전(Rotation)과 이동(Translation)을 계산한다.
3. 계산한 만큼 점들을 옮기고 1~2를 반복한다.
4. 오차가 충분히 작아지거나 더 이상 줄지 않으면(수렴) 종료한다.

긴 복도나 대칭 구조처럼 여러 위치에서 비슷하게 보이는 환경에서는 잘못된 위치로 맞춰질 수 있다는 약점이 있다.

### 3.2 베이지안 추정

베이지안 추정은 **과거 정보로 현재를 예측하고 새 측정값으로 그 예측을 고치는** 방식이다.

#### 3.2.1 칼만 필터 (Kalman Filter)

```
이전 상태(Previous State) + 현재 측정값(Current Measurement) → 현재 상태(Current State)
```

- **Prediction 단계:** 이전 상태와 이동 명령(오도메트리)으로 현재 위치를 예측한다.
- **Update 단계:** 센서 측정값으로 예측을 보정한다. 예측과 측정 중 더 믿을 만한 쪽에 가중치를 더 준다.
- **장점:** 노이즈에 강하고 계산이 빨라 위치 추정과 물체 추적(Tracking)에 많이 쓰인다.
- **한계:** 시스템이 선형이고 노이즈가 가우시안이라는 가정이 필요하고 초기 위치를 알아야 한다. 또 위치를 하나의 가우시안(한 개의 위치 가설)으로만 표현하기 때문에 대칭 구조처럼 후보 위치가 여러 곳일 때는 대응하기 어렵다.

#### 3.2.2 확률론적 추정: 몬테카를로 방법

확률 모델로 pose를 추론하면서 비슷하게 생긴 여러 위치의 가능성을 모두 열어두는 방법이다.

**몬테카를로 추정법:** 랜덤 샘플을 많이 뽑아 확률을 근사한다. 샘플이 많을수록 실제 값에 수렴하지만 샘플 수가 유한하므로 오차는 항상 존재한다.

**파티클 필터 (Particle Filter)**

1. **초기화:** 로봇이 있을 수 있는 위치에 파티클(위치 후보)을 흩뿌린다.
2. **예측:** 로봇이 움직인 만큼 모든 파티클을 이동시키고 오도메트리 오차를 반영해 노이즈를 더한다.
3. **업데이트:** 각 파티클 위치에서 예상되는 LiDAR 값과 실제 측정값을 비교해 가중치를 주고 가중치의 합이 1이 되도록 정규화한다.
4. **리샘플링:** 가중치에 비례해 N개를 다시 뽑는다(중복 가능). 가능성이 낮은 파티클은 사라지고 가능성이 높은 파티클은 남는다.

최종 위치는 가장 가능성이 높은 위치 즉 MAP(Maximum A Posteriori: 사후 확률 최대) 추정으로 정한다.

| 문제점 | 해결책 |
| --- | --- |
| 리샘플링을 반복하면 좋은 파티클만 계속 복제되어 다양성이 떨어짐 | 샘플 수 늘리기 |
| 여러 가설을 유지해야 하는데 한 가설만 남아 로컬 미니마에 갇힘 | Jittering: 복제한 파티클에 노이즈를 더해 퍼뜨림 |
| | Systematic Resampling: 누적 분포(CDF)를 일정한 간격으로 나눠 선택해 무작위성을 줄임 |
| | Adaptive Resampling: ESS가 낮을 때만 리샘플링 |

**ESS (Effective Sample Size: 유효 샘플 수)** 는 지금 파티클들이 실제로 몇 개 정도의 쓸모 있는 샘플 역할을 하고 있는지를 나타낸다. 가중치가 몇 개 파티클에 몰리면 ESS가 작아지고 고르게 퍼져 있으면 커진다. ESS가 충분히 클 때는 리샘플링을 하지 않아 파티클이 과도하게 제거되는 것을 막는다.

```latex
ESS = \frac{1}{\sum_i w_i^2} \quad (w_i: \text{정규화된 가중치})
```

### 3.3 AMCL (Adaptive Monte Carlo Localization)

파티클 필터의 문제를 보완해 최종적으로 사용하는 방법이 AMCL이다.

| 적응하는 것 | 방식 |
| --- | --- |
| 파티클 수 | 위치가 확실하면 다운샘플링(적은 파티클로 충분)하고 불확실하면 기존 파티클에 더해 지도 전체에 새 파티클 추가 생성 |
| 리샘플링 주기 | 고정 주기가 아니라 ESS 기반 Adaptive Resampling |

로봇을 들어서 다른 곳에 옮겨 놓는 경우처럼 위치를 완전히 잃었을 때도 지도 전체에 파티클을 다시 뿌려 위치를 다시 찾을 수 있다.

| 방법 | 위치 가설 | 장점 | 한계 |
| --- | --- | --- | --- |
| 오도메트리 | 1개 | 단순하고 빠름 | 오차 누적 |
| ICP 스캔 매칭 | 1개 | 정밀한 정합 | 대칭 구조와 초기값에 민감 |
| 칼만 필터 | 1개 (가우시안) | 노이즈에 강하고 빠름 | 선형·가우시안 가정 및 초기값 필요 |
| 파티클 필터 / AMCL | 여러 개 | 여러 후보 위치 유지 및 위치를 잃어도 복구 가능 | 파티클이 많을수록 계산량 증가 |

---

## 4. 실습: TF Broadcaster / Listener와 LiDAR 점 변환

5일차에 배운 TF를 직접 발행하고 받아서 좌표를 변환해 보았다. 

```
hello_odom
 └─ hello_base_link        (동적: 원을 그리며 이동)
     ├─ hello_laser        (정적: x 0.2, y 0.3, z 1.0)
     └─ hello_imu          (정적: z -1.0)
```

### 4.1 정적 / 동적 TF 발행 (`tf_static.py` · `tf_dynamic.py`)

**정적 TF:** 몸체에 고정된 센서 위치는 `StaticTransformBroadcaster`로 한 번만 보낸다.

```python
tf1 = TransformStamped()
tf1.header.frame_id = 'hello_base_link'      # 부모
tf1.child_frame_id = 'hello_laser'           # 자식
tf1.transform.translation.x = 0.2
tf1.transform.translation.y = 0.3
tf1.transform.translation.z = 1.0
tf1.transform.rotation.w = 1.0               # 회전 없음 (0, 0, 0, 1)
self.broadcaster.sendTransform(tf1)
```

**동적 TF:** 움직이는 로봇 위치는 `TransformBroadcaster`로 0.1초마다 계속 보낸다.

```python
tf.header.frame_id = 'hello_odom'
tf.child_frame_id = 'hello_base_link'
tf.transform.translation.x = math.cos(self.angle)   # 반지름 1 m 원 위를 이동
tf.transform.translation.y = math.sin(self.angle)
self.angle += 0.05
```

회전 값을 비워두지 않고 `w = 1.0`을 넣은 것은 5일차에 배운 쿼터니언 조건(제곱의 합 = 1) 때문이다. 모두 0이면 올바른 회전이 아니다.

### 4.2 TF로 좌표 변환 (`tf_listener.py`)

`Buffer`에 TF를 모아두고 `hello_base_link`의 원점을 `hello_laser` 기준 좌표로 바꿔 보았다.

```python
self.tf_buffer = tf2_ros.Buffer()
self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

point.header.frame_id = 'hello_base_link'
point.header.stamp = rclpy.time.Time()          # 0 = 가장 최근 TF 사용
transformed = self.tf_buffer.transform(point, 'hello_laser')
```

LiDAR가 몸체 기준 (0.2, 0.3, 1.0)에 달려 있으므로 LiDAR 기준으로 본 몸체 원점은 반대 방향인 (-0.2, -0.3, -1.0)이 된다. TF가 아직 들어오지 않았을 때를 대비해 `try / except`로 감쌌다.

### 4.3 LiDAR 점 변환 및 시각화 (`lidar_point_listener.py` · `lidar_mapper.py`)

`/scan`의 거리값을 (x, y) 점으로 바꾼 뒤 `hello_odom` 기준으로 변환했다.

```python
angle = msg.angle_min + i * msg.angle_increment     # LaserScan 필드로 각도 계산
point.header.frame_id = msg.header.frame_id         # LiDAR 좌표계 기준 점
point.point.x = r * math.cos(angle)                 # 극좌표 → 직교좌표
point.point.y = r * math.sin(angle)
transformed = self.tf_buffer.transform(point, 'hello_odom')
```

`lidar_mapper.py`는 변환한 점을 최근 2000개까지 모아 `MarkerArray`로 `/lidar_points`에 발행해 RViz에 빨간 점으로 표시한다.

```python
self.points.append(transformed.point)
self.points = self.points[-2000:]                   # 최근 2000개만 유지
marker.header.frame_id = "hello_odom"
marker.type = Marker.SPHERE
```

로봇이 움직여도 점들을 odom 기준으로 저장하기 때문에 스캔이 쌓이면서 주변 모양이 그려진다. 지도 작성(Mapping)의 가장 기본적인 원리를 직접 구현해 본 것이다.

---

## 5. 느낀 점

- **SLAM이 필요한 이유:** `lidar_mapper.py`는 odom 좌표만 믿고 점을 쌓기 때문에 오도메트리에 오차가 생기면 같은 벽이 여러 겹으로 그려질 것이다. 위치가 정확해야 지도가 정확하고 지도가 정확해야 위치를 잡을 수 있다는 SLAM의 문제를 실습 코드로 이해할 수 있었다.
- **TF의 편리함:** LiDAR가 몸체에서 얼마나 떨어져 있는지와 로봇이 어디로 움직였는지를 직접 계산하지 않고 `tf_buffer.transform()` 한 줄로 변환할 수 있었다. 센서가 늘어나도 TF만 정확히 발행하면 된다는 점이 좋았다.
- **한 개의 가설과 여러 개의 가설:** 칼만 필터는 위치를 하나로만 표현해서 대칭 구조에서 헷갈리지만 파티클 필터는 여러 후보를 동시에 유지할 수 있다. 이전 단순한 규칙으로 움직이던 로봇과 달리 위치 추정에서는 "확실하지 않음"을 그대로 표현하는 것이 중요하다는 것을 느꼈다.
- **AMCL의 방식:** 위치가 확실할 때는 파티클을 줄이고 불확실할 때는 늘리는 방식이 계산량과 정확도를 모두 챙기는 방법이라는 점이 인상 깊었다.
