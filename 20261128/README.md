# [20261128] Robotics AI 실습 보고서 - 고수준 제어, LiDAR 장애물 회피, TF

- **학과:** 컴퓨터공학부 (컴퓨터공학전공)
- **학번:** 202235357
- **이름:** 현경훈
- **제출일:** 2026-12-02

---

## 실습 목차 (Summary)

| 번호 | 실습 주제 | 사용 보드 / 환경 | 핵심 이론 및 기술 |
| :---: | :--- | :--- | :--- |
| **Ex 1** | TurtleBot3 시뮬레이션 실행과 RViz2 시각화 | Ubuntu 24.04 + ROS 2 Jazzy / Gazebo, RViz2 | `turtlebot3_gazebo`, `/scan`, `/robot_description`, Fixed Frame |
| **Ex 2** | LiDAR 기반 단순 장애물 회피 (`simple_oa`) | Ubuntu 24.04 + ROS 2 Jazzy / rclpy | `LaserScan`, `TwistStamped`, 전방 최소 거리 판단 |
| **Ex 3** | `/odom` yaw 기반 정밀 회전 회피 (`simple_yaw_oa`) | Ubuntu 24.04 + ROS 2 Jazzy / rclpy | `Odometry`, Quaternion → Euler, 상태 머신(MOVE / TURN) |
| **Ex 4** | 갇힘(Local minima) 탈출 (`simple_oa_and_escape`) | Ubuntu 24.04 + ROS 2 Jazzy / rclpy | 상태 머신(MOVE / TURN / ESCAPE), 회전 시간 제한, 후진 |
| **참고** | 고수준 제어, 센서 입력, Euler vs Quaternion, TF (이론 정리) | - | 인지·계획·제어, LiDAR 데이터 구조, TF 트리 |

---

## 1. [실습 1] TurtleBot3 시뮬레이션 실행과 RViz2 시각화

### 1.1 실습 수행 과정
- **실습 목표:** Gazebo에서 TurtleBot3를 실행하고, RViz2에 로봇 모델과 LiDAR 데이터(`/scan`)를 띄워 센서 입력이 어떤 모습인지 확인한다.
- **환경 / 회로 구성:**
  - Ubuntu 24.04 + ROS 2 Jazzy, Gazebo 시뮬레이터, RViz2
- **코드 구현 및 디버깅:**
  - **초기화 (Config):**
    - 시뮬레이션 실행 (`[]`에 스테이지 번호)
      ```bash
      ros2 launch turtlebot3_gazebo turtlebot3_dqn_stage[].launch.py
      ```
    - RViz2 설정
      ```bash
      rviz2
      ```

      | 항목 | 설정 |
      | :--- | :--- |
      | Global Options → Fixed Frame | `base_footprint` |
      | Add → RobotModel | Description Topic: `/robot_description` |
      | Add → LaserScan | Topic: `/scan` |

  - **디버깅 / 점검 사항:** 시뮬레이션을 비정상 종료하면 이전 프로세스가 남아 아래 문제가 생길 수 있다.

    | 문제 상황 | 원인 |
    | :--- | :--- |
    | 로봇 실종 | 이전 Gazebo 프로세스가 남아 있음 |
    | 로봇 복제 | 시뮬레이션이 중복 실행되어 로봇이 여러 개 생성됨 |
    | 로봇 임의 이동 / 임의 작동 | 남은 프로세스가 `/cmd_vel` 등을 계속 발행함 |

    - **해결 방법:** 남아 있는 시뮬레이터 프로세스를 모두 종료한 뒤 다시 실행한다.
      ```bash
      pkill -9 gz
      pkill -9 gz_sim
      pkill -9 ruby
      ```

### 1.2 적용된 이론 및 기술
- **Fixed Frame:** RViz2가 모든 데이터를 표시할 때 기준으로 삼는 좌표계이다. 기준이 되는 프레임이 TF 트리에 없으면 데이터가 표시되지 않는다.
- **RobotModel / LaserScan:** `/robot_description`으로 로봇의 모양을, `/scan`으로 LiDAR가 측정한 점들을 시각화한다.

### 1.3 구현 결과
- **결과 분석:** Gazebo의 로봇 위치에 RViz2의 RobotModel이 겹쳐 표시되고, 주변 벽과 장애물을 따라 LaserScan 점들이 나타난다.

---

## 2. [실습 2] LiDAR 기반 단순 장애물 회피 (`simple_oa`)

### 2.1 실습 수행 과정
- **실습 목표:** `/scan`으로 전방 장애물과의 거리를 판단해 직진하다가, 가까워지면 멈추고 더 트인 쪽으로 회전하는 노드를 만든다.
- **환경 / 회로 구성:**
  - Ubuntu 24.04 + ROS 2 Jazzy, 패키지 `3_lidar` (ament_python), 시뮬레이션은 실습 1과 같다.
  - 데이터 흐름

    ```text
    /scan (LaserScan) ──▶ simple_oa ──(/cmd_vel, TwistStamped)──▶ 로봇
    ```

- **코드 구현 및 디버깅:**
  - **초기화 (Config):**
    - `setup.py`의 `entry_points`에 실행 명령 3개를 등록한다.
      ```python
      'simple_oa = 3_lidar.simple_oa:main',
      'simple_yaw_oa = 3_lidar.simple_yaw_oa:main',
      'simple_oa_and_escape = 3_lidar.simple_oa_and_escape:main'
      ```
    - 파라미터: 전방 임계 거리 `front_threshold = 0.25` m, 직진 속도 `linear_speed = 0.2` m/s, 회전 속도 `angular_speed = 0.5` rad/s
  - **메인 로직:** `/scan` 콜백(`scan_callback`)에서 매번 아래 순서로 판단한다.
    1. `scan.ranges[:31]`(왼쪽 앞, 0°~30°)과 `scan.ranges[-30:]`(오른쪽 앞, -30°~-1°)에서 `math.isfinite()`로 유효한 값만 골라 각각 평균(`left_avg`, `right_avg`)을 구한다.
    2. 두 구간의 값을 합쳐 전방 ±30° 안의 **최소 거리** `front_min`을 구한다.
    3. 속도 명령을 정한다.

       | 조건 | 동작 |
       | :--- | :--- |
       | `front_min > 0.25` | 직진 (`linear.x = 0.2`, `angular.z = 0.0`) |
       | `front_min <= 0.25` | 정지 후 회전: `left_avg > right_avg`이면 왼쪽(+), 아니면 오른쪽(−)으로 `±0.5` rad/s |

    4. `TwistStamped` 메시지를 `/cmd_vel`에 발행한다.
  - **디버깅 / 점검 사항:**
    - 이 환경의 `/cmd_vel`은 `Twist`가 아니라 **`TwistStamped`** 타입이라 속도를 `ts.twist.linear.x`, `ts.twist.angular.z`에 넣는다.
    - `ranges`에 `inf`나 `NaN`이 섞여 있으면 평균과 최소값이 틀어지므로 `isfinite()`로 걸러야 한다. 유효한 값이 없으면 평균은 0으로 처리한다.
    - 회전 방향을 "더 먼 쪽"으로 정하므로 양쪽이 모두 가까운 좁은 곳에서는 방향이 계속 바뀔 수 있다. (실습 4에서 보완)

### 2.2 적용된 이론 및 기술
- **LaserScan 메시지:** `ranges[i]`는 시작각(`angle_min`)부터 `angle_increment`씩 증가하는 각도에서 측정한 거리이다. 인덱스 0이 로봇의 정면이고 반시계 방향으로 증가하므로, 앞부분이 왼쪽, 뒷부분(음수 인덱스)이 오른쪽이다.
- **반응형(Reactive) 장애물 회피:** 지도나 경로 계획 없이 현재 센서값만으로 행동을 정하는 가장 단순한 방식이다. 구현이 쉽지만 지금 상태만 보므로 같은 자리에서 맴돌거나 갇히는 경우가 생긴다.

### 2.3 구현 결과
- **결과 분석:** 실행은 `ros2 run 3_lidar simple_oa`이다. 로봇이 직진하다가 벽 앞 25 cm 안으로 들어오면 멈춰서 더 트인 쪽으로 돈 뒤 다시 직진한다.

---

## 3. [실습 3] `/odom` yaw 기반 정밀 회전 회피 (`simple_yaw_oa`)

### 3.1 실습 수행 과정
- **실습 목표:** 실습 2는 회전 중에도 매 콜백마다 전방 거리만 보고 방향을 정해 회전량이 일정하지 않다. `/odom`으로 현재 yaw를 읽어 **목표 각도(30°)만큼 정확히** 돌도록 개선한다.
- **환경 / 회로 구성:**
  - 실습 2와 같은 환경에 `/odom`(`nav_msgs/Odometry`) 구독을 추가한다. `Quaternion`을 `Euler Angle`로 바꾸기 위해 `tf_transformations`를 사용한다.
  - 데이터 흐름

    ```text
    /scan ──┐
            ├─▶ simple_yaw_oa ──(/cmd_vel)──▶ 로봇
    /odom ──┘
    ```

- **코드 구현 및 디버깅:**
  - **초기화 (Config):** 상태 `state = "MOVE"`, 회전량 `rotation_angle = π/6`(30°), 각도 허용 오차 `yaw_tolerance = 0.05` rad
  - **메인 로직:**
    - `odom_callback`: `msg.pose.pose.orientation`(x, y, z, w)을 `euler_from_quaternion()`으로 변환해 yaw를 `current_yaw`에 저장한다.
    - `scan_callback`은 상태 머신으로 동작한다.

      | 상태 | 동작 | 다음 상태 |
      | :---: | :--- | :--- |
      | `MOVE` | `front_min > 0.25`이면 직진. 아니면 회전 방향(`turn_dir`)을 정하고 `target_yaw = current_yaw + turn_dir × 30°`로 설정한 뒤 회전 시작 | 장애물이면 `TURN` |
      | `TURN` | `target_yaw - current_yaw`(정규화)가 허용 오차보다 크면 오차의 부호 방향으로 제자리 회전 | 오차가 허용 범위 안이면 `MOVE` |

    - **각도 정규화:** `normalize_angle(angle) = atan2(sin(angle), cos(angle))`로 각도를 −π ~ π로 맞춘다. 정규화하지 않으면 π 근처(예: 179° → −179°)에서 각도 차가 358°로 계산되어 반대 방향으로 크게 도는 문제가 생긴다.
  - **디버깅 / 점검 사항:**
    - 목표 각도 도달 판정에 허용 오차(`yaw_tolerance`)를 두지 않으면 값이 정확히 일치하지 않아 계속 진동한다.

### 3.2 적용된 이론 및 기술
- **Euler vs Quaternion** (자세한 설명은 5.3):
  - `/odom`의 자세는 Quaternion이고, 2D 주행에는 yaw 하나면 충분해서 Euler로 변환해 쓴다.
- **상태 머신(State Machine):** 로봇의 행동을 상태(MOVE, TURN)와 전이 조건으로 나누어 표현한다. 같은 센서값이라도 현재 상태에 따라 다르게 반응할 수 있어, 회전 중 `front_min`이 변해도 목표 각도까지는 회전을 이어 간다.
- **오차 기반 회전 제어:** 목표 각도와 현재 각도의 차이(오차)의 부호로 회전 방향을 정하고, 오차가 허용 범위 안이면 종료하는 단순한 on-off 제어이다.

### 3.3 구현 결과
- **결과 분석:** 실행은 `ros2 run 3_lidar simple_yaw_oa`이다. 장애물을 만나면 정확히 약 30°만 회전한 뒤 직진한다. 회전량이 일정해 실습 2보다 움직임이 안정적이다.

---

## 4. [실습 4] 갇힘(Local minima) 탈출 (`simple_oa_and_escape`)

### 4.1 실습 수행 과정
- **실습 목표:** 30°씩 회전해도 앞이 계속 막혀 있는 구석 같은 곳(**Local minima**)에서 빠져나오는 ESCAPE 상태를 추가한다.
- **환경 / 회로 구성:** 실습 3과 같다.
- **코드 구현 및 디버깅:**
  - **초기화 (Config):** 실습 3의 파라미터에 아래를 추가한다.

    | 파라미터 | 값 | 의미 |
    | :--- | :--- | :--- |
    | `turn_duration_threshold` | 5 (초) | 회전 지속 한계 시간 |
    | `escape_front_threshold` | 0.5 (m) | 탈출 시 후진을 멈추는 전방 거리 |
    | `escape_rotation_angle` | π/3 (60°) | 탈출 후 회전량 |

  - **메인 로직:** 상태가 `MOVE`, `TURN`, `ESCAPE` 3개이다.

    | 상태 | 동작 | 다음 상태 |
    | :---: | :--- | :--- |
    | `MOVE` | 직진, 장애물이면 목표 yaw(+30°)를 정하고 `turn_start_time`을 기록 | `TURN` |
    | `TURN` | 목표 yaw까지 회전. **회전 시작 후 5초가 지나도 못 돌면** 갇힌 것으로 판단 | 도달하면 `MOVE`, 5초 초과면 `ESCAPE` |
    | `ESCAPE` | 후진(`linear.x = -0.2`). `front_min > 0.5`가 되면 더 트인 쪽으로 **60°** 목표 yaw를 설정하고 시간을 다시 기록 | `TURN` |

    ```text
    MOVE ──(장애물)──▶ TURN ──(목표 yaw 도달)──▶ MOVE
                        │
                  (5초 초과, 갇힘)
                        ▼
                      ESCAPE ──(전방 0.5 m 확보)──▶ TURN (60°)
    ```

  - **디버깅 / 점검 사항:**
    - 회전 시간 측정은 `time.time()`을 사용한다. 시뮬레이션 시간(`use_sim_time`)과 어긋날 수 있으므로 시뮬레이션 속도가 느리면 임계 시간을 조정해야 한다.
    - 후진 중에는 뒤쪽 센서값을 보지 않으므로 뒤에 장애물이 있으면 부딪힐 수 있다.
    - 탈출 후 회전도 5초를 넘기면 다시 ESCAPE로 가므로, 완전히 막힌 곳에서는 후진과 회전을 반복한다.

### 4.2 적용된 이론 및 기술
- **Local minima:** 반응형 회피는 지금 보이는 곳만으로 판단하므로, 막다른 곳에서 목표(여기서는 "앞으로 가기")를 달성하지 못하고 같은 행동을 반복하는 상태에 빠질 수 있다. 이를 감지하는 조건(시간 초과)과 벗어나는 행동(후진 후 더 큰 각도로 회전)을 상태로 정의해 해결한다.
- **상태 머신으로 행동 확장:** 기존 로직을 건드리지 않고 상태 하나를 추가하는 것으로 새 행동을 넣을 수 있다.
- **`/odom` 활용:** `/odom`은 로봇이 시작한 곳을 기준으로 누적된 이동량과 자세를 알려 준다. 다만 바퀴 회전량(Encoder)으로 계산하는 값이라 미끄러짐 등으로 오차가 누적된다.

### 4.3 구현 결과
- **결과 분석:** 실행은 `ros2 run 3_lidar simple_oa_and_escape`이다. 구석에 들어가 5초 안에 회전하지 못하면 후진해서 전방 0.5 m를 확보한 뒤, 60° 회전해 다시 직진한다.

---

## 5. [참고 이론] 고수준 제어, 센서, 좌표계, TF

### 5.1 고수준 제어: 인지 - 계획 - 제어

| 단계 | 하는 일 |
| :---: | :--- |
| **인지 (Perception)** | 센서 데이터를 수집·분석하고, 지금 내가 어디에 있는지 파악한다 |
| **계획 (Planning)** | 목표와 경로를 정하고, 실시간으로 갱신하며 최적의 경로를 찾는다 |
| **제어 (Control)** | 동작을 제어하고, 위치와 자세를 실시간으로 보정한다 |

### 5.2 Sensor Inputs

| 센서 | 설명 |
| :---: | :--- |
| 카메라 | 영상 정보 |
| IMU | 가속도, 각속도로 자세 측정 |
| GNSS | 위성 기반 위치 측정 |
| Encoder | 바퀴의 회전량을 측정해 주행 거리와 속도를 계산 |
| LiDAR | 레이저로 주변까지의 거리 측정 |

- **LiDAR**
  - **최고 X, 최선 O:** 가장 좋은 센서를 찾기보다 주어진 조건에서 문제를 효율적으로 해결하는 센서를 고른다.
  - **매핑(Mapping):** LiDAR로 얻은 거리 데이터를 쌓아 주변 지도를 만든다.
  - **빛의 단점:** 굴절과 통과(투명한 물체)에 약해 유리 등은 제대로 측정하지 못할 수 있다.

  | 구분 | 2D LiDAR | 3D LiDAR |
  | :---: | :--- | :--- |
  | 스캔 방식 | 수평선 레이저 스캔 | 여러 채널 |
  | 출력 | (x, y) 좌표 | 3차원 좌표, Point Cloud, voxel |

  - **LaserScan 데이터 구조**

    | 항목 | 설명 |
    | :--- | :--- |
    | 최소 / 최대 각도 | `angle_min`, `angle_max` (rad) |
    | 최소 / 최대 거리 | `range_min`, `range_max` (m) |
    | 측정 개수 | `ranges`의 길이 |
    | 해상도 | 측정 간 각도 간격 (`angle_increment`) |
    | 시간 | 회전 주기, 샘플링 주기 (`scan_time`, `time_increment`) |
    | 측정값 | 거리 (`ranges`), 강도 (`intensities`) |

### 5.3 Euler vs Quaternion

| 구분 | Euler | Quaternion |
| :---: | :--- | :--- |
| 표현 | (roll, pitch, yaw) | (x, y, z, w) |
| 장점 | 직관적 | 짐벌락이 없고 연속적으로 회전 표현 |
| 단점 | **짐벌락**: 축이 합쳐져 자유도를 잃음 | 직관적이지 않음 |

- **짐벌락 문제:** Euler는 축이 부모 - 자식 관계로 연결되어 한 축을 돌리면 다음 축이 따라 움직이고, 특정 각도에서 두 축이 겹쳐 회전 자유도가 사라진다.
  - Global(고정) 축 기준으로 하면 해결될 것 같지만, 회전 순서에 따라 결과가 달라진다.
- **Quaternion:** $w + xi + yj + zk$ 형태이며 w는 회전량, (x, y, z)는 회전축에 해당한다. 단위 사원수 조건을 만족한다.

  $$w^2 + x^2 + y^2 + z^2 = 1$$

  - 예: (x, y, z, w) = (0, 0, 0, 1) → 회전 없음 (θ = 0)

### 5.4 TF (Transform)
- **TF:** 좌표 변환(transform)을 관리하는 시스템이다. 센서, 바퀴, 관절 등 로봇 각 부분의 위치 관계를 부모 - 자식 트리로 관리한다.
  - **Parent Frame:** 기준 좌표계
  - **Child Frame:** 부모를 기준으로 한 위치와 회전
  - ROS 2 메시지에서 `frame_id` = Parent Frame, `child_frame_id` = Child Frame
- **TF 트리 예시**

  ```text
  map ─▶ odom ─▶ base_footprint ─▶ base_link ─▶ wheel, imu, LiDAR, ...
  ```

  | 프레임 | 의미 |
  | :--- | :--- |
  | `map` | 지도(전역) 기준 |
  | `odom` | 누적 이동량 (원점: 로봇의 시작점) |
  | `base_footprint` | 로봇을 바닥에 투영한 위치 |
  | `base_link` | 로봇 본체. 이 아래에 바퀴, IMU, LiDAR 등이 연결됨 |

- **Static TF vs Dynamic TF**

  | 구분 | Static TF | Dynamic TF |
  | :---: | :--- | :--- |
  | 대상 | 고정된 부품 간 관계 | 시간에 따라 변하는 위치 |
  | 발행 | 최소한 실행 시 한 번 | 고주파수로 끊임없이 발행 |

- **Broadcaster vs Listener**

  | 구분 | 역할 |
  | :---: | :--- |
  | Broadcaster | 각 링크 간 상대적 위치를 실시간으로 발행 |
  | Listener | 네트워크를 통해 TF 데이터를 수신 |

- **데이터 구조:** `translation`(x, y, z) + `rotation`(Quaternion x, y, z, w)
- 실제 TF 노드 구현 코드는 `20261129/4_transform`에 있다.

---

## 6. 필수 의존성 및 환경 설정 (Dependencies & Environment)

- **시뮬레이터 / 개발 환경:**
  - Ubuntu 24.04, ROS 2 Jazzy, Python 3, colcon
  - Gazebo, RViz2, TurtleBot3 패키지(`turtlebot3_gazebo`)
  - workspace: `~/robot_navigation/colcon_ws`
- **필수 라이브러리 및 패키지:**
  - Python 패키지(`3_lidar`): `rclpy`, `sensor_msgs`, `geometry_msgs`, `nav_msgs`, `tf_transformations`
  - 표준 라이브러리: `math`, `time`

---

## 7. 제출 파일 구성 및 실행 방법 (File Structure & How to Run)

### 7.1 파일 구성
```text
20261128/
├── README.md
└── 3_lidar/
    ├── package.xml
    ├── setup.py
    ├── setup.cfg
    └── 3_lidar/
        ├── simple_oa.py              # Ex 2: 단순 장애물 회피
        ├── simple_yaw_oa.py          # Ex 3: yaw 기반 회전 회피
        └── simple_oa_and_escape.py   # Ex 4: 갇힘 탈출
```

### 7.2 실행 방법
1. 패키지를 workspace의 `src/`에 두고 빌드한다.
   ```bash
   cd ~/robot_navigation/colcon_ws
   colcon build --packages-select 3_lidar
   source install/setup.bash
   ```
2. 터미널 1에서 시뮬레이션을 실행한다.
   ```bash
   ros2 launch turtlebot3_gazebo turtlebot3_dqn_stage[].launch.py
   ```
3. 터미널 2에서 원하는 노드를 실행한다.
   ```bash
   ros2 run 3_lidar simple_oa
   ros2 run 3_lidar simple_yaw_oa
   ros2 run 3_lidar simple_oa_and_escape
   ```
4. (선택) RViz2에서 `/scan`과 로봇 모델을 확인한다.
   ```bash
   rviz2
   ```

---

## 8. 기타 참고 사항 (Notes & References)

- **주의 사항:**
  - 새 터미널을 열 때마다 `source install/setup.bash`가 필요하다.
  - 시뮬레이션이 이상하면(로봇 실종·복제 등) `pkill -9 gz`, `pkill -9 gz_sim`, `pkill -9 ruby`로 프로세스를 정리한 뒤 다시 실행한다.
  - 장애물 회피 노드는 한 번에 하나만 실행한다. 여러 개를 동시에 실행하면 `/cmd_vel`을 서로 덮어써 로봇이 임의로 움직인다.
  - `/cmd_vel`은 `Twist`가 아니라 `TwistStamped` 타입이다.
