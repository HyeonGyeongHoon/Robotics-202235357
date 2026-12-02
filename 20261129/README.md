# [20261129] Robotics AI 실습 보고서 - TF 실습, SLAM과 위치 추정 이론

- **학과:** 컴퓨터공학부 (컴퓨터공학전공)
- **학번:** 202235357
- **이름:** 현경훈
- **제출일:** 2026-12-02

---

## 실습 목차 (Summary)

| 번호 | 실습 주제 | 사용 보드 / 환경 | 핵심 이론 및 기술 |
| :---: | :--- | :--- | :--- |
| **Ex 1** | Static TF Broadcaster (`tf_static`) | Ubuntu 24.04 + ROS 2 Jazzy / rclpy, tf2_ros | `StaticTransformBroadcaster`, 고정 부품 간 관계 |
| **Ex 2** | Dynamic TF Broadcaster와 Listener (`tf_dynamic`, `tf_listener`) | Ubuntu 24.04 + ROS 2 Jazzy / rclpy, tf2_ros | `TransformBroadcaster`, `Buffer`, `TransformListener` |
| **Ex 3** | LaserScan 점의 좌표 변환 (`laser_listener`) | Ubuntu 24.04 + ROS 2 Jazzy / rclpy, tf2_geometry_msgs | 극좌표 → 직교좌표, `PointStamped` 변환 |
| **Ex 4** | TurtleBot3 TF 트리 확인 (`view_frames`) | Ubuntu 24.04 + ROS 2 Jazzy / Gazebo, tf2_tools | TF 트리, Parent / Child Frame |
| **Ex 5** | LiDAR 점을 RViz2에 표시 (`lidar_mapper`) | Ubuntu 24.04 + ROS 2 Jazzy / rclpy, RViz2 | `MarkerArray`, 점 누적 |
| **참고** | SLAM, Localization, 위치 추정 방법 (이론 정리) | - | Wheel Encoder, Scan Matching, Kalman, Particle Filter, AMCL |

---

## 1. [실습 1] Static TF Broadcaster (`tf_static`)

### 1.1 실습 수행 과정
- **실습 목표:** 로봇 중심(`hello_base_link`)에 대한 LiDAR와 IMU의 고정된 위치를 Static TF로 발행한다.
- **환경 / 회로 구성:**
  - Ubuntu 24.04 + ROS 2 Jazzy, 패키지 `4_transform` (ament_python)
  - 시뮬레이션 TF와 겹치지 않도록 실습용 프레임 이름에 `hello_` 접두사를 붙였다.
- **코드 구현 및 디버깅:**
  - **초기화 (Config):** `setup.py`의 `entry_points`에 실행 명령 5개를 등록한다.
    ```python
    'tf_dynamic = 4_transform.tf_dynamic:main',
    'tf_listener = 4_transform.tf_listener:main',
    'tf_static = 4_transform.tf_static:main',
    'laser_listener = 4_transform.laser_listener:main',
    'lidar_mapper = 4_transform.lidar_mapper:main',
    ```
  - **메인 로직:** `StaticTransformBroadcaster`로 `TransformStamped` 2개를 한 번 발행한다. (타이머 없이 생성 시 한 번만)

    | Parent Frame (`frame_id`) | Child Frame (`child_frame_id`) | translation (x, y, z) | rotation (x, y, z, w) |
    | :---: | :---: | :---: | :---: |
    | `hello_base_link` | `hello_laser` | (0.2, 0.3, 1.0) | (0, 0, 0, 1) |
    | `hello_base_link` | `hello_imu` | (0.0, 0.0, −1.0) | (0, 0, 0, 1) |

    - `rotation`이 (0, 0, 0, 1)이므로 회전 없이 위치만 이동한 관계이다.
  - **디버깅 / 점검 사항:**
    - 변환의 방향에 주의한다. `frame_id`가 부모, `child_frame_id`가 자식이며, translation은 **부모 기준 자식의 위치**이다.

### 1.2 적용된 이론 및 기술
- **Static TF:** 변하지 않는 관계이므로 한 번만 발행해도 되며, 이후 새로 실행한 노드도 값을 받을 수 있다.
- **TransformStamped 구조:** `header`(시간, `frame_id`), `child_frame_id`, `transform`(`translation` x, y, z + `rotation` Quaternion x, y, z, w)으로 구성된다.

### 1.3 구현 결과
- **결과 분석:** `ros2 run 4_transform tf_static`을 실행한 뒤 RViz2에서 확인한다.
  - Fixed Frame을 `hello_base_link`로 설정하고 Add → TF를 추가한다.
  - `hello_base_link`를 기준으로 `hello_laser`가 (0.2, 0.3, 1.0), `hello_imu`가 (0.0, 0.0, −1.0) 위치에 표시된다.

---

## 2. [실습 2] Dynamic TF Broadcaster와 Listener (`tf_dynamic`, `tf_listener`)

### 2.1 실습 수행 과정
- **실습 목표:** 시간에 따라 변하는 TF를 발행하고(`tf_dynamic`), 다른 노드에서 TF를 받아 한 프레임의 점을 다른 프레임 기준으로 변환한다(`tf_listener`).
- **환경 / 회로 구성:**
  - 실습 1의 Static TF와 함께 실행한다.
  - 프레임 구성

    ```text
    hello_odom ─(dynamic)─▶ hello_base_link ─(static)─▶ hello_laser
                                            ─(static)─▶ hello_imu
    ```

- **코드 구현 및 디버깅:**
  - **메인 로직:**
    - **`tf_dynamic`:** 0.1초 타이머마다 `hello_odom → hello_base_link`를 발행한다. translation은 반지름 1인 원 위의 점이고, `angle`은 발행할 때마다 0.05 rad씩 증가한다.

      $$x = \cos(\text{angle}),\qquad y = \sin(\text{angle}),\qquad z = 0$$

      - 각속도는 $0.05 / 0.1 = 0.5$ rad/s이므로 한 바퀴에 약 12.6초가 걸린다.
      - rotation은 (0, 0, 0, 1)로 고정이라 로봇은 방향을 바꾸지 않고 원을 따라 **위치만** 이동한다.
    - **`tf_listener`:** `tf2_ros.Buffer()`와 `TransformListener`를 만들고, 0.5초마다 `hello_base_link` 기준의 점 (0, 0, 0)을 `hello_laser` 기준으로 변환해 출력한다.
      ```python
      transformed = self.tf_buffer.transform(point, 'hello_laser')
      ```
  - **디버깅 / 점검 사항:**
    - 브로드캐스터(`tf_static` 등)가 실행되지 않았거나 아직 값이 도착하지 않았으면 `TF not ready: ...` 경고가 나온다. 예외를 `try / except`로 받아 경고만 출력하도록 되어 있다.
    - `point.header.stamp = rclpy.time.Time()`(시간 0)은 "버퍼에 있는 가장 최근 변환을 사용"한다는 뜻이다.
    - Buffer는 수신한 TF를 일정 시간 동안 저장하는 메모리 공간(메모장)이다. Listener가 생성될 때 Buffer를 채우기 시작하므로 시작 직후에는 변환을 못 찾을 수 있다.

### 2.2 적용된 이론 및 기술
- **Broadcaster vs Listener:** Broadcaster는 프레임 간 상대 위치를 발행하고, Listener는 이를 받아 Buffer에 저장한다.
- **좌표 변환의 방향:** `hello_laser`는 `hello_base_link` 기준으로 (0.2, 0.3, 1.0)에 있다. 따라서 `hello_base_link`의 원점은 `hello_laser` 기준으로 반대 방향이다. (회전이 없으므로 부호만 반대)

  $$\text{point}_{laser} = \text{point}_{base} - (0.2,\ 0.3,\ 1.0)$$

### 2.3 구현 결과
- **결과 분석:** `tf_static`과 `tf_listener`를 함께 실행한 기대 결과는 아래와 같다.

  | 실행 | 변환할 점 (`hello_base_link` 기준) | 기대 결과 (`hello_laser` 기준) |
  | :--- | :---: | :---: |
  | `ros2 run 4_transform tf_listener` | (0, 0, 0) | `TF point: x=-0.20, y=-0.30, z=-1.00` |

  - `tf_dynamic`을 실행하면 RViz2에서 `hello_base_link` 프레임이 `hello_odom` 주변의 원을 따라 움직이는 것을 볼 수 있다.

---

## 3. [실습 3] LaserScan 점의 좌표 변환 (`laser_listener`)

### 3.1 실습 수행 과정
- **실습 목표:** 강사님이 발행(publish)하는 레이저(LiDAR) 값을 `/scan` 토픽으로 받아(subscribe), 레이저가 측정한 각 점의 좌표값을 구한다. 구한 점은 TF를 이용해 다른 프레임 기준으로도 변환한다.
- **환경 / 회로 구성:**
  - 강사님이 `/scan` 토픽으로 LaserScan 값을 발행하고, 실습에서 작성한 `laser_listener`가 이를 구독한다.
  - 프레임 변환을 위해 실습 1의 `tf_static`, 실습 2의 `tf_dynamic`이 실행 중이어야 한다.
  - 데이터 흐름

    ```text
    /scan (LaserScan, 강사님 발행) ──▶ laser_listener ──▶ 레이저 점의 좌표값 (x, y) 로그 출력
    ```
- **코드 구현 및 디버깅:**
  - **메인 로직:** `scan_callback`에서 점 개수를 구하고 `lookup_tf()`를 호출한다.
    1. 점 개수: `dot_cnt = int((angle_max - angle_min) / angle_increment)`
    2. 극좌표 → 직교좌표 (LiDAR 기준)

       $$x_i = r_i \cos(i \cdot \Delta\theta),\qquad y_i = r_i \sin(i \cdot \Delta\theta),\qquad z_i = 0$$

       - $r_i$: 극좌표의 **반지름**이자, i번째 방향에서 **LiDAR가 인식한 물체까지의 거리** (`ranges[i]`, 단위 m)
       - $i$: 측정 순번, $\Delta\theta$: 측정 간 각도 간격 (`angle_increment`, rad), 따라서 $i \cdot \Delta\theta$는 i번째 측정의 방향각
       - $(x_i, y_i)$: LiDAR 기준 직교좌표 (m)
    3. `PointStamped`에 `frame_id = 'hello_laser'`로 담아 `tf_buffer.transform(point, <목표 프레임>)`으로 변환하고 결과를 로그로 출력한다.
    - 목표 프레임은 `hello_laser`, `hello_base_link`, `hello_odom` 중에서 코드의 주석을 바꿔 선택한다.
  - **디버깅 / 점검 사항:**
    - 목표 프레임이 `hello_laser`(기본값)이면 출발 프레임과 같아서 **결과가 입력과 같다.** 실제 변환을 보려면 `hello_base_link`나 `hello_odom`으로 바꿔야 한다.
    - `i * angle_increment`는 `angle_min`을 더하지 않으므로, 시작각이 0이 아닌 LiDAR에서는 각도가 어긋난다. TurtleBot3의 `angle_min`은 0이라 맞게 계산된다. 일반적인 식은 $\theta_i = \text{angle\_min} + i \cdot \Delta\theta$이다.
    - 측정 불가 값(`inf`)이 섞이면 `x`, `y`도 `inf`가 된다. 실습 장애물 회피 때처럼 `math.isfinite()`로 거르는 처리를 추가할 수 있다.
    - 점마다 로그를 출력하므로 한 번의 스캔마다 점 개수만큼 로그가 쏟아진다.

### 3.2 적용된 이론 및 기술
- **극좌표 → 직교좌표:** LiDAR는 (각도, 거리)를 측정하므로 $(x, y) = (r\cos\theta,\ r\sin\theta)$로 바꾸어야 다른 좌표계로 변환할 수 있다.
- **센서 데이터의 프레임 변환:** 센서값은 센서 기준 좌표이므로, 지도(`map`)나 `odom` 기준으로 쓰려면 TF 트리를 따라 변환해야 한다. 이것이 센서 위치와 로봇 위치를 TF로 관리하는 이유이다.

### 3.3 구현 결과
- **결과 분석:** 목표 프레임을 `hello_laser`로 두면 입력과 같은 좌표가, `hello_base_link`로 바꾸면 LiDAR 위치 (0.2, 0.3, 1.0)만큼 이동한 좌표가 출력되는지 확인한다.

---

## 4. [실습 4] TurtleBot3 TF 트리 확인 (`view_frames`)

### 4.1 실습 수행 과정
- **실습 목표:** 시뮬레이션 중인 TurtleBot3의 TF 트리를 직접 확인해 프레임 간 부모 - 자식 관계를 이해한다.
- **환경 / 회로 구성:**
  - Ubuntu 24.04 + ROS 2 Jazzy, TurtleBot3 Gazebo 시뮬레이션이 실행 중인 상태
- **코드 구현 및 디버깅:**
  - **초기화 (Config):** 현재 TF 트리를 PDF와 Graphviz(`.gv`) 파일로 저장한다.
    ```bash
    ros2 run tf2_tools view_frames
    ```
    - 결과 파일: `frames_2026-11-29_16.58.31.pdf`, `frames_2026-11-29_16.58.31.gv`
  - **메인 로직:** 저장된 트리의 구조는 아래와 같다.

    ```text
    map ─▶ odom ─▶ base_footprint ─▶ base_link ─┬▶ caster_back_link
                                                ├▶ imu_link
                                                ├▶ base_scan   (LiDAR)
                                                ├▶ wheel_left_link
                                                └▶ wheel_right_link
    ```

    | 연결 | 발행 주기 (view_frames 기준) | 종류 |
    | :--- | :---: | :--- |
    | `odom → base_footprint` | 약 50 Hz | Dynamic (주행에 따라 계속 변함) |
    | `map → odom` | 약 5 Hz | Dynamic |
    | `base_link → wheel_left_link`, `wheel_right_link` | 약 20 Hz | Dynamic (바퀴 회전) |
    | `base_footprint → base_link`, `caster_back_link`, `imu_link`, `base_scan` | (평균 속도 10000, 버퍼 0) | Static (고정 부품) |

  - **디버깅 / 점검 사항:** 시뮬레이션이 실행 중이 아니면 트리가 비어 있다.

### 4.2 적용된 이론 및 기술
- **TF 트리:** 모든 프레임은 부모를 하나만 가지는 트리를 이룬다. 두 프레임이 직접 이어져 있지 않아도 트리를 따라 올라가고 내려가며 변환을 구할 수 있다. (예: `base_scan`의 점을 `odom` 기준으로 변환)
- **Static vs Dynamic:** 센서나 캐스터처럼 고정된 부품은 Static, 바퀴나 로봇의 주행 위치처럼 변하는 값은 Dynamic으로 발행한다.

### 4.3 구현 결과
[실습 4 결과](/20261129/frames_2026-11-29_16.58.31.pdf)
- **결과 분석:** `map → odom → base_footprint → base_link` 아래에 센서와 바퀴 프레임이 연결된 트리를 확인했다.

---

## 5. [실습 5] LiDAR 점을 RViz2에 표시 (`lidar_mapper`)

### 5.1 실습 수행 과정
- **실습 목표:** 스캔한 점을 계속 쌓아 RViz2에 점으로 표시해 간단한 지도 형태를 만든다.
- **환경 / 회로 구성:** 실습 3과 같은 환경에 RViz2를 추가한다.
  - 데이터 흐름

    ```text
    /scan ──▶ lidar_mapper ──(/lidar_points, MarkerArray)──▶ RViz2
    ```

- **코드 구현 및 디버깅:**
  - **메인 로직:**
    - `scan_callback`에서 실습 3과 같은 식으로 각 거리값을 (x, y) 점으로 만들어 `self.points`에 누적한다.
    - `publish_markers`에서 **최근 2000개** 점을 `Marker.SPHERE`(지름 0.05 m, 빨간색)로 만들어 `MarkerArray`로 `/lidar_points`에 발행한다. 마커의 `frame_id`는 `odom`이다.
  - **RViz2 설정:** Fixed Frame을 `odom`으로 하고 Add → MarkerArray → Topic `/lidar_points`를 추가한다.
  - **디버깅 / 점검 사항 (개선점):**
    - 변환 목표가 `hello_laser`(같은 프레임)라서 누적되는 점은 **LiDAR 기준 좌표 그대로**이다. 이 점들을 `odom` 프레임으로 발행하므로 로봇이 움직여도 점이 세계 좌표에 고정되지 않고 로봇과 함께 움직인 것처럼 겹쳐 쌓인다. 진짜 지도처럼 보이려면 점을 `odom`(또는 `map`) 기준으로 변환한 뒤 저장해야 한다.
    - `self.points`는 계속 늘어나므로 오래 실행하면 메모리가 커진다. 표시는 최근 2000개만 하지만 저장은 전부 한다.
    - 매 콜백마다 마커를 새로 만들어 발행하므로 점이 많으면 부하가 커진다.

### 5.2 적용된 이론 및 기술
- **Marker / MarkerArray:** RViz2에 임의의 도형(구, 화살표, 선 등)을 그리는 메시지이다. `ns`와 `id`가 같으면 같은 마커로 취급해 덮어쓴다.
- **Mapping의 기본 아이디어:** 센서값을 로봇의 위치(자세)로 변환해 한 좌표계에 계속 쌓으면 지도가 된다. 정확한 지도를 만들려면 로봇의 위치 추정이 정확해야 하며, 이 문제가 아래 SLAM이다. (6장)

### 5.3 구현 결과
- **결과 분석:** 실행은 `ros2 run 4_transform lidar_mapper`이다. 로봇 주변의 벽 모양을 따라 빨간 점들이 표시된다.

---

## 6. [참고 이론] SLAM과 위치 추정

### 6.1 SLAM (Simultaneous Localization and Mapping)
- 로봇이 **자신의 위치를 추정(Localization)하면서 동시에 지도를 작성(Mapping)** 하는 문제이다.
- **입출력**

  | 구분 | 내용 |
  | :---: | :--- |
  | 입력 | 카메라, LiDAR, IMU, 바퀴 Encoder, GNSS |
  | 출력 | Map (2D map, Point Cloud, Mesh, Topology), 로봇의 자세 (위치 + Quaternion) |

- **Online SLAM vs Offline SLAM**

  | 구분 | Online SLAM | Offline SLAM |
  | :---: | :--- | :--- |
  | 처리 방식 | 실시간 처리 | 저장된 로그 파일을 처리 |
  | 실행 속도 | 현실 시간에 맞춰 실행 | CPU 성능에 맞춰 실행 (고성능) |
  | 특징 | 로봇을 직접 주행하며 사용 | 시간 제약이 없어 더 정밀한 계산 가능 |

- **Async SLAM vs Sync SLAM**

  | 구분 | Async SLAM | Sync SLAM |
  | :---: | :--- | :--- |
  | 동작 | scan이 들어오면 바로 처리 | scan이 들어오면 buffer에 쌓다가 처리 |
  | 특징 | 처리가 밀리면 일부 scan을 건너뛸 수 있음 | 모든 scan을 순서대로 처리 |

### 6.2 Localization (위치 추정)
- 로봇이 **지도 위에서 자신의 위치 (x, y)를 추정**하는 문제이다.
- **Kidnapped Robot Problem:** 로봇이 알지 못하는 사이에 다른 장소로 옮겨졌을 때, 자신의 위치를 다시 찾아야 하는 문제이다. (이번 수업에서는 고려하지 않음)
- **지도와 위치는 서로 필요하다 (닭과 달걀 문제)**
  - 지도를 만들려면 로봇의 위치 정보가 필요하다.
  - 위치를 추정하려면 지도가 필요하다.
  - 그래서 위치 추정과 지도 작성을 동시에 풀어야 한다. (SLAM)

### 6.3 측정값만으로 하는 추정 (Measurement-only Estimation)
- 사용하는 센서: **IMU**, **Wheel Encoder**, **LiDAR**

#### 6.3.1 Wheel Encoder (차동 구동 로봇)
- 바퀴 이동 거리, 로봇 이동 거리, 로봇 회전 각도를 구한다. (여기서는 **차동 구동 로봇의 Wheel Encoder만** 고려)
- **PPR (Pulses Per Revolution):** 바퀴 1회전당 펄스 수. 센서가 센 펄스 수를 PPR로 나누면 바퀴가 돈 양을 알 수 있다. (시뮬레이션에서는 바퀴의 회전각 $\phi$를 바로 받는다.)
- 오른쪽 바퀴 이동 거리를 $d_r$, 왼쪽을 $d_l$, 바퀴 사이 거리를 $L$이라 하면 아래와 같다.

  $$\Delta s = \frac{d_r + d_l}{2},\qquad \Delta\theta = \frac{d_r - d_l}{L}$$

  - $\Delta s$: 로봇 중심의 이동 거리, $\Delta\theta$: 로봇의 회전 각도
- 로봇이 원호를 따라 움직였다고 보면 회전 반경 $R_c$와 이동 후 위치(이동 전 로봇 좌표계 기준)는 아래와 같다.

  $$R_c = \frac{\Delta s}{\Delta\theta},\qquad x = R_c \sin\Delta\theta,\qquad y = R_c\,(1 - \cos\Delta\theta)$$

  - $\Delta\theta \to 0$(직진)이면 $R_c$가 무한대가 되므로 $x = \Delta s,\ y = 0$으로 처리한다.
- 바퀴 미끄러짐 등으로 오차가 쌓이므로 다른 센서와 함께 쓴다.

#### 6.3.2 LiDAR: Scan Matching

| 방식 | 설명 |
| :--- | :--- |
| **Scan to Scan** | 이전 scan과 현재 scan을 비교해 로봇의 이동량을 구함 |
| **Scan to Map** | 현재 scan을 이미 만들어진 지도와 비교해 위치를 구함 |

- **ICP (Iterative Closest Point):** 두 Point Cloud가 가장 잘 겹치도록 **Rotation과 Translation을 반복 계산**해 위치를 맞추는 방법이다.
  - **대칭적인 공간(예: 긴 복도, 똑같은 방)에서 취약**하다. 어디로 맞추어도 비슷하게 겹치기 때문이다.

### 6.4 베이지안 추정: Kalman Filter
- **이전 상태(previous state) + 현재 측정값(current measurement) = 현재 상태(current state)**
- **단점**
  - 초기값이 없으면 불안정하다.
  - 선형 / 가우시안 상태 추정 문제에 한정된다.
  - 한 개의 위치(하나의 가설)만 예측한다. (같은 모양의 장소가 여러 곳이면 대응이 어렵다.)

### 6.5 확률적 방법 (Stochastic)
- 확률 모델(분포)을 사용해 자세(pose)를 추론한다.
- 비슷하거나 대칭적인 구조에서도 여러 위치 후보를 동시에 유지할 수 있어 강하다.

### 6.6 Monte Carlo 추정과 Particle Filter
- **Monte Carlo 추정:** 샘플을 많이 뽑아 확률을 근사한다. 샘플 수가 많아야 정확하고, 오차는 샘플 수 $n$에 대해 $1/\sqrt{n}$으로 줄어든다.
- **Particle Filter:** 로봇이 있을 수 있는 위치 후보를 **파티클(샘플)** $n$개로 표현한다. 처음에는 각 파티클의 가중치(로봇이 그곳에 있을 확률)를 $1/n$으로 같게 둔다.

| 단계 | 설명 |
| :---: | :--- |
| **Initialize** | 지도 전체(또는 대략적인 위치 주변)에 파티클을 뿌린다 |
| **Prediction** | odometry를 사용해 모든 파티클을 이동시킨다 (이동 오차를 반영해 **노이즈 부여**) |
| **Update** | 센서 측정값과 파티클 위치에서 예상되는 값을 비교해 **가중치를 부여하고 정규화**한다 |
| **Resampling** | 가중치에 비례해 파티클 $n$개를 다시 뽑는다 (중복 가능). 가능성 낮은 후보를 버리고 후보를 좁혀 간다 |

- **Resampling의 문제점:** 같은 파티클이 반복 선택되어 **다양성이 줄어든다.**
- **해결책**

  | 방법 | 설명 |
  | :--- | :--- |
  | 샘플 수 증가 | 파티클을 더 많이 사용 |
  | 지터링 (Jittering) | 복제한 파티클에 노이즈를 더해 흩뜨림 |
  | Systematic Resampling | 가중치의 누적분포(CDF)를 구간으로 나눠 고르게 선택 |
  | Adaptive Resampling | **ESS(Effective Sample Size)가 낮을 때만** Resampling해 파티클이 과도하게 제거되는 것을 막음 |

- **최종 위치 추정:** **MAP (Maximum a Posteriori)**, 즉 사후확률이 가장 큰 값을 선택한다.

### 6.7 AMCL (Adaptive Monte Carlo Localization)
- Particle Filter 기반 위치 추정을 개선한 방식으로, 최종적으로 사용한다.

| 특징 | 설명 |
| :--- | :--- |
| **고정되지 않은 파티클 수** | 위치가 확실하면 파티클 수를 줄이고(downsampling), 불확실하면 기존 샘플링에 더해 지도 전체에 새 파티클을 추가로 생성 |
| **고정되지 않은 Resampling 주기** | Adaptive Resampling 방식으로 필요할 때만 Resampling |

- 위치가 불확실할 때 지도 전체에 파티클을 새로 뿌리므로 **Kidnapped Robot Problem에도 대응**할 수 있다.

---

## 7. 필수 의존성 및 환경 설정 (Dependencies & Environment)

- **시뮬레이터 / 개발 환경:**
  - Ubuntu 24.04, ROS 2 Jazzy, Python 3, colcon
  - Gazebo, RViz2, TurtleBot3 패키지(`turtlebot3_gazebo`), `tf2_tools`
  - workspace: `~/robot_navigation/colcon_ws`
- **필수 라이브러리 및 패키지:**
  - Python 패키지(`4_transform`): `rclpy`, `tf2_ros`, `tf2_geometry_msgs`, `geometry_msgs`, `sensor_msgs`, `visualization_msgs`
  - 표준 라이브러리: `math`

---

## 8. 제출 파일 구성 및 실행 방법 (File Structure & How to Run)

### 8.1 파일 구성
```text
20261129/
├── README.md
├── frames_2026-11-29_16.58.31.pdf    # view_frames 결과 (TF 트리)
├── frames_2026-11-29_16.58.31.gv     # view_frames 결과 (Graphviz 소스)
└── 4_transform/
    ├── package.xml
    ├── setup.py
    ├── setup.cfg
    └── 4_transform/
        ├── tf_static.py        # Ex 1: Static TF Broadcaster
        ├── tf_dynamic.py       # Ex 2: Dynamic TF Broadcaster
        ├── tf_listener.py      # Ex 2: TF Listener (점 변환)
        ├── laser_listener.py   # Ex 3: LaserScan 점 좌표 변환
        └── lidar_mapper.py     # Ex 5: LiDAR 점 마커 표시
```

### 8.2 실행 방법
1. 패키지를 workspace의 `src/`에 두고 빌드한다.
   ```bash
   cd ~/robot_navigation/colcon_ws
   colcon build --packages-select 4_transform
   source install/setup.bash
   ```
2. **Ex 1, 2 (TF 발행과 수신):** 터미널마다 하나씩 실행한다.
   ```bash
   ros2 run 4_transform tf_static
   ros2 run 4_transform tf_dynamic
   ros2 run 4_transform tf_listener
   ```
3. **Ex 3, 5 (LaserScan):** 시뮬레이션과 위의 TF 노드를 실행한 상태에서
   ```bash
   ros2 run 4_transform laser_listener
   ros2 run 4_transform lidar_mapper     # RViz2에서 /lidar_points 확인
   ```
4. **Ex 4 (TF 트리 확인):** 시뮬레이션을 실행한 뒤
   ```bash
   ros2 run tf2_tools view_frames
   ```

---

## 9. 기타 참고 사항 (Notes & References)

- **주의 사항:**
  - 새 터미널을 열 때마다 `source install/setup.bash`가 필요하다.
  - `TF not ready` 경고가 나오면 필요한 TF를 발행하는 노드(`tf_static`, `tf_dynamic`)가 실행 중인지 확인한다.
  - 실습용 프레임(`hello_*`)과 TurtleBot3 시뮬레이션 프레임(`odom`, `base_link` 등)은 이름이 다른 별개의 트리이다. 서로 연결되어 있지 않으므로 한쪽 프레임의 점을 다른 쪽 프레임으로 변환할 수 없다.
  - 시뮬레이션이 이상하면(로봇 실종·복제 등) `pkill -9 gz`, `pkill -9 gz_sim`, `pkill -9 ruby`로 프로세스를 정리한 뒤 다시 실행한다.
