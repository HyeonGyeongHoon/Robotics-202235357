# [20261205] Robotics AI 실습 보고서 - SLAM Mapping, Sensor Fusion(EKF), Custom Config

- **학과:** 컴퓨터공학부 (컴퓨터공학전공)
- **학번:** 202235357
- **이름:** 현경훈
- **제출일:** 2026-12-09

---

## 실습 목차 (Summary)

| 번호 | 실습 주제 | 사용 보드 / 환경 | 핵심 이론 및 기술 |
| :---: | :--- | :--- | :--- |
| **Ex 1** | SLAM Toolbox로 TurtleBot3 지도 작성 (`5_slam`) | Ubuntu 24.04 + ROS 2 Jazzy / Gazebo, slam_toolbox, RViz2 | Online Async SLAM, Occupancy Grid Map, 자동 주행 |
| **Ex 2** | 커스텀 Gazebo 월드 실행 (`6_gazebo`) | Ubuntu 24.04 + ROS 2 Jazzy / Gazebo (gz sim), ros_gz_sim | `.world` 파일, `IncludeLaunchDescription`으로 구성한 launch |
| **Ex 3** | EKF 기반 Sensor Fusion 설정 (`7_sensor_fusion`) | Ubuntu 24.04 + ROS 2 Jazzy / robot_localization | Extended Kalman Filter, odom + IMU 융합 |
| **Ex 4** | 커스텀 설정 패키지로 모델, SLAM 파라미터 관리 (`8_custom_config`) | Ubuntu 24.04 + ROS 2 Jazzy / slam_toolbox, ros_gz_bridge | Custom Config, 파라미터 파일, 모델(SDF), 브리지 설정 |
| **참고** | SLAM Mapping, SLAM Cycle, Frontend / Backend, Factor Graph, Sensor Fusion, EKF (이론 정리) | - | Occupancy Grid, Bayesian Filter, Loop Closure |

---

## 1. [실습 1] SLAM Toolbox로 TurtleBot3 지도 작성 (`5_slam`)

### 1.1 실습 수행 과정
- **실습 목표:** TurtleBot3를 Gazebo 월드에서 자동으로 주행시키면서 SLAM Toolbox로 지도(Occupancy Grid Map)를 작성하고 RViz2로 확인한다.
- **환경 / 회로 구성:**
  - Ubuntu 24.04 + ROS 2 Jazzy, 패키지 `5_slam` (ament_python)
  - 실행 구성 요소

    | 구성 요소 | 내용 |
    | :--- | :--- |
    | 로봇 모델 | `TURTLEBOT3_MODEL=burger` 환경 변수 설정 |
    | 시뮬레이션 | `turtlebot3_gazebo`의 `turtlebot3_world.launch.py` |
    | SLAM | `slam_toolbox`의 `online_async_launch.py` |
    | 시각화 | `rviz2 -d ~/.rviz2/test_map.rviz` (저장해 둔 RViz2 설정 파일 사용) |
    | 주행 | 새 터미널 창에서 `ros2 run 3_lidar simple_oa_and_escape` (20261128의 장애물 회피 + 탈출 노드) |

  - 데이터 흐름

    ```text
    Gazebo ──(/scan, /odom, /tf)──▶ slam_toolbox ──(/map, map→odom TF)──▶ RViz2
       ▲
       └──────(/cmd_vel)──── simple_oa_and_escape  (/scan, /odom 구독)
    ```

- **코드 구현 및 디버깅:**
  - **초기화 (Config):**
    - `setup.py`의 `data_files`에 launch 파일을 등록하고, `entry_points`에 `random_motion` 명령을 등록한다.
      ```python
      ('share/' + package_name + '/launch', ['launch/my_slam.launch.py'])
      ```
    - 파일 위치: `5_slam/launch/my_slam.launch.py`
  - **메인 로직 (`my_slam.launch.py`):**
    - `generate_launch_description()`에서 위 5개 구성 요소(`set_model`, `gazebo`, `slam_toolbox`, `rviz`, `navigate`)를 만들어 `LaunchDescription`에 담는다.
    - Gazebo와 SLAM Toolbox는 이미 만들어진 launch 파일을 `IncludeLaunchDescription`으로 가져와 쓴다. (`FindPackageShare`로 패키지 위치를 찾는다.)
    - RViz2와 주행 노드는 `ExecuteProcess`로 실행한다. 주행 노드는 `source ...setup.bash; ros2 run ...; exec bash` 형태로 별도 `gnome-terminal` 창에서 실행해 노드 로그를 따로 본다.
  - **`random_motion` 노드 (직접 주행용):**
    - 0.2초 타이머마다 `/cmd_vel`(`TwistStamped`)에 선속도 `0.3` m/s, 각속도 `random.uniform(-2.5, 1.8)` rad/s를 발행한다.
    > 장애물 판단 없이 무작위로 돌며 움직이므로 벽에 부딪힐 수 있다. launch에서는 사용하지 않고 `simple_oa_and_escape`를 쓴다.
  - **지도 저장:** 지도가 충분히 만들어지면 `nav2_map_server`의 `map_saver_cli`로 저장한다. `-f` 뒤에는 저장할 경로와 지도 이름을 쓴다.
    ```bash
    ros2 run nav2_map_server map_saver_cli -f $HOME/<경로>/<지도 이름>
    ```
  - **디버깅 / 점검 사항:**
    - RViz2 설정 파일(`~/.rviz2/test_map.rviz`)이 없으면 기본 화면으로 열린다. RViz2를 설정한 뒤 저장해 두면 `rviz2 -d <경로>`로 같은 화면을 불러올 수 있다. (경로는 환경 설정의 `~/.rviz2/`)
    - 노드를 `ros2 run 3_lidar ...`로 실행하려면 `3_lidar` 패키지가 같은 workspace에 빌드되어 있어야 한다.
    - 시뮬레이션이 이상하면(로봇 실종·복제) `pkill -9 gz`, `pkill -9 gz_sim`, `pkill -9 ruby`로 정리한 뒤 다시 실행한다.

### 1.2 적용된 이론 및 기술
- **SLAM Toolbox (Online Async):** 실시간으로(Online) 들어오는 scan을 바로 처리하는(Async) 방식으로 지도를 만든다. 처리가 밀리면 일부 scan을 건너뛴다. (20261129 이론의 Online / Async SLAM)
- **SLAM이 하는 일:** scan matching으로 로봇의 위치를 추정하고, 그 위치에서 본 scan을 쌓아 Occupancy Grid Map을 갱신한다. 결과로 `/map`과 `map → odom` TF를 발행한다.
- **자동 주행과 지도 품질:** 지도는 로봇이 지나간 곳만 만들어지므로 장애물을 피하면서 넓게 돌아다니는 주행이 필요하다. 갇힘 탈출(ESCAPE)이 있는 `simple_oa_and_escape`가 그 역할을 한다.

### 1.3 구현 결과
- **결과 분석:** `ros2 launch 5_slam my_slam.launch.py`를 실행하면 Gazebo, RViz2, 주행 노드 창이 열린다. 로봇이 이동하면서 RViz2의 `/map`에 빈 공간(Free), 장애물(Occupied), 아직 보지 못한 곳(Unknown)이 구분된 지도가 점점 채워진다.

---

## 2. [실습 2] 커스텀 Gazebo 월드 실행 (`6_gazebo`)

### 2.1 실습 수행 과정
- **실습 목표:** 수업에서 제공받은 커스텀 월드 파일(`custom_world.world`)을 사용해 TurtleBot3가 이 월드에서 시작되도록 launch 파일을 구성한다.
- **환경 / 회로 구성:**
  - Ubuntu 24.04 + ROS 2 Jazzy, 패키지 `6_gazebo` (ament_python)
  - 월드 파일: 수업에서 제공받은 `6_gazebo/worlds/custom_world.world` (월드 이름 `dqn`)
- **코드 구현 및 디버깅:**
  - **초기화 (Config):** `setup.py`의 `data_files`에 launch 파일과 월드 파일을 등록한다. 등록하지 않으면 `colcon build` 후에도 설치 폴더에 복사되지 않아 launch가 파일을 찾지 못한다.
    ```python
    ('share/' + package_name + '/launch', ['launch/my_world.launch.py']),
    ('share/' + package_name + '/worlds', ['worlds/custom_world.world']),
    ```
  - **메인 로직 (`my_world.launch.py`):** TurtleBot3의 `turtlebot3_world.launch.py`와 같은 구조에서 월드 파일만 우리 월드로 바꾼 launch 파일이다.

    | 구성 요소 | 내용 |
    | :--- | :--- |
    | `gzserver_cmd` | `gz_sim.launch.py`로 시뮬레이션 서버 실행 (`-r -s -v2 <월드 파일>`) |
    | `gzclient_cmd` | 같은 launch로 GUI 실행 (`-g -v2`) |
    | `spawn_turtlebot_cmd` | `spawn_turtlebot3.launch.py`로 로봇 생성. 시작 위치 `x_pose=-2.0`, `y_pose=-0.5` |
    | `robot_state_publisher_cmd` | `robot_state_publisher.launch.py`로 로봇 모델(`/robot_description`)과 TF 발행, `use_sim_time=true` |
    | `set_env_vars_resources` | `GZ_SIM_RESOURCE_PATH`에 `turtlebot3_gazebo/models`를 추가해 `model://` 경로를 찾게 함 |

    - 월드 파일 경로는 `get_package_share_directory('6_gazebo')`로 찾아 `worlds/custom_world.world`를 사용한다.
  - **디버깅 / 점검 사항:**
    - `model://turtlebot3_dqn_world`는 `GZ_SIM_RESOURCE_PATH`에서 찾으므로 위 환경 변수 설정(`AppendEnvironmentVariable`)이 빠지면 월드가 비어 보인다.
    - 시작 위치(−2.0, −0.5) 근처에 장애물(`wall_obstacle3`: (−1.9, −0.1)) 등이 있으므로 겹치지 않는지 확인한다.

### 2.2 적용된 이론 및 기술
- **Gazebo World 파일(SDF):** 월드에 들어갈 물리 엔진, 센서 시스템, 모델(장애물), 조명을 정의하는 파일이다. 모델마다 `pose`(위치와 방향), 모양(`box`, `cylinder` 등)을 지정한다.
- **launch 파일의 재사용:** 이미 있는 launch 파일을 `IncludeLaunchDescription`으로 가져오고 `launch_arguments`로 인자(위치, 월드 등)만 바꾸면 전체를 새로 만들지 않아도 된다.
- **커스텀 월드의 목적:** 장애물 배치가 다른 환경에서 장애물 회피와 SLAM이 잘 동작하는지 시험할 수 있다. (대칭 구조나 좁은 통로 등)

### 2.3 구현 결과
- **결과 분석:** `ros2 launch 6_gazebo my_world.launch.py`를 실행하면 기본 DQN 월드에 상자, 벽, 원기둥이 추가된 환경에서 TurtleBot3가 (−2.0, −0.5)에 생성된다.

---

## 3. [실습 3] EKF 기반 Sensor Fusion 설정 (`7_sensor_fusion`)

### 3.1 실습 수행 과정
- **실습 목표:** `robot_localization`의 EKF 노드로 바퀴 엔코더(Encoder)의 `/odom`과 IMU(`/imu`)를 융합해 위치 추정을 개선하는 설정을 만든다.
- **환경 / 회로 구성:**
  - Ubuntu 24.04 + ROS 2 Jazzy, 패키지 `7_sensor_fusion`, `robot_localization` 패키지 사용
  - 수업에서는 센서 융합을 위해 `/opt/ros/jazzy/share/...`의 기본 파일을 수정하고, 실습이 끝나면 백업(`.backup`)으로 원상복구했다.

    | 순서 | 수정 대상 | 내용 |
    | :---: | :--- | :--- |
    | 1 | `turtlebot3_burger/model.sdf` | LiDAR 노이즈 `stddev` 수정 (`0.01`) |
    | 2 | `turtlebot3_burger/model.sdf` | IMU 센서에 `gz_frame_id`와 `gz-sim-imu-system` 플러그인 추가 |
    | 3 | `robot_localization/params/ekf.yaml` | 패키지의 `config/`로 복사해 EKF 파라미터 설정 |
    | 4 | `model.sdf`, `turtlebot3_burger_bridge.yaml` | Gazebo의 odom TF 발행 차단 (중복 방지) |
    | 5 | `slam_toolbox/config/mapper_params_online_async.yaml` | Scan Matching 보정 주기 조정 |
    | 6 | 위 파일 전체 | 백업 파일로 원상복구 (`sudo mv ...backup ...`) |
  - 데이터 흐름

    ```text
    /odom (바퀴 엔코더) ──┐
                          ├─▶ ekf_filter_node ──▶ 융합된 위치 (odom → base_footprint TF)
    /imu  (IMU)  ─────────┘
    ```

- **코드 구현 및 디버깅:**
  - **초기화 (Config):** `config/ekf.yaml`에 EKF 파라미터를 정의한다.

    | 항목 | 설정 | 의미 |
    | :--- | :--- | :--- |
    | `frequency` | 30.0 | 30 Hz로 상태를 갱신 |
    | `sensor_timeout` | 0.1 | 센서 데이터가 0.1초 동안 없으면 해당 센서를 건너뜀 |
    | `two_d_mode` | true | 평면 주행(Z, roll, pitch 무시) |
    | `map_frame` / `odom_frame` / `base_link_frame` / `world_frame` | `map` / `odom` / `base_footprint` / `odom` | 사용하는 좌표계 |
    | `publish_tf` | true | 융합 결과를 TF로 발행 |
    | `use_control` | false | `/cmd_vel` 제어 입력 피드백 사용 안 함 |

  - **입력 센서별 사용 값 (`odom0_config`, `imu0_config`):** 각 센서마다 15개 값을 `true / false`로 골라 쓴다. 순서는 아래와 같다.

    ```text
    [ x, y, z,   roll, pitch, yaw,   vx, vy, vz,   v_roll, v_pitch, v_yaw,   ax, ay, az ]
      위치       자세 각도           선속도          각속도                     선가속도
    ```

    | 센서 | 토픽 | 사용하는 값 | 사용하지 않는 값 |
    | :--- | :--- | :--- | :--- |
    | 바퀴 엔코더 (Encoder) | `/odom` | 위치 x, y / 선속도 vx, vy | z, 자세 각도, 각속도, 선가속도 |
    | IMU | `/imu` | Z축 각속도 (yaw 회전 속도) / X축 선가속도 | 위치, 자세 각도, 선속도 |

    - IMU는 위치를 측정할 수 없고 절대 각도 대신 **회전 속도**를 쓴다. 그래서 방향은 각속도를 시간에 따라 누적해 구한다.
    - `imu0_remove_gravitational_acceleration: true`로 가속도 값에서 중력 성분을 뺀다.
    - 각 센서의 `queue_size`는 10이다.
  - **메인 로직 (`sensor_fusion.launch.py`):** `5_slam`의 launch와 같은 구성(Gazebo, SLAM Toolbox, RViz2, 주행 노드)에 EKF 노드(`robot_localization`의 `ekf_node`, 이름 `ekf_filter_node`, 파라미터 `ekf.yaml`)를 정의한다.

### 3.2 적용된 이론 및 기술
- **Sensor Fusion:** 센서 데이터는 진실이 아니라 **관측값**이다. 센서마다 장단점이 달라 하나만 쓰면 한계가 있으므로 서로 보완해 쓴다.

  | 센서 | 역할 | 장점 | 단점 |
  | :---: | :--- | :--- | :--- |
  | LiDAR | 주변 구조 파악 | 정확한 거리 / 위치 누적 없음 | - |
  | 바퀴 엔코더 (Odom) | 이동 추적 | 부드러운 tracking | drift(오차 누적) 발생 |
  | IMU | 순간 변화 | 빠른 반응 | bias 존재 |

- **EKF (Extended Kalman Filter):** Kalman Filter를 비선형 시스템에 쓸 수 있게 확장한 것이다. 이전 상태와 새 측정값을 합쳐 현재 상태를 추정한다. 바퀴와 IMU를 합치면 odom의 부드러움에 IMU의 빠른 반응을 더해 순간적인 회전 변화를 더 잘 반영한다.
- **EKF와 AMCL의 역할:** EKF는 30~100 Hz로 실시간 미세 변화를 반영하고, AMCL은 1~5 Hz로 대규모 연산을 한다. 빠른 주기의 EKF가 부드러운 위치를 계속 주고, 느린 주기의 AMCL이 지도 기준으로 오차를 보정한다. (자세한 내용은 5.6)

### 3.3 구현 결과
- **결과 분석:** EKF를 실행하면 `ekf_filter_node`가 `/odom`과 `/imu`를 받아 융합한 위치를 발행한다. `ros2 node list`와 `ros2 topic list`로 노드 실행과 토픽 구독을 확인한다.

---

## 4. [실습 4] 커스텀 설정 패키지로 모델, SLAM 파라미터 관리 (`8_custom_config`)

### 4.1 실습 수행 과정
- **실습 목표:** SLAM 파라미터, 로봇 모델, 브리지 설정처럼 기본 패키지(`slam_toolbox`, `turtlebot3_gazebo`)에 들어 있는 설정을 **내 패키지로 복사해 와서** 직접 수정하고 관리한다.
- **환경 / 회로 구성:**
  - Ubuntu 24.04 + ROS 2 Jazzy, 패키지 `8_custom_config`
  - 패키지 구성

    | 폴더 | 파일 | 내용 |
    | :--- | :--- | :--- |
    | `config/` | `mapper_params_online_async.yaml` | SLAM Toolbox 파라미터 |
    | | `ekf.yaml` | EKF 파라미터 (실습 3과 같은 내용) |
    | | `turtlebot3_burger_bridge.yaml` | Gazebo ↔ ROS 토픽 브리지 설정 |
    | `models/turtlebot3_burger/` | `model.sdf`, `model-1_4.sdf`, `model.config` | TurtleBot3 Burger 모델 |
    | `launch/` | `custom_slam.launch.py` | 전체 실행 (Gazebo + SLAM + RViz2 + 주행) |
    | | `my_world_edit.launch.py` | 커스텀 월드 + 내 로봇 모델로 Gazebo 실행 |
    | | `spawn_my_burger.launch.py` | 내 모델(`model.sdf`)로 로봇 생성과 브리지 실행 |
    | | `online_async_custom.launch.py` | 내 파라미터 파일로 SLAM Toolbox 실행 |
    | | `sensor_fusion_slam.launch.py` | EKF를 포함한 SLAM 실행 |

- **코드 구현 및 디버깅:**
  - **초기화 (Config):** `setup.py`에서 `glob`으로 폴더 안의 파일을 한 번에 설치 폴더에 등록한다.
    ```python
    ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ('share/' + package_name + '/config', glob('config/*.yaml')),
    ('share/' + package_name + '/models/turtlebot3_burger', glob('models/turtlebot3_burger/*')),
    ```
  - **메인 로직:**
    - **`custom_slam.launch.py`:** 실습 1의 구성에서 Gazebo와 SLAM Toolbox만 내 패키지의 launch로 바꾼다.
      - Gazebo → `8_custom_config/launch/my_world_edit.launch.py`
      - SLAM Toolbox → `8_custom_config/launch/online_async_custom.launch.py`
      - RViz2, 주행 노드는 실습 1과 같다.
    - **`my_world_edit.launch.py`:** 실습 2의 `my_world.launch.py`와 같은 구조이며, 로봇 생성만 `spawn_my_burger.launch.py`로 바꾼다. 월드 파일은 `6_gazebo`의 `custom_world.world`를 그대로 사용한다.
    - **`spawn_my_burger.launch.py`:** 환경 변수 `TURTLEBOT3_MODEL`(burger)로 모델 폴더를 정하고 `8_custom_config/models/turtlebot3_burger/model.sdf`로 `ros_gz_sim`의 `create` 노드를 실행해 로봇을 생성한다(`-z 0.01`). 이어서 `ros_gz_bridge`의 `parameter_bridge`로 토픽 브리지를 실행한다.
    - **`online_async_custom.launch.py`:** SLAM Toolbox를 Lifecycle 노드(`async_slam_toolbox_node`)로 실행하고, `slam_params_file` 인자의 기본값을 내 패키지의 `config/mapper_params_online_async.yaml`로 지정한다. 시작하면 `configure` → `activate` 전환을 자동으로 수행한다(`autostart=true`).
  - **SLAM Toolbox 주요 파라미터 (`mapper_params_online_async.yaml`):**

    | 파라미터 | 값 | 의미 |
    | :--- | :--- | :--- |
    | `mode` | `mapping` | 지도 작성 모드 (`localization`으로 바꾸면 위치 추정) |
    | `odom_frame` / `map_frame` / `base_frame` | `odom` / `map` / `base_footprint` | 사용하는 좌표계 |
    | `scan_topic` | `/scan` | 입력 LiDAR 토픽 |
    | `resolution` | 0.05 | 지도 해상도 (cell 1개 = 0.05 m) |
    | `max_laser_range` | 20.0 | 지도에 사용할 LiDAR 최대 거리 (m) |
    | `map_update_interval` | 5.0 | 지도 갱신 주기 (초) |
    | `minimum_time_interval` | 0.1 | 새 scan을 처리하는 최소 시간 간격 (기본 0.5에서 변경) |
    | `minimum_travel_distance` / `minimum_travel_heading` | 0.05 / 0.05 | 이만큼 움직이거나 회전해야 새 scan을 처리 (기본 0.5에서 변경) |
    | `do_loop_closing` | true | Loop Closure 사용 |
    | `solver_plugin` | `CeresSolver` | 그래프 최적화(Backend) 솔버 |

  - **브리지 설정 (`turtlebot3_burger_bridge.yaml`):** Gazebo 토픽과 ROS 토픽을 서로 이어 주는 목록이다.

    | ROS 토픽 | 메시지 타입 | 방향 |
    | :--- | :--- | :---: |
    | `clock` | `rosgraph_msgs/msg/Clock` | Gazebo → ROS |
    | `joint_states` | `sensor_msgs/msg/JointState` | Gazebo → ROS |
    | `odom` | `nav_msgs/msg/Odometry` | Gazebo → ROS |
    | `tf` | `tf2_msgs/msg/TFMessage` | Gazebo → ROS |
    | `imu` | `sensor_msgs/msg/Imu` | Gazebo → ROS |
    | `scan` | `sensor_msgs/msg/LaserScan` | Gazebo → ROS |
    | `cmd_vel` | `geometry_msgs/msg/TwistStamped` | ROS → Gazebo |

    - `cmd_vel`의 타입을 `TwistStamped`로 쓰므로 `Twist`를 쓰는 노드로 바꾸면 이 설정의 타입도 같이 바꿔야 한다.
  - **로봇 모델 (`model.sdf`):** 차동 구동(DiffDrive, `wheel_separation` 0.160 m, `wheel_radius` 0.033 m), IMU(200 Hz, 토픽 `imu`), LiDAR(`gpu_lidar`, 5 Hz, 360개 샘플, 거리 0.12 ~ 3.5 m, 토픽 `scan`)가 정의되어 있다.
  - **디버깅 / 점검 사항:**
    - `my_world_edit.launch.py`가 `6_gazebo`의 월드를 쓰므로 `6_gazebo`도 빌드되어 있어야 한다.
    - `spawn_my_burger.launch.py`의 브리지는 `turtlebot3_gazebo/params/..._bridge.yaml`을 사용하므로, 복사해 둔 `config/turtlebot3_burger_bridge.yaml`은 현재 실행에 쓰이지 않는다. 쓰려면 `bridge_params`의 경로를 내 패키지 `config`로 바꿔야 한다.
    - `sensor_fusion_slam.launch.py`는 `8_custom_config` 안에 없는 `turtlebot3_world.launch.py`를 가져오도록 되어 있고, 실습 3과 같이 EKF 노드가 실행 목록에 들어 있지 않으므로 수정이 필요하다. 실습 4의 전체 실행은 `custom_slam.launch.py`를 사용한다.
    - 파일을 추가하거나 수정한 뒤에는 `colcon build`와 `source install/setup.bash`를 해야 설치 폴더에 반영된다.

### 4.2 적용된 이론 및 기술
- **Custom Config 관리:** 기본 패키지의 설정 파일은 `/opt/ros/jazzy/share/...`에 있어서 고치려면 `sudo`가 필요하고, 수정 후에는 백업으로 원상복구해야 하며, 패키지가 업데이트되면 사라진다. 설정을 내 패키지로 가져와 `launch`, `config`, `models`로 나누어 두면 수정 이력을 git으로 관리하고 같은 설정을 다른 환경에서도 그대로 쓸 수 있다. (기본 파일의 원본 경로는 6장 참고)
- **파라미터 파일 인자화:** launch에서 `DeclareLaunchArgument('slam_params_file', default_value=...)`로 파라미터 파일 경로를 인자로 열어 두면, 실행할 때 `slam_params_file:=<경로>`로 다른 설정 파일로 바꿀 수 있다.
- **Lifecycle 노드:** 노드의 상태를 명확히 관리하는 노드이다. 주요(Primary) 상태는 **4가지**이다.

  | 상태 | 설명 |
  | :---: | :--- |
  | **Unconfigured** | 노드가 생성된 직후의 초기 상태 |
  | **Inactive** | 설정(configure)은 끝났지만 아직 동작하지 않는 상태 |
  | **Active** | 정상적으로 동작하는 상태 |
  | **Finalized** | 종료 직전의 마지막 상태 (이후 소멸) |

  - 상태는 전환(transition)으로 바뀐다: `configure`(Unconfigured → Inactive), `activate`(Inactive → Active), `deactivate`(Active → Inactive), `cleanup`(Inactive → Unconfigured), `shutdown`(→ Finalized)
  - `slam_toolbox`는 Lifecycle 노드이다. launch에서 `configure`를 요청하고, `OnStateTransition` 이벤트로 `configuring → inactive`가 되면 자동으로 `activate`하게 연결해 Active 상태가 되게 한다.
  - 상태 확인: `ros2 lifecycle get /<노드 이름>`
- **ros_gz_bridge:** Gazebo(gz)의 토픽과 메시지 타입을 ROS 2의 것으로 이어 주는 노드이다. 브리지 설정 파일에 두 토픽 이름, 타입, 방향을 적는다.

### 4.3 구현 결과
- **결과 분석:** `ros2 launch 8_custom_config custom_slam.launch.py`를 실행하면 커스텀 월드에 내 모델의 로봇이 생성되고, 내 파라미터 파일로 SLAM Toolbox가 실행되어 RViz2에 지도가 작성된다.

---

## 5. [참고 이론] SLAM Mapping과 센서 융합

### 5.1 SLAM : Mapping - Occupancy Grid Map
- 공간을 격자(cell)로 나누고 cell마다 장애물이 있을 가능성을 저장하는 지도이다.

  | 상태 | 의미 |
  | :---: | :--- |
  | **Free** | 빈 공간 |
  | **Occupied** | 장애물 |
  | **Unknown** | 미관측 / 데이터 부족 |

- **Cell의 크기:** 현실에서는 거리(m), 지도에서는 픽셀이다. (`resolution` 0.05이면 cell 1개가 0.05 m)
- **각 cell의 occupancy 계산:** 0은 free, 1은 occupied이며 **Bayesian Filter**로 계산한다.

  $$P(occ \mid hit) = \frac{P(hit \mid occ)\ P(occ \mid prev_z)}{P(hit \mid prev_z)}$$

  - $P(occ \mid prev_z)$: 이전 측정까지 반영한 이 cell이 점유되었을 확률
  - $P(hit \mid occ)$: 점유된 cell에서 LiDAR가 장애물을 감지(hit)할 확률
  - 새 측정(hit)이 들어올 때마다 확률을 갱신해 점점 확실해진다.
- **Occupancy 데이터 관리 방식**

  | 방식 | 값 범위 | 특징 |
  | :--- | :---: | :--- |
  | 확률값 보존 | 0 ~ 1 | 디버깅에 좋지만 곱셈이 반복되면 **언더플로우** 문제 |
  | log space 변환 | −∞ ~ 0 | 곱셈을 덧셈으로 바꿀 수 있지만 값이 여전히 큼 |
  | 정수형 scaling | 0 ~ 100 | 연산이 단순, **정밀도 손실** |
  | Trinary 표현 | 0 / 100 / −1 | free / occupied / unknown만 구분 |

### 5.2 Map 파일 데이터 형식
- **`map.pgm`:** grayscale 지도 이미지
- **`map.yaml`:** 지도 설명서

  | 항목 | 설명 |
  | :--- | :--- |
  | `image` | 지도 이미지 파일 이름 |
  | `mode` | 값 해석 방식 (예: Trinary) |
  | `resolution` | 해상도 (m / pixel) |
  | `origin` | 지도 이미지의 **좌측 하단** 기준 위치 (x, y, yaw) |
  | `negate` | 색 반전 여부 |
  | `occupied_thresh` | 이 값보다 점유 확률이 크면 occupied로 판단 |
  | `free_thresh` | 이 값보다 점유 확률이 작으면 free로 판단 |

### 5.3 SLAM Cycle
- **주요 전제**
  - 납치 문제(Kidnapped Robot)는 고려하지 않는다.
  - **초기 위치와 방향을 아는 상태**로 시작한다.
- **Prediction & Update cycle:** 이동하면 위치를 예측(Prediction)하고, 측정값으로 보정(Update)하는 과정을 반복한다. 그림에서 **타원은 로봇 위치**, **원뿔은 방향의 불확실성**을 나타낸다. 예측하면 불확실성이 커지고 보정하면 줄어든다.
- **Simultaneous Localization and Mapping:** 위치 추정과 지도 작성을 동시에 수행한다.
- **SLAM이 실패하는 원인:** 대칭 구조, 고속 주행, 고속 회전, 센서 오차, odom 오차

### 5.4 Frontend / Backend

| 구분 | 역할 | 내용 |
| :---: | :--- | :--- |
| **Frontend** | 그래프 구축, 센서 처리 | 로봇 위치 추정 (LiDAR / GNSS), Pose 추정 (IMU), 랜드마크 위치 추정 (LiDAR), odometry (encoder) |
| | | Scan Matching, ICP (Iterative Closest Point), NDT (Normal Distribution Transform) |
| **Backend** | 그래프 최적화 | **Loop Closure**: 한 바퀴 돌아 같은 장소로 돌아왔을 때 optimizer로 누적 오차를 한꺼번에 수정 |

### 5.5 Robot Factor Graph
- SLAM의 Localization과 Optimizer 문제를 **그래프 형태로 표현하고 해결하는 수학 모델**이다.
  - **State (Node):** Robot Pose, Land mark
  - **Factor (Edge):** Motion(이동 제약), Observation(관측 제약)
- Frontend가 Node와 Edge를 만들고, Backend가 모든 제약이 가장 잘 맞도록 최적화한다.

### 5.6 Sensor Fusion과 Extended Kalman Filter
- 센서별 역할과 특징은 3.2를 참고한다. (LiDAR: 주변 구조, Odom: 이동 추적, IMU: 순간 변화)
- **KF vs EKF:** Kalman Filter는 선형 시스템에만 쓸 수 있고, **EKF는 비선형 시스템**에도 쓸 수 있다.
- **EKF와 AMCL의 관계**

  | 구분 | EKF | AMCL |
  | :---: | :--- | :--- |
  | 주기 | 30 Hz ~ 100 Hz | 1 Hz ~ 5 Hz |
  | 특징 | 실시간 미세 변화 반영 | 대규모 연산 |

  - 두 방법은 주기가 달라 서로 보완하며 함께 쓴다.

---

## 6. 필수 의존성 및 환경 설정 (Dependencies & Environment)

- **시뮬레이터 / 개발 환경:**
  - Ubuntu 24.04, ROS 2 Jazzy, Python 3, colcon
  - Gazebo (gz sim), RViz2
- **작업 폴더 생성:**
  ```bash
  mkdir -p ~/robot_navigation/{colcon_ws/src,firmware,scripts}
  ```
- **환경 변수 설정 (`~/.bashrc`에 등록):**

  | 설정 | 값 | 설명 |
  | :--- | :--- | :--- |
  | ROS 2 환경 | `source /opt/ros/jazzy/setup.bash` | ROS 2 Jazzy 명령 사용 |
  | `RMW_IMPLEMENTATION` | `rmw_cyclonedds_cpp` | DDS 통신 구현체(Cyclone DDS) |
  | `ROS_DOMAIN_ID` | 본인 숫자 | 같은 값을 가진 노드끼리만 통신 |
  | `TURTLEBOT3_MODEL` | `burger` | 사용할 TurtleBot3 모델 |
  | workspace 환경 | `source ~/robot_navigation/colcon_ws/install/setup.bash` | 빌드한 패키지 사용 |

  ```bash
  echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
  echo "export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp" >> ~/.bashrc
  echo "export ROS_DOMAIN_ID=숫자" >> ~/.bashrc
  echo "export TURTLEBOT3_MODEL=burger" >> ~/.bashrc
  echo "source ~/robot_navigation/colcon_ws/install/setup.bash" >> ~/.bashrc
  source ~/.bashrc
  ```
  - `ROS_DOMAIN_ID`는 현재 터미널에만 적용하려면 `export ROS_DOMAIN_ID=숫자`만 실행한다.
  - launch 파일 안에서도 `SetEnvironmentVariable('TURTLEBOT3_MODEL', 'burger')`로 모델을 지정하고, `AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', ...)`로 Gazebo가 `model://` 모델을 찾는 경로를 추가한다.
- **주요 경로**

  | 구분 | 경로 | 내용 |
  | :---: | :--- | :--- |
  | workspace | `~/robot_navigation/colcon_ws/src` | 패키지 소스 (`ros2 pkg create`로 생성) |
  | workspace | `~/robot_navigation/colcon_ws` | `colcon build`, `source install/setup.bash`를 실행하는 위치 |
  | rviz | `~/.rviz2/<설정파일>.rviz` | 저장한 RViz2 설정 (`rviz2 -d <경로>`로 불러옴) |
  | map | `$HOME/<경로>/<지도 이름>` | 지도 저장 위치 (`map_saver_cli -f`) |
  | models | `/opt/ros/jazzy/share/turtlebot3_gazebo/models/turtlebot3_burger/model.sdf` | 기본 로봇 모델 |
  | config | `/opt/ros/jazzy/share/turtlebot3_gazebo/params/turtlebot3_burger_bridge.yaml` | 기본 브리지 설정 |
  | config | `/opt/ros/jazzy/share/slam_toolbox/config/mapper_params_online_async.yaml` | 기본 SLAM Toolbox 파라미터 |
  | config | `/opt/ros/jazzy/share/robot_localization/params/ekf.yaml` | 기본 EKF 파라미터 |
  | launch | `/opt/ros/jazzy/share/slam_toolbox/launch/online_async_launch.py` | 기본 SLAM Toolbox launch |
  | launch | `/opt/ros/jazzy/share/turtlebot3_gazebo/launch/turtlebot3_world.launch.py` | 기본 TurtleBot3 월드 launch |
  | launch | `/opt/ros/jazzy/share/turtlebot3_gazebo/launch/spawn_turtlebot3.launch.py` | 기본 TurtleBot3 생성 launch |

- **필수 라이브러리 및 패키지:**
  ```bash
  sudo apt update
  sudo apt install ros-jazzy-tf2-ros ros-jazzy-tf-transformations \
                   ros-jazzy-rmw-cyclonedds-cpp ros-jazzy-turtlebot3-gazebo \
                   ros-jazzy-turtlebot3-description ros-jazzy-turtlebot3-teleop \
                   ros-jazzy-ros-gz ros-jazzy-ros-gz-sim ros-jazzy-ros-gz-bridge \
                   ros-jazzy-rviz2 ros-jazzy-slam-toolbox ros-jazzy-nav2-map-server \
                   ros-jazzy-navigation2 ros-jazzy-nav2-bringup
  ```
  - `robot_localization`(EKF)은 위 목록에 없으며, `/opt/ros/jazzy/share/robot_localization`이 있어야 Ex 3, 4에서 쓸 수 있다.
  - 주행 노드: `3_lidar` (20261128)
  - Python 패키지(`5_slam`): `rclpy`, `geometry_msgs`
  - 표준 라이브러리: `random`, `os`

---

## 7. 제출 파일 구성 및 실행 방법 (File Structure & How to Run)

### 7.1 파일 구성
```text
20261205/
├── README.md
├── 5_slam/
│   ├── launch/my_slam.launch.py            # Ex 1: Gazebo + SLAM + RViz2 + 주행
│   └── 5_slam/random_motion.py             # Ex 1: 무작위 주행 노드
├── 6_gazebo/
│   ├── launch/my_world.launch.py           # Ex 2: 커스텀 월드 실행
│   └── worlds/custom_world.world           # Ex 2: 수업에서 제공받은 커스텀 월드
├── 7_sensor_fusion/
│   ├── config/ekf.yaml                     # Ex 3: EKF 파라미터
│   └── launch/sensor_fusion.launch.py      # Ex 3: EKF 포함 실행
└── 8_custom_config/
    ├── config/                             # Ex 4: SLAM, EKF, 브리지 설정
    │   ├── mapper_params_online_async.yaml
    │   ├── ekf.yaml
    │   └── turtlebot3_burger_bridge.yaml
    ├── models/turtlebot3_burger/           # Ex 4: 로봇 모델 (SDF)
    └── launch/
        ├── custom_slam.launch.py
        ├── my_world_edit.launch.py
        ├── spawn_my_burger.launch.py
        ├── online_async_custom.launch.py
        └── sensor_fusion_slam.launch.py
```

### 7.2 실행 방법
1. 패키지를 workspace의 `src/`에 두고 빌드한다. (`8_custom_config`는 `6_gazebo`의 월드를 쓰므로 함께 빌드)
   ```bash
   cd ~/robot_navigation/colcon_ws
   colcon build --packages-select 3_lidar 5_slam 6_gazebo 7_sensor_fusion 8_custom_config
   source install/setup.bash
   ```
2. **Ex 1 (SLAM):**
   ```bash
   ros2 launch 5_slam my_slam.launch.py
   ros2 run 3_lidar simple_oa_and_escape        # 장애물 회피 & 탈출 노드
   ros2 run nav2_map_server map_saver_cli -f $HOME/<경로>/<지도 이름>   # 지도 저장
   ```
3. **Ex 2 (커스텀 월드):**
   ```bash
   ros2 launch 6_gazebo my_world.launch.py
   ```
4. **Ex 3 (Sensor Fusion):**
   ```bash
   ros2 launch 7_sensor_fusion sensor_fusion.launch.py
   ```
5. **Ex 4 (커스텀 설정으로 SLAM):**
   ```bash
   ros2 launch 8_custom_config custom_slam.launch.py
   ```

---

## 8. 기타 참고 사항 (Notes & References)

- **주의 사항:**
  - 새 터미널을 열 때마다 `source install/setup.bash`가 필요하다. (`~/.bashrc`에 등록해 두었으면 생략 가능)
  - `ROS_DOMAIN_ID`와 `RMW_IMPLEMENTATION`이 같아야 노드끼리 통신한다. 다르면 토픽이 보이지 않는다.
  - 시뮬레이션 실행 노드를 한 번에 하나만 실행한다. 이전 실행이 남아 있으면 로봇이 복제되거나 임의로 움직일 수 있으므로 `pkill -9 gz`, `pkill -9 gz_sim`, `pkill -9 ruby`로 정리한 뒤 실행한다.
  - 실행 전에 RViz2 설정 파일(`~/.rviz2/test_map.rviz`)이 있어야 launch에서 같은 화면으로 열린다.
  - 장애물 회피 노드(`simple_oa_and_escape`)와 `random_motion`을 동시에 실행하면 `/cmd_vel`을 서로 덮어써 로봇이 임의로 움직인다.
