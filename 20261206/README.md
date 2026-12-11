# [20261206] Robotics AI 실습 보고서 - Navigation2, Costmap, 경로 계획과 제어

- **학과:** 컴퓨터공학부 (컴퓨터공학전공)
- **학번:** 202235357
- **이름:** 현경훈
- **제출일:** 2026-12-09

---

## 실습 목차 (Summary)

| 번호 | 실습 주제 | 사용 보드 / 환경 | 핵심 이론 및 기술 |
| :---: | :--- | :--- | :--- |
| **Ex 1** | Nav2용 월드와 로봇 실행 (`9_navigation`) | Ubuntu 24.04 + ROS 2 Jazzy / Gazebo (gz sim), ros_gz_bridge | 커스텀 월드, 로봇 모델 / 브리지 설정, `cmd_vel` |
| **Ex 2** | 지도 파일과 RViz2 설정 (`map`, `rviz2`) | Ubuntu 24.04 + ROS 2 Jazzy / nav2_map_server, RViz2 | `map.pgm` / `map.yaml`, Costmap 시각화 |
| **Ex 3** | Nav2 Bringup과 Costmap, Planner, Controller 설정 (`10_costmap`) | Ubuntu 24.04 + ROS 2 Jazzy / Navigation2 | AMCL, Costmap Layer, NavFn(Dijkstra), MPPI Controller |
| **Ex 4** | Dijkstra / A* 경로 탐색 실습 (`Dijkstra_AStar_practice.ipynb`) | Python 3 / Jupyter Notebook | Dijkstra, A*, Heuristic(Manhattan), Open / Closed Set |
| **참고** | Navigation2, 경로 계획, Look-ahead, 제어 알고리즘, Behavior Tree (이론 정리) | - | Global / Local Planner, DWA, TEB, MPPI, BT |

---

## 1. [실습 1] Nav2용 월드와 로봇 실행 (`9_navigation`)

### 1.1 실습 수행 과정
- **실습 목표:** Nav2로 자율주행하기 위한 시뮬레이션 환경(커스텀 월드 + TurtleBot3 Burger)을 하나의 launch 파일로 실행한다.
- **환경 / 회로 구성:**
  - Ubuntu 24.04 + ROS 2 Jazzy, 패키지 `9_navigation` (ament_python)
  - 월드 파일은 수업에서 제공받은 20261205의 `6_gazebo/worlds/custom_world.world`를 그대로 사용한다.
  - 패키지 구성

    | 폴더 | 파일 | 내용 |
    | :--- | :--- | :--- |
    | `launch/` | `my_nav_world.launch.py` | Gazebo + 커스텀 월드 + 로봇 생성 + `robot_state_publisher` |
    | | `spawn_my_burger_edit.launch.py` | 내 패키지의 모델과 브리지 설정으로 로봇 생성 |
    | `models/turtlebot3_burger/` | `model.sdf`, `model-1_4.sdf`, `model.config` | TurtleBot3 Burger 모델 (20261205 `8_custom_config`의 모델과 같은 파일) |
    | `config/` | `turtlebot3_burger_bridge.yaml` | Gazebo ↔ ROS 토픽 브리지 설정 |

- **코드 구현 및 디버깅:**
  - **초기화 (Config):** `setup.py`에서 `glob`으로 `launch`, `config`, `models` 폴더의 파일을 설치 폴더에 등록한다.
    ```python
    ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ('share/' + package_name + '/config', glob('config/*.yaml')),
    ('share/' + package_name + '/models/turtlebot3_burger', glob('models/turtlebot3_burger/*')),
    ```
  - **메인 로직:**
    - **`my_nav_world.launch.py`:** 20261205의 `my_world_edit.launch.py`와 같은 구조이다. `gz_sim.launch.py`로 서버와 GUI를 실행하고, `robot_state_publisher`와 로봇 생성 launch를 가져온다. 시작 위치는 `x_pose=-2.0`, `y_pose=-0.5`이다.
    - **`spawn_my_burger_edit.launch.py`:** `TURTLEBOT3_MODEL` 환경 변수로 모델 폴더를 정하고, `9_navigation/models/.../model.sdf`로 `ros_gz_sim`의 `create` 노드를 실행해 로봇을 생성한다. 이어서 `ros_gz_bridge`의 `parameter_bridge`를 실행한다.
    - **브리지 설정 파일 경로:** 20261205의 `spawn_my_burger.launch.py`는 `turtlebot3_gazebo`의 기본 설정을 읽었지만, 이번에는 내 패키지의 `config/turtlebot3_burger_bridge.yaml`을 읽는다. 따라서 복사해 둔 브리지 설정이 실제로 적용된다.
  - **브리지 설정의 `cmd_vel` 타입:** 20261205의 설정은 `geometry_msgs/msg/TwistStamped`였지만, 이번 설정은 `geometry_msgs/msg/Twist`이다. (나머지 항목은 같다.)

    | ROS 토픽 | 메시지 타입 | 방향 |
    | :--- | :--- | :---: |
    | `cmd_vel` | `geometry_msgs/msg/Twist` | ROS → Gazebo |
    | `odom`, `tf`, `imu`, `scan`, `joint_states`, `clock` | 각각 Odometry, TFMessage, Imu, LaserScan, JointState, Clock | Gazebo → ROS |

  - **디버깅 / 점검 사항:**
    - 월드 파일을 `6_gazebo` 패키지에서 가져오므로 `6_gazebo`도 빌드되어 있어야 한다.
    - Nav2가 `cmd_vel`을 발행할 때 타입이 브리지 설정의 타입과 같아야 로봇이 움직인다. 타입이 다르면 로봇이 반응하지 않는다.
    - `TURTLEBOT3_MODEL` 환경 변수가 없으면 `spawn_my_burger_edit.launch.py`에서 `KeyError`가 난다. (`export TURTLEBOT3_MODEL=burger`)

### 1.2 적용된 이론 및 기술
- **Nav2 시뮬레이션 구성:** 시뮬레이터가 `/scan`, `/odom`, `/tf`, `/imu`를 ROS 토픽으로 내보내고, Nav2가 계산한 속도 명령(`/cmd_vel`)을 받아 로봇이 움직인다. 이 양방향 연결이 `ros_gz_bridge`이다.
- **launch 재사용:** 이미 만든 월드 / 생성 launch를 `IncludeLaunchDescription`으로 조합해 실행한다.

### 1.3 구현 결과
- **결과 분석:** `ros2 launch 9_navigation my_nav_world.launch.py`를 실행하면 커스텀 월드의 (−2.0, −0.5)에 TurtleBot3가 생성되고 `/scan`, `/odom`, `/tf`가 발행된다.

---

## 2. [실습 2] 지도 파일과 RViz2 설정 (`map`, `rviz2`)

### 2.1 실습 수행 과정
- **실습 목표:** SLAM으로 만든 지도를 파일로 저장해 Nav2의 Static Layer와 AMCL이 읽을 수 있게 하고, RViz2에서 Costmap과 AMCL 파티클을 볼 수 있는 설정 파일을 만든다.
- **환경 / 회로 구성:** Ubuntu 24.04 + ROS 2 Jazzy, `nav2_map_server`, RViz2
- **코드 구현 및 디버깅:**
  - **지도 파일 (`map/`):** 지도 3개를 `.pgm`(이미지)과 `.yaml`(설명서) 쌍으로 저장했다. 지도는 `ros2 run nav2_map_server map_saver_cli -f <경로>/<지도 이름>`으로 저장한다.

    | 지도 | `resolution` (m/pixel) | `origin` (x, y, yaw) |
    | :--- | :---: | :---: |
    | `custom_world` | 0.050 | (−2.383, −2.378, 0) |
    | `world_map` | 0.050 | (−0.903, −2.400, 0) |
    | `world_map01` | 0.010 | (−0.950, −2.075, 0) |

    - 세 지도 모두 `mode: trinary`, `negate: 0`, `occupied_thresh: 0.65`, `free_thresh: 0.196`이다.
    - `world_map`은 20261205 실습(SLAM Toolbox 지도 작성)에서 만든 지도이다.
    - `custom_world`는 수업에서 제공받은 커스텀 월드(`custom_world.world`)의 지도 파일이다.
    - `world_map01`은 `world_map`을 만든 월드에서, SLAM Toolbox 설정 파일(`mapper_params_online_async.yaml`)의 `resolution`을 0.05에서 0.01로 바꿔 만든 지도이다.
  - **RViz2 설정 파일 (`rviz2/`):** `rviz2 -d <경로>/<파일>.rviz`로 불러온다. 공통으로 Fixed Frame은 `map`이고, RobotModel(`/robot_description`), LaserScan(`/scan`), Map(`/map`), TF, ParticleCloud(`/particle_cloud`), PoseWithCovariance(`/amcl_pose`)가 들어 있다.

    | 파일 | 추가로 표시하는 항목 |
    | :--- | :--- |
    | `test_map.rviz` | 기본 구성 (지도, 로봇, 스캔, 파티클) |
    | `particle_pos.rviz` | AMCL 파티클(`/particle_cloud`)과 추정 자세(`/amcl_pose`) 확인용 |
    | `costmap.rviz` | Global Costmap(`/global_costmap/costmap`), 그 Layer(`obstacle_layer`, `static_layer`), 로봇 footprint(`/global_costmap/published_footprint`) |
    | `global_local_cost.rviz` | 위 항목에 Local Costmap(`/local_costmap/costmap`) 추가 |

    - RViz2의 도구 토픽은 `/initialpose`(초기 위치 지정)와 `/goal_pose`(목표 지점 지정)이다.
  - **디버깅 / 점검 사항:**
    - `.yaml`의 `image`는 같은 폴더의 `.pgm` 파일 이름이므로, 파일 이름을 바꾸면 `image` 값도 같이 바꿔야 한다.
    - `origin`은 지도 이미지의 **좌측 하단**이 `map` 프레임에서 놓이는 위치이다. 지도를 만들 때의 시작 위치에 따라 지도마다 값이 다르다.

### 2.2 적용된 이론 및 기술
- **지도 파일 형식:** `.pgm`은 grayscale 이미지이고, `.yaml`은 지도 설명서이다. (자세한 항목은 20261205 README의 5.2)
  - `occupied_thresh` 0.65보다 점유 확률이 크면 occupied, `free_thresh` 0.196보다 작으면 free, 그 사이는 unknown으로 판단한다.
- **Costmap 시각화:** 지도(Static Layer), 실시간 장애물(Obstacle Layer), 팽창(Inflation) 결과를 RViz2의 Map 디스플레이로 각각 보면 Layer별 역할을 비교할 수 있다.

### 2.3 구현 결과
- **결과 분석:** `rviz2 -d rviz2/costmap.rviz`로 열면 Global Costmap의 Layer들이 겹쳐 표시되고, `global_local_cost.rviz`로 열면 로봇 주변의 Local Costmap까지 볼 수 있다.

---

## 3. [실습 3] Nav2 Bringup과 Costmap, Planner, Controller 설정 (`10_costmap`)

### 3.1 실습 수행 과정
- **실습 목표:** Nav2의 `bringup` launch를 복사해 내 파라미터 파일(`nav2_params.yaml`)을 사용하도록 만들고, Costmap, Planner, Controller(MPPI) 설정을 확인하며 목표 지점까지 자율주행한다.
- **환경 / 회로 구성:**
  - Ubuntu 24.04 + ROS 2 Jazzy, 패키지 `10_costmap`, 실습 1의 시뮬레이션(`9_navigation`)과 실습 2의 지도를 함께 사용한다.
  - Nav2 구성

    ```text
    map_server ──(/map)──▶ amcl ──(map→odom TF)──▶ planner_server ──▶ controller_server ──(/cmd_vel)──▶ 로봇
                                                        ▲                  ▲
                                          global_costmap (Static + Obstacle + Inflation)    local_costmap (Voxel + Inflation)
    bt_navigator (전체 총괄) ── behavior_server (복구 동작)
    ```

- **코드 구현 및 디버깅:**
  - **초기화 (Config):** `setup.py`에서 `glob`으로 `launch/*.launch.py`와 `config/*.yaml`을 등록한다.
  - **메인 로직 (`nav_bringup_costmap.launch.py`):** `nav2_bringup`의 `bringup_launch.py`를 복사해 파라미터 파일의 기본값만 내 패키지의 `config/nav2_params.yaml`로 바꾼 파일이다.

    | launch 인자 | 기본값 | 의미 |
    | :--- | :---: | :--- |
    | `map` | (빈 값) | 불러올 지도 `.yaml` 전체 경로 |
    | `slam` | False | True면 SLAM 실행, False면 지도 기반 위치 추정(AMCL) |
    | `use_localization` | True | 위치 추정 사용 |
    | `use_sim_time` | **false** | 시뮬레이션 시간 사용 (시뮬레이션에서는 `true`로 지정) |
    | `params_file` | `10_costmap/config/nav2_params.yaml` | Nav2 파라미터 파일 |
    | `autostart` | true | 시작하면 Lifecycle 노드를 자동으로 Active로 전환 |
    | `use_composition` | True | 하나의 컨테이너(`nav2_container`)에서 노드를 함께 실행 |

    - `slam`과 `use_localization`에 따라 `slam_launch.py` 또는 `localization_launch.py`(map_server + AMCL)를 실행하고, 항상 `navigation_launch.py`(planner, controller, bt_navigator, behavior 등)를 실행한다.
  - **파라미터 파일 (`nav2_params.yaml`) 주요 설정:**

    | 노드 | 파라미터 | 값 | 의미 |
    | :--- | :--- | :---: | :--- |
    | `amcl` | `min_particles` / `max_particles` | 500 / 2000 | 파티클 수 범위 (AMCL은 가변) |
    | | `laser_model_type` | `likelihood_field` | 센서 모델 |
    | | `update_min_d` / `update_min_a` | 0.25 / 0.2 | 이만큼 움직이거나 회전해야 갱신 |
    | | `robot_model_type` | `DifferentialMotionModel` | 차동 구동 모션 모델 |
    | `planner_server` | `plugin` | `NavfnPlanner` | Global Planner |
    | | `use_astar` | false | false이면 **Dijkstra**, true이면 A* |
    | | `tolerance` / `allow_unknown` | 0.5 / true | 목표 허용 오차 / unknown 영역 통과 허용 |
    | `controller_server` | `controller_frequency` | 20.0 Hz | 제어 주기 |
    | | `FollowPath.plugin` | `MPPIController` | Local Planner / Controller |
    | | `xy_goal_tolerance` / `yaw_goal_tolerance` | 0.25 / 0.25 | 목표 도착 판정 허용 오차 |
    | `local_costmap` | `rolling_window`, `width` × `height` | true, 3 × 3 m | 로봇 중심의 작은 사각형 지도 |
    | | `global_frame` | `odom` | 로봇 Frame 기준으로 움직임 |
    | | `plugins` | `voxel_layer`, `inflation_layer` | |
    | | `update_frequency` | 5.0 Hz | |
    | `global_costmap` | `global_frame` | `map` | |
    | | `plugins` | `static_layer`, `obstacle_layer`, `inflation_layer` | |
    | | `track_unknown_space` | true | unknown 영역을 구분해 관리 |
    | | `update_frequency` | 1.0 Hz | |
    | 두 costmap 공통 | `resolution` | 0.05 | cell 1개 = 0.05 m |
    | | `inflation_radius` / `cost_scaling_factor` | 0.70 / 3.0 | 장애물 주변 팽창 반경 / 비용 감소 정도 |
    | | `scan.obstacle_max_range` / `raytrace_max_range` | 2.5 / 3.0 | LiDAR 장애물 표시 / 제거(clearing) 범위 |
    | `behavior_server` | `behavior_plugins` | spin, backup, drive_on_heading, assisted_teleop, wait | 복구(위기 탈출) 동작 |
    | `bt_navigator` | `navigators` | navigate_to_pose, navigate_through_poses | 총괄 Navigator |

  - **MPPI Controller 설정 (`FollowPath`):**

    | 파라미터 | 값 | 의미 |
    | :--- | :---: | :--- |
    | `batch_size` | 2000 | 한 번에 시뮬레이션하는 가상 경로(시나리오) 수 |
    | `time_steps` / `model_dt` | 56 / 0.05 | 예측 길이 56 step × 0.05 s = 2.8 s |
    | `vx_max` / `vx_min` / `wz_max` | 0.5 / −0.35 / 1.9 | 최대 속도 제한 |
    | `vx_std` / `wz_std` | 0.2 / 0.4 | 속도 샘플링에 더하는 노이즈의 표준편차 |
    | `motion_model` | `DiffDrive` | 차동 구동 모델 |
    | `critics` | 8개 | `ConstraintCritic`, `CostCritic`, `GoalCritic`, `GoalAngleCritic`, `PathAlignCritic`, `PathFollowCritic`, `PathAngleCritic`, `PreferForwardCritic` |
    | `PathAlignCritic.cost_weight` | 14.0 | 경로 정렬 critic의 가중치 (critic 중 가장 큼) |

    - Critic마다 `cost_weight`(비용 가중치), `threshold_to_consider`(목표와의 거리 기준) 등을 가진다. 가중치가 클수록 그 기준이 결과에 크게 반영된다.
    - 실행 중에도 Critic 파라미터를 확인하고 수정할 수 있다.
      ```bash
      ros2 param list /controller_server
      ros2 param get /controller_server FollowPath.<Critic 이름>.<항목>
      ros2 param set /controller_server FollowPath.<Critic 이름>.<항목> <숫자>
      ```
  - **실행 방법 (순서대로 터미널을 나눠 실행):**
    ```bash
    ros2 launch 9_navigation my_nav_world.launch.py
    ros2 launch 10_costmap nav_bringup_costmap.launch.py map:=<경로>/custom_world.yaml use_sim_time:=true autostart:=true
    rviz2 -d <경로>/costmap.rviz
    ```
    - RViz2에서 **2D Pose Estimate**(`/initialpose`)로 초기 위치를 지정하고, **Nav2 Goal**(`/goal_pose`)로 목표 지점을 지정한다.
  - **디버깅 / 점검 사항:**
    - `use_sim_time`의 기본값이 `false`이므로 시뮬레이션에서는 반드시 `use_sim_time:=true`로 실행해야 한다. 시간이 맞지 않으면 TF와 센서 데이터가 시간 초과로 버려져 Costmap이 갱신되지 않는다.
    - `map:=`에는 `.yaml` 파일의 전체 경로를 쓴다. 빈 값이면 지도를 불러오지 못한다.
    - AMCL은 초기 위치가 없으면 위치를 모른다. RViz2의 2D Pose Estimate로 초기 위치를 알려 주어야 한다.
    - `global_costmap`의 `robot_radius`는 0.5로, 기본값(0.22)보다 크게 설정되어 있다. 값이 크면 좁은 통로를 지나지 못한다고 판단해 경로가 막힐 수 있다.
    - `local_costmap`에는 `static_layer` 설정이 정의되어 있지만 `plugins`에는 `voxel_layer`와 `inflation_layer`만 있어 실제로 사용되지 않는다.
    - Lifecycle 상태 확인: `ros2 lifecycle get /bt_navigator`, `/planner_server`, `/controller_server`, `/behavior_server`

### 3.2 적용된 이론 및 기술
- **Navigation2:** 서버들이 Action 통신으로 연결되고 Behavior Tree가 전체 흐름을 결정한다. (5장 참고)
- **Costmap:** 지도(Static Layer)에 실시간 측정(Obstacle / Voxel Layer)을 더하고, 장애물 주변을 팽창(Inflation Layer)시켜 로봇이 안전하게 갈 수 있는 정도를 비용으로 나타낸다.
- **Global Planner(NavFn):** `use_astar: false`이면 Dijkstra, `true`이면 A*로 경로를 계산한다. 이번 설정은 Dijkstra이다.
- **MPPI Controller:** 수많은 가상 경로를 시뮬레이션해 Critic 비용이 낮은 경로들의 가중 평균으로 속도 명령을 만든다. (Critic 조합은 5.7.1 참고)
- **AMCL:** 지도 위에서 파티클 필터로 위치를 추정한다. `map → odom` TF를 발행해 odom의 누적 오차를 보정한다. (20261129 이론 참고)

### 3.3 구현 결과
- **결과 분석:** 초기 위치와 목표 지점을 지정하면 Global Costmap 위에 전역 경로(`/plan`)가 나타나고, 로봇이 Local Costmap으로 장애물을 피하며 목표까지 이동한다. 파티클은 이동하면서 로봇 주변으로 모인다.

---

## 4. [실습 4] Dijkstra / A* 경로 탐색 실습 (`Dijkstra_AStar_practice.ipynb`)

### 4.1 실습 수행 과정
- **실습 목표:** 격자 지도에서 Dijkstra와 A*로 시작 노드에서 목표 노드까지의 경로를 구하고, 두 알고리즘이 찾은 경로와 탐색한 노드 수를 비교한다. 실습 3의 NavFn(`use_astar` 값에 따라 Dijkstra 또는 A*)이 사용하는 알고리즘을 직접 구현해 본다.
- **환경 / 회로 구성:**
  - Python 3, Jupyter Notebook (표준 라이브러리 `heapq`, `time`만 사용한다.)
  - 지도 `GRID_MAP`은 8 × 10 격자이며 `0`은 빈 공간, `1`은 벽이다. 좌표는 (행, 열)이다.
  - 시작 노드 `START = (0, 0)`, 목표 노드 `GOAL = (5, 4)`이다.
  - 이동은 상하좌우 4방향이고, 한 칸을 이동하는 비용은 1이다.
- **코드 구현 및 디버깅:**
  - **초기화 (Config):** 지도, 시작 / 목표 노드, 이동 방향(`neighbors`)을 정의하고, 알고리즘마다 아래 자료구조를 만든다.

    | 변수 | 역할 |
    | :--- | :--- |
    | `g_score` | 시작 노드에서 각 노드까지 실제로 이동한 비용 $g(n)$ |
    | `f_score` (A*만 사용) | $g(n)$에 목표까지의 예상 비용 $h(n)$을 더한 값 |
    | `came_from` | 각 노드의 부모 노드 (경로 역추적용) |
    | `closed_set` | 탐색이 끝난 노드의 집합 |
    | `oheap` | Open Set. `heapq`로 (우선순위, 노드)를 관리해 우선순위가 가장 작은 노드를 꺼낸다. |

  - **메인 로직:**
    - **`dijkstra()`:** 시작 노드를 `oheap`에 넣고, $g(n)$이 가장 작은 노드를 꺼내 확장한다. 꺼낸 노드가 목표이면 `came_from`을 따라 경로를 되짚어 반환하고, 아니면 `closed_set`에 넣은 뒤 상하좌우 노드의 비용을 갱신한다. 새 비용이 기존 `g_score`보다 작을 때만 `came_from`, `g_score`를 갱신하고 `oheap`에 넣는다.
    - **`heuristic()`, `astar()`:** `heuristic()`은 두 노드 사이의 Manhattan 거리 `abs(a[0] - b[0]) + abs(a[1] - b[1])`를 반환한다. `astar()`는 `dijkstra()`와 구조가 같고, 우선순위만 $g(n)$ 대신 $f(n) = g(n) + h(n)$을 사용한다.
  - **디버깅 / 점검 사항:**
    - `came_from`으로 얻은 경로는 목표 → 시작 순서이므로, 반환할 때 `[::-1]`로 뒤집어야 한다.
    - 목표에 도달하지 못하고 `oheap`이 비면 경로가 없는 것이므로 `False`를 반환한다.
    - 탐색한 노드 수는 목표를 꺼내는 시점까지 `closed_set`에 들어간 노드 수로 센다.

### 4.2 적용된 이론 및 기술
- **Dijkstra:** $f(n) = g(n)$으로, 시작 노드에서 비용이 작은 노드부터 모든 방향으로 탐색한다.
- **A\*:** $f(n) = g(n) + h(n)$으로, 목표 방향의 노드를 먼저 탐색한다. 이번 실습에서 $h(n)$은 Manhattan 거리이다. (두 알고리즘의 정리는 5.2 참고)

### 4.3 구현 결과
- **실행 결과:** 두 알고리즘이 찾은 경로는 같다. (`S` 시작, `G` 목표, `*` 경로, `#` 벽)

  ```text
   S  .  .  .  .  .  .  .  .  .
   *  #  #  #  #  #  #  #  .  .
   *  *  .  .  .  .  .  #  .  .
   .  *  #  #  #  #  .  #  .  .
   .  *  #  .  .  #  .  #  .  .
   .  *  #  .  G  #  .  .  .  .
   .  *  #  #  *  #  #  #  #  .
   .  *  *  *  *  .  .  .  .  .
  ```

  | 알고리즘 | 경로 길이 | 탐색한 노드 수 | 실행 시간 |
  | :--- | :---: | :---: | :---: |
  | Dijkstra | 13칸 | 45개 | 0.00061976초 |
  | A* | 13칸 | 32개 | 0.00055005초 |

- **결과 분석:** 두 알고리즘 모두 13칸짜리 같은 길이의 경로를 찾았다. 탐색한 노드 수는 A*가 32개로 Dijkstra의 45개보다 적다. Dijkstra는 $g(n)$만 보고 시작 노드에서 모든 방향으로 퍼져 나가지만, A*는 $h(n)$으로 목표에 가까운 노드를 먼저 탐색하기 때문이다. 실행 시간도 A*가 더 짧지만, 지도가 작아서 차이가 매우 작고 실행할 때마다 값이 달라진다.

---

## 5. [참고 이론] Navigation2와 경로 계획, 제어

### 5.1 Navigation2
- 서버들이 **Action 통신**으로 연결되고 **Behavior Tree**가 전체 흐름을 결정한다.
- **Action Server**

  | 서버 | 역할 |
  | :--- | :--- |
  | Planner server | 경로 계획 |
  | Controller server | 경로 추종과 제어 |
  | Behavior server | 위기 탈출 (복구 동작) |
  | BT Navigator server | 전체 총괄 |

- **Lifecycle Node:** 안전을 위해 순서와 상태를 관리한다. 4대 상태는 Unconfigured, Inactive, Active, Finalized이다. (20261205 README의 4.2 참고)

### 5.2 계획 (Global Planner)
- **목표:** 안전하게 가는 것이다.
- **Global planner:** 경로를 짜는 것이며, 결과가 **Global path**(전역 경로)이다.
- **Costmap (비용지도):** 각 cell은 `uint8`(0~255) 값이다.

  | 값 | 이름 | 의미 |
  | :---: | :--- | :--- |
  | 255 | `NO_INFORMATION` | 정보 없음 |
  | 254 | `LETHAL_OBSTACLE` | 확실한 장애물 |
  | 253 | `INSCRIBED_INFLATED_OBSTACLE` | 로봇이 닿는 거리 안 (충돌 위험) |
  | 1 ~ 252 | Traversable / Inflation Area | 지나갈 수 있지만 장애물에 가까울수록 비용 증가 |
  | 0 | `FREE_SPACE` | 빈 공간 |

- **Costmap의 Layers**

  | Layer | 설명 |
  | :--- | :--- |
  | Static Layer | `map.yaml` 기반 |
  | Obstacle Layer / Voxel Layer | 장애물 레이어, 실시간 측정 |
  | Inflation Layer | 장애물 주변을 팽창시켜 비용 부여 |

- **Global planner 알고리즘**

  | 알고리즘 | 설명 | 식 |
  | :--- | :--- | :--- |
  | **Dijkstra** | 출발지부터 모든 격자를 탐색해 최소 비용 경로를 구함 (BFS). 항상 최적 경로를 찾지만 연산량과 메모리가 큼 | $f(n) = g(n)$ |
  | **A\*** | Dijkstra + 휴리스틱. 목적지 방향을 먼저 탐색해 빠름 | $f(n) = g(n) + h(n)$ |

  - $g(n)$: 시작 지점에서 현재 노드 $n$까지 실제로 이동한 비용
  - $h(n)$: 현재 노드 $n$에서 목표 지점까지의 예상 비용 (Heuristics)
  - $f(n)$: 시작 지점부터 목표 지점까지의 전체 예상 비용

### 5.3 Action: Frontier Exploration
- **Frontier Exploration:** 경계값(Frontier)을 목표로 삼아 탐색한다.
  1. **Frontier 후보 생성:** Free cell 주변의 Unknown cell
  2. **후보 중 목표점 선택:** 거리, 예상 cost, 새로운 영역의 크기 등을 기준으로 선택
  3. **해당 목표를 Goal로 전달**

### 5.4 Local planner / Controller
- **Local path**는 Global path와 다르다. 전역 경로를 따라가면서 장애물을 피하는 지역 경로이다.
- **Local Planner**
  - Local costmap 기반이다.
  - 실시간성을 위해 빠른 주기(20 Hz)로 계산한다.
- **Local costmap**
  - 로봇을 중심으로 하는 작은 사각형(rolling window) 형태의 지도이다.
  - 로봇 Frame 기준이다.
  - Local Planner가 장애물 회피 경로와 명령을 만드는 데 사용한다.

### 5.5 Trajectory
- 시간에 따라 로봇이 움직인 경로이다.
- 종류: `/plan`, `/transformed_global_plan`, `/optimal_trajectory`

### 5.6 Look-ahead
- 경로는 이산화된 직선의 경로(점은 way_point)이지만, 로봇의 실제 움직임은 연속적이다. 그래서 **멀리 있는 점을 바라보며** 움직인다.
- **Look-ahead 과정**
  1. 로봇의 위치 파악: 경로 상 어디에 있는지, 가장 가까운 way_point를 유클리드 거리로 찾는다.
  2. Look-ahead point 설정: 거리 기반 목표점
  3. Look-ahead point 좌표를 로봇 Frame으로 변환
  4. 곡률 계산
  5. 바퀴 속도 계산 및 전달
- **Look-ahead distance 조정:** 거리를 어떻게 정하느냐에 따라 주행이 달라진다.
- **single look-ahead의 문제점과 해결책:** 거리 단축, 방향 검사, adaptive look-ahead

### 5.7 제어 알고리즘

| 알고리즘 | 특징 |
| :--- | :--- |
| **DWA / DWB** (DWA 기반) | 현재 위치에서 특정 시간 동안 갈 수 있는 모든 경로를 비교 |
| **TEB** | 조향 시스템에서 사용, 비선형 연산 |
| **MPPI** | 예측 제어 + 확률적 시뮬레이션 (아래) |

- **MPPI (Model Predictive Path Integral)**
  - 비선형 수학 방정식을 계산하지 않는다.
  - 수많은 가상 시나리오를 시뮬레이션한다.
  - 비용(critic)이 낮은 시나리오에 큰 비중을 두고 가중 평균한다.
  - GPU나 CPU 멀티스레딩이 필요하다.
  - **MPPI Critic:** 시나리오를 평가하는 기준으로, 각각 가중치(`cost_weight`)를 가진다. (실습 3의 MPPI 설정 표 참고)

#### 5.7.1 MPPI Critic 조합에 따른 차이

- MPPI는 후보 궤적마다 critic으로 비용을 계산하고, 비용이 낮은 후보를 더 많이 반영해 속도 명령을 정한다. `temperature`가 작을수록 가장 좋은 후보를 더 따른다.
- 계산한 속도 중 맨 앞의 값만 로봇에 보내고, 0.05초 뒤 다음 제어 주기에 처음부터 다시 계산한다.
- critic 하나만 바꿔서 해결되는 경우는 드물고, 서로 반대로 당기는 critic을 같이 봐야 한다.

**Critic별 역할** (`cost_weight`는 실습 3의 설정값)

| Critic | 하는 일 | weight |
| :--- | :--- | :---: |
| PathAlignCritic | 경로를 따라 이동하지는 않고, 전역 경로와 나란한 궤적을 유지 | 14.0 |
| PathFollowCritic | 경로를 따라 앞으로 나아가도록 유도 | 5.0 |
| PathAngleCritic | 경로와의 각도 차이가 클수록 비용을 높여 급커브를 돕는다 | 2.0 |
| PreferForwardCritic | 후진 궤적의 비용을 높여 후진을 줄임 | 5.0 |
| GoalCritic | 목표 근처에서 목표 위치로 가까워지게 함 | 5.0 |
| GoalAngleCritic | 목표 근처에서 로봇 방향을 목표 자세에 맞춤 | 3.0 |
| CostCritic | 장애물이나 충돌 위험이 큰 영역을 지나는 궤적의 비용을 높임 | 3.81 |
| ConstraintCritic | 속도·가속도 한계를 넘는 궤적의 비용을 높임 | 4.0 |

**weight는 서로 비교해서 본다**
- 한 critic의 weight만 올리면 그 기준이 다른 기준보다 우선한다.
- 어느 쪽을 올릴지는 어떤 critic과 부딪히는지로 정한다.

**목표에 가까워지면 담당이 바뀐다**
- 경로 계열 critic(PathAlign, PathFollow, PathAngle, PreferForward)은 목표에 가까워지면 고려를 멈추고, 그 뒤는 goal critic이 맡는다.
- 이번 설정에서는 PathFollow가 목표 1.4 m, 나머지 세 개가 0.5 m 안에서 멈춘다.
- CostCritic은 평소 장애물 가까운 경로의 비용을 높이지만, 목표 근처(`near_goal_distance`)에서는 이 비용을 적용하지 않아 목표 자세로 부드럽게 들어가게 한다. 사용 값은 1.0 m이다.

**조합별 영향**

| 조합 | 영향 |
| :--- | :--- |
| PathAlign ↑ vs CostCritic | PathAlign weight가 너무 크면 동적 장애물을 피해 돌아가지 못한다. 경로가 벽 가까이 지나가면 벽과의 간격이 좁아진 채로 주행한다. |
| CostCritic ↑ vs 경로 계열 | 장애물 weight가 너무 높으면 비용이 있는 공간에 들어가지 못하고, PathFollow weight를 올리면 이를 줄일 수 있다. 좁은 문 앞에서 진행이 늦어지는 경우가 이에 해당한다. |
| PathAlign + PathFollow | Align은 경로와 나란하게만 만들고 전진은 Follow가 이끈다. Align만 높고 Follow가 약하면 경로 위에서 속도가 낮아질 수 있다. |
| PathAngle + PathAlign | PathAngle은 경로 방향으로 몸을 돌리게 한다. 약하면 코너에서 회전 반경이 커질 수 있다. |
| PreferForward ↑ | 후진 후보가 거의 없어져, 막다른 곳에서는 Behavior의 backup에 의존하게 된다. |
| Goal + GoalAngle | 목표에서 위치를 먼저 맞추고 방향을 맞춘다. GoalAngle이 너무 크면 도착 직전에 회전을 반복하고, 너무 작으면 방향이 틀어진 채 끝난다. |
| Constraint | 다른 critic이 급한 움직임을 원해도 속도·가속도 한계 안에서 움직이게 한다. |

**PathAlign이 꺼지는 경우**
- 전역 경로 중 막힌 부분의 비율이 `max_path_occupancy_ratio`(사용 값 0.05)를 넘으면 PathAlign은 고려되지 않는다.
- 경로 위에 장애물이 있을 때 경로를 고집하지 않고 돌아가게 하려는 용도이다.

**증상별 조정**

| 증상 | 조정 |
| :--- | :--- |
| 경로에서 벗어남 | PathAlign ↑ (우회 능력은 줄어듦) |
| 벽과의 간격이 좁음 | CostCritic ↑ 또는 PathAlign ↓ |
| 좁은 곳에서 진행이 늦음 | CostCritic ↓, PathFollow ↑ |
| 코너에서 회전 반경이 큼 | PathAngle ↑ |
| 목표에서 방향이 맞지 않음 | GoalAngle ↑ |
| 목표 직전에서 회전을 반복함 | GoalAngle ↓, goal checker 허용 오차 확인 |
| 직진 중 좌우로 흔들림 | `wz_std` ↓, `temperature` ↑ |

- 값은 한 번에 하나씩만 바꾸고, `visualize: true`로 RViz2의 후보 궤적을 비교한다.

### 5.8 Decision Making: FSM vs Behavior Tree

| 구분 | FSM | Behavior Tree |
| :---: | :--- | :--- |
| 구조 | 그래프 구조, 상태와 전이 | 트리 구조, Node로 구성 |
| 장점 | 단순한 흐름에 적합 | 다양한 조건과 예외 처리가 복잡하게 얽힌 경우에 적합 |
| 단점 | 상태와 조건 / 전이가 늘어날수록 복잡도가 기하급수적으로 증가 | - |

- **Behavior Tree**
  - **실행 노드(leaf)** 와 **제어 노드(Internal / Inner Node)** 로 구성된다.
  - 각 노드는 **success / failure / running** 상태를 반환한다.
  - **Tick** 단위로 평가하고 실행한다.

  | 제어 노드 | 설명 |
  | :--- | :--- |
  | Fallback (= Selector) | 자식을 차례로 실행해 하나가 성공하면 성공 |
  | Sequence | 자식을 차례로 실행해 모두 성공하면 성공 |
  | Parallel | 모든 child를 실행(순서 무관). 성공 수 ≥ Success Count이면 성공, 실패 수 ≥ Failure Count이면 실패, 둘 다 아니면 Running |
  | Reactive Fallback | 매 tick마다 모든 child를 다시 실행 |
  | Reactive Sequence | 매 tick마다 순차 노드를 다시 평가 |
  | Pipeline Sequence | 중단 없이 실행 |
  | Recovery Node | child를 2개로 제한. Main Action / Recovery Action |
  | Round Robin | Selector / Sequence와 비슷하지만, child가 Success / Failure를 반환하면 다음 tick에 다음 child를 실행 |

  | 구분 | 노드 |
  | :---: | :--- |
  | Composite | Selector (둘 중 하나 선택), Sequence (순차 실행), Parallel (전부 실행, count, 메모리 기반 X) |
  | Decorator | Inverter (child 결과를 반대로 바꿈), Loop, Repeater, Succeeder (항상 Success 반환), Failer (항상 Failure 반환) |

- **커스텀 Behavior Tree 적용:** `nav2_params.yaml`의 `bt_navigator`에 사용할 BT XML 파일 경로를 지정한다.
  ```yaml
  default_nav_to_pose_bt_xml: "$HOME/robot_navigation/colcon_ws/src/<패키지>/behavior_trees/edit/nav_to.xml"
  default_nav_through_poses_bt_xml: "$HOME/robot_navigation/colcon_ws/src/<패키지>/behavior_trees/edit/nav_thru.xml"
  ```

---

## 6. 필수 의존성 및 환경 설정 (Dependencies & Environment)

- **시뮬레이터 / 개발 환경:**
  - Ubuntu 24.04, ROS 2 Jazzy, Python 3, colcon
  - Gazebo (gz sim), RViz2
  - workspace: `~/robot_navigation/colcon_ws`
- **환경 변수:** `TURTLEBOT3_MODEL=burger`, `ROS_DOMAIN_ID`, `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` (자세한 설정은 20261205 README의 6장)
- **필수 라이브러리 및 패키지:**
  - Nav2: `navigation2`, `nav2_bringup`, `nav2_map_server`
  - 시뮬레이션: `turtlebot3_gazebo`, `ros_gz_sim`, `ros_gz_bridge`, `ros_gz_image`
  - 앞선 실습의 패키지: `6_gazebo`(월드 파일)
  - Ex 4 (Dijkstra / A*): Python 3와 Jupyter Notebook(또는 VS Code). 표준 라이브러리(`heapq`, `time`)만 사용하므로 추가 설치가 필요 없다.
  - 설치 명령
    ```bash
    sudo apt install ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-nav2-map-server
    ```

---

## 7. 제출 파일 구성 및 실행 방법 (File Structure & How to Run)

### 7.1 파일 구성
```text
20261206/
├── README.md
├── Dijkstra_AStar_practice.ipynb          # Ex 4
├── 9_navigation/                          # Ex 1
│   ├── launch/my_nav_world.launch.py
│   ├── launch/spawn_my_burger_edit.launch.py
│   ├── config/turtlebot3_burger_bridge.yaml
│   └── models/turtlebot3_burger/
├── 10_costmap/                            # Ex 3
│   ├── launch/nav_bringup_costmap.launch.py
│   └── config/nav2_params.yaml
├── map/                                   # Ex 2
│   ├── custom_world.pgm / .yaml
│   ├── world_map.pgm / .yaml
│   └── world_map01.pgm / .yaml
└── rviz2/                                 # Ex 2
    ├── test_map.rviz
    ├── particle_pos.rviz
    ├── costmap.rviz
    └── global_local_cost.rviz
```

### 7.2 실행 방법
1. 패키지를 workspace의 `src/`에 두고 빌드한다. (`9_navigation`은 `6_gazebo`의 월드를 쓰므로 함께 빌드)
   ```bash
   cd ~/robot_navigation/colcon_ws
   colcon build --packages-select 6_gazebo 9_navigation 10_costmap
   source install/setup.bash
   ```
2. **Ex 1 (시뮬레이션):**
   ```bash
   ros2 launch 9_navigation my_nav_world.launch.py
   ```
3. **Ex 3 (Nav2):** 시뮬레이션을 실행한 상태에서 다른 터미널에서 실행한다.
   ```bash
   ros2 launch 10_costmap nav_bringup_costmap.launch.py map:=<경로>/map/custom_world.yaml use_sim_time:=true autostart:=true
   ```
4. **Ex 2 (RViz2):**
   ```bash
   rviz2 -d <경로>/rviz2/costmap.rviz
   ```
   - Lifecycle 확인: `ros2 lifecycle get /bt_navigator`
   - Costmap 확인: RViz2에서 Add → By topic → `/global_costmap`, `/local_costmap`
5. **Ex 4 (Dijkstra / A*):** `Dijkstra_AStar_practice.ipynb`를 Jupyter Notebook 또는 VS Code에서 열고, 셀을 위에서부터 순서대로 실행한다. (ROS 2 환경이 필요 없다.)

---

## 8. 기타 참고 사항 (Notes & References)

- **주의 사항:**
  - 새 터미널을 열 때마다 `source install/setup.bash`가 필요하다. (`~/.bashrc`에 등록해 두었으면 생략 가능)
  - 시뮬레이션이 이상하면(로봇 실종·복제 등) `pkill -9 gz`, `pkill -9 gz_sim`, `pkill -9 ruby`로 프로세스를 정리한 뒤 다시 실행한다.
  - Nav2 실행 중에 `simple_oa_and_escape` 같은 다른 주행 노드를 함께 실행하면 `/cmd_vel`을 서로 덮어써 로봇이 임의로 움직인다.
  - `map:=`에 지정한 지도의 `origin`과 로봇의 시작 위치(−2.0, −0.5)가 맞아야 AMCL이 초기 위치를 맞출 수 있다.
