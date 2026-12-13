# [Final Project] 로봇 자율주행: 고수준 판단 및 저수준 제어

- **학과:** 컴퓨터공학부 (컴퓨터공학전공)
- **학번:** 202235357
- **이름:** 현경훈
- **제출일:** 2026-12-13

---

## 목차

| 번호 | 내용 | 시연 영상 |
| :---: | :--- | :--- |
| 1 | 프로젝트 #1: LiDAR 장애물 회피 자동차 (Arduino, ESP32) | `docs/videos/project1.mp4` |
| 2 | `3_lidar` 탈출 기능을 포함한 FSM 장애물 회피 + `custom_world` 맵핑 | `docs/videos/obstacle_avoider_mapping.mp4` |
| 3 | `narrow_world` 동서남북 방 자율주행 (Costmap, MPPI 튜닝) | `docs/videos/costmap_and_mppi.mp4` |
| 4 | 프로젝트 #2: Behavior Tree Recovery 개선 | `docs/videos/project2.mp4` |
| 5 | 실제 로봇 하드웨어 맵핑과 자율주행 (ROS2 + ESP32 micro-ROS) | `docs/videos/final_project.mp4` |

---

## 1. 최종 프로젝트 개요

Gazebo 시뮬레이션에서 완성한 자율주행 파이프라인(SLAM, AMCL, Nav2)을 실제 로봇에 적용한다.
시뮬레이션에서는 Gazebo 플러그인이 `/scan`, `/odom`, TF를 만들어 주었지만, 실제 로봇에서는 이 데이터를 센서와 MCU에서 직접 만들어야 한다.

| Nav2 가 필요로 하는 데이터 | Gazebo 에서 | 실제 로봇에서 (본 프로젝트) |
| :--- | :--- | :--- |
| `/scan` | LiDAR 플러그인 → `ros_gz_bridge` | LiDAR → ESP32 `lidar_task`(UART) → micro-ROS |
| `/odom`, TF `odom → base_footprint` | DiffDrive 플러그인 | 엔코더 4개 → ESP32 ISR → `/encoder_counts` → PC `odom_dynamic_tf` |
| TF `base_footprint → base_link → base_scan` | `robot_state_publisher`(TurtleBot3 URDF) | `robot_state_publisher`(`pcb_robot.urdf`) |
| `/cmd_vel` → 바퀴 회전 | DiffDrive 플러그인 | micro-ROS → ESP32 `motor_task` → PWM |
| TF `map → odom` | SLAM Toolbox / AMCL | SLAM Toolbox / AMCL (동일) |

![ROS2-MCU 파이프라인](docs/images/ros2_mcu_pipeline.png)

### 1.1 TF 트리

```text
map ──(SLAM Toolbox / AMCL)──▶ odom ──(odom_dynamic_tf)──▶ base_footprint
                                                            └─(URDF)─▶ base_link (z 0.0325)
                                                                        ├─▶ base_scan (x 0.064, z 0.0642)
                                                                        └─▶ wheel_fl / fr / rl / rr_link
```

- `pcb_robot.urdf` 의 모든 joint 는 `fixed` 이므로 `/joint_states` 없이 `robot_state_publisher` 만으로 static TF 가 발행된다.
- URDF 트리의 루트가 `base_footprint` 이므로 odom 노드는 `odom → base_footprint` 를 발행한다. (`odom → base_link` 를 발행하면 `base_link` 의 부모가 두 개가 되어 TF 트리가 깨진다.)
- 엔코더 odom 은 미끄러짐으로 누적 오차가 생기고, SLAM / AMCL 이 스캔 매칭으로 `map → odom` 을 보정해 전역 위치를 바로잡는다.

### 1.2 Odometry 계산 (`odom_dynamic_tf.py`)

| 값 | 크기 | 근거 |
| :--- | :---: | :--- |
| 바퀴 반지름 `r` | 0.0325 m | URDF 바퀴 collision cylinder |
| 좌우 바퀴 간격 `W` | 0.145 m | URDF `wheel_*_joint` y = ±0.0725 |
| 엔코더 분해능 | 8332 count/rev | 2083 pulse × 4 (쿼드러처 디코딩) |
| count 당 이동거리 | 0.0245 mm | 2π · 0.0325 / 8332 |

```text
d_left   = (ΔFL + ΔRL) / 2 · m_per_count
d_right  = (ΔFR + ΔRR) / 2 · m_per_count
d_center = (d_left + d_right) / 2
d_theta  = (d_right − d_left) / W
x += d_center · cos(θ + d_theta / 2)
y += d_center · sin(θ + d_theta / 2)
θ += d_theta
```

- 4륜 스키드 스티어 로봇은 회전할 때 바퀴가 옆으로 미끄러지므로, 기하학적 간격(0.145 m)과 실제 회전에 맞는 **유효 간격 `W_eff`** 가 다르다. 제자리 360° 회전 실험으로 `W_eff = W × (odom 회전각 / 360°)` 를 구해 launch 인자 `wheel_separation` 으로 넣는다.
- ESP32 가 재부팅되면 count 가 0 으로 돌아가므로, 한 번에 `max_delta_counts`(2000) 이상 변하면 그 변화는 버린다.

### 1.3 MCU 펌웨어 (`main.cpp`) RTOS 구성

| 구성 | 우선순위 | 주기 | 역할 |
| :--- | :---: | :---: | :--- |
| `encoder_isr` | 인터럽트 | A/B 핀 변화마다 | 4바퀴 count 증감 (같은 ISR 을 공유하고 인자로 바퀴 구분) |
| `lidar_task` | 7 | 계속 | UART2(230400 baud) 패킷 파싱 → `working[360]`, 한 바퀴 완료 시 `ready[360]` 로 복사 |
| `motor_task` | 6 | 20 ms | 목표 속도 → 좌우 PWM, 1 s 동안 `/cmd_vel` 이 없으면 정지 |
| `micro_ros_task` | 5 | 50 ms 타이머 | `/cmd_vel` 구독, `/encoder_counts`·`/scan` 발행 |

- **엔코더를 ISR 로 처리한 이유:** 0.3 m/s 에서 count 가 약 80 μs 마다 바뀐다. 10 ms 주기로 읽으면 중간 상태를 놓쳐 쿼드러처 방향 판단이 틀린다.
- **LiDAR 를 가장 높은 우선순위 Task 로 분리한 이유:** UART 수신 버퍼(2048 B)는 230400 baud 에서 약 90 ms 분량이다. 네트워크 지연으로 micro-ROS 가 멈춰도 버퍼가 넘치지 않게 한다.
- **이중 버퍼(`working` / `ready`) + mutex:** publish 중에 값이 덮어써지면 한 메시지에 이전 바퀴와 이번 바퀴가 섞여 스캔이 찢어진다.
- **모터 Task 분리:** 콜백은 목표 속도만 기록하고, 타임아웃 정지는 네트워크와 무관하게 `motor_task` 가 보장한다.
- **LiDAR 각도 변환:** 이 LiDAR 는 정면이 180°, 각도가 시계 방향으로 증가한다. ROS `LaserScan` 규칙(정면 0°, 반시계 증가)에 맞게 `ROS 각도 = 180 − LiDAR 각도 (mod 360)` 로 변환하고, 측정 없음(0)은 `inf` 로 보낸다.
- **시간 동기화:** `rmw_uros_sync_session()` 으로 PC 시각과 맞춘 뒤 `header.stamp` 를 채운다. 부팅 후 시간을 그대로 쓰면 TF 를 찾지 못해 SLAM 이 모든 스캔을 버린다.

| 토픽 | 타입 | 방향 | 내용 |
| :--- | :--- | :---: | :--- |
| `/scan` | `sensor_msgs/LaserScan` | MCU → PC | `frame_id` `base_scan`, 360점, m |
| `/encoder_counts` | `std_msgs/Int32MultiArray` | MCU → PC | `[FL, FR, RL, RR]` 누적 count, 20 Hz |
| `/cmd_vel` | `geometry_msgs/Twist` | PC → MCU | Nav2 MPPI 출력 |

---

## 2. 프로젝트 #1: LiDAR 장애물 회피 자동차

![프로젝트 1 알고리즘](docs/images/project1.png)

- ESP32 + LiDAR(UART2 RX GPIO16) + DC 모터 4개. `Lidar` 클래스(47바이트 패킷 파싱)와 `MotorController` 클래스로 분리했다.
- 100 ms 마다 전방 ±30° 최소 거리로 판단하며 `MOVE` / `TURN` / `ESCAPE` 상태로 동작한다.
  - `MOVE`: 정면 거리 > 150 mm 이면 전진, 이하이면 좌우 평균 거리가 큰 쪽으로 `TURN`
  - `TURN`: 정면 거리 > 200 mm(임계값 + 여유 50 mm)이면 `MOVE`, 5 s 지나도 해결되지 않으면 `ESCAPE`
  - `ESCAPE`: 후진 후 정면 거리 > 300 mm 이면 크게 회전하고 `MOVE`

시연 영상: [`docs/videos/project1.mp4`](docs/videos/project1.mp4)

---

## 3. `3_lidar` FSM 장애물 회피와 `custom_world` 맵핑

![FSM 다이어그램](docs/images/fsm_diagram.png)

| 상태 | 출력 | 전이 |
| :--- | :--- | :--- |
| `MOVE` | 0.2 m/s 전진 | `front_min ≤ 0.25 m` → `TURN` (좌우 평균거리가 큰 쪽, 목표 yaw ±30°) |
| `TURN` | 0.5 rad/s 제자리 회전 | 목표 yaw 도달(오차 < 0.05 rad) → `MOVE` / 마지막 직진 후 5 s 초과 → `ESCAPE` |
| `ESCAPE` | 0.2 m/s 후진 | `front_min > 0.5 m` → 목표 yaw ±60° 로 `TURN` |

- **`turn_dir` 유지:** 막힌 상태에서는 회전 방향을 바꾸지 않고, 직진에 성공해야 초기화한다. 코너에서 좌우로 진동하며 갇히는 것을 막는다.
- **`turn_start_time` = 마지막 직진 시각:** `MOVE ↔ TURN` 이 반복되어도 시간이 누적되어 5 s 후 `ESCAPE` 로 넘어간다.
- **히스테리시스:** 탈출 임계값(0.5 m)과 회전각(60°)을 진입 값(0.25 m, 30°)보다 크게 두어 같은 자리에서 반복되지 않게 한다.
- **한계와 개선:** `ESCAPE` 는 후방 거리를 확인하지 않고 시간 제한도 없어, 뒤에도 벽이 있으면 계속 후진 명령을 낸다. 후방 ±30° 거리 검사와 `ESCAPE` 타임아웃을 추가할 수 있다.

시연 영상: [`docs/videos/obstacle_avoider_mapping.mp4`](docs/videos/obstacle_avoider_mapping.mp4) (결과 지도: `colcon_ws/map/custom_map.*`)

---

## 4. `narrow_world` 자율주행: Costmap 과 MPPI 튜닝

`narrow_map` 에서 측정한 가장 좁은 통로 폭은 약 0.7 ~ 0.8 m 이다 (통로 중앙에서 벽까지 약 0.35 m).

### 4.1 Costmap

```text
cost = 252 · exp(−cost_scaling_factor · (장애물까지 거리 − robot_radius))   (inflation_radius 안쪽)
robot_radius 안쪽 = 253 (inscribed, 로봇 중심이 오면 충돌)
```

| | global costmap | local costmap |
| :--- | :--- | :--- |
| 사용처 | planner (NavFn): 어디로 갈지 | MPPI controller: 지금 어떻게 움직일지 |
| 목적 | 경로를 통로 **중앙**으로 끌어오기 | 좁은 곳을 실제로 **통과**하기 |
| 경사 | 완만하게 (`cost_scaling_factor` 작게) | 가파르게 (`cost_scaling_factor` 크게) |

> TODO: 최종 적용 값과 튜닝 전후 RViz 캡처
>
> | 파라미터 | 기존 | 최종 | 이유 |
> | :--- | :---: | :---: | :--- |
> | global `robot_radius` | 0.5 | | 0.5 > 통로 반폭 0.35 → 문 전체가 inscribed 가 되어 경로 생성 실패 |
> | global `inflation_radius` / `cost_scaling_factor` | 0.7 / 3.0 | | |
> | local `robot_radius` | 0.22 | | |
> | local `inflation_radius` / `cost_scaling_factor` | 0.7 / 3.0 | | |

### 4.2 MPPI critic 조합

| critic | 가중치 | 역할 |
| :--- | :---: | :--- |
| PathAlign | 14.0 | 계획된 경로에 붙기 |
| PathFollow | 5.0 | 경로를 따라 전진 (목표 1.4 m 밖에서만) |
| PreferForward | 5.0 | 후진 억제 |
| Goal / GoalAngle | 5.0 / 3.0 | 목표 위치·방향 (1.4 m / 0.5 m 안에서만) |
| Cost | 3.81 | costmap 비용 회피 |
| PathAngle | 2.0 | 경로 방향 바라보기 |

- **PathAlign(14) vs Cost(3.81):** 로봇이 global 경로에 강하게 붙으므로 global 경로의 질이 곧 주행 안전성이다. global inflation 이 경로를 통로 중앙으로 밀어내야 한다. 경로 위에 새 장애물이 5% 넘게 올라오면(`max_path_occupancy_ratio`) PathAlign 이 꺼지고 Cost 가 주도한다.
- **Path 계열 → Goal 계열 넘겨주기:** `threshold_to_consider` 로 멀리서는 경로 추종, 가까이서는 목표 위치·방향 맞추기로 역할이 넘어간다.
- **PreferForward + `vx_min < 0`:** 후진은 허용하되 벌점을 주어, 방 안쪽 목표에서 빠져나올 때만 후진한다.

> TODO: 변경한 MPPI 값과 주행 비교

시연 영상: [`docs/videos/costmap_and_mppi.mp4`](docs/videos/costmap_and_mppi.mp4)

---

## 5. 프로젝트 #2: Behavior Tree

![수정한 BT](docs/images/project2.png)

원본 `navigate_to_pose_w_replanning_and_recovery.xml` 은 복구 동작(ClearCostmap / Spin / Wait / BackUp)에 **위치를 다시 찾는 노드가 없어**, AMCL 위치 추정이 틀린 상태에서는 같은 실패가 반복된다. 복구 파트 `RoundRobin` 을 두 개의 Sequence 로 교체했다.

| 묶음 | 대상 상황 | 동작 순서 |
| :--- | :--- | :--- |
| `AvoidObstacles` | 장애물에 막힘 | local·global costmap clear → `BackUp` 0.30 m (0.15 m/s) |
| `Relocalization` | 위치 추정 실패 | `ReinitializeGlobalLocalization` → `Spin` 6.28 rad → `Wait` 1.5 s → local·global costmap clear |

- **전역 재초기화 + 360° 회전:** AMCL 은 `update_min_a`(0.2 rad) 이상 회전해야 갱신된다. 입자를 지도 전체에 다시 뿌리고 360° 회전(약 31회 갱신)으로 수렴시킨다.
- **costmap clear 를 재위치 이후에 배치:** 틀린 위치에서 쌓인 장애물 흔적을 올바른 위치가 정해진 뒤 지운다.
- **한계:** 원인을 구분하지 않고 번갈아 실행하므로, 위치가 정확한데 장애물만 있는 경우에도 재초기화가 실행될 수 있다. `IsPathValid`, `IsStuck` 같은 Condition 노드로 원인별 분기를 만들 수 있다.

시연 영상: [`docs/videos/project2.mp4`](docs/videos/project2.mp4)

---

## 6. 실제 로봇 하드웨어 자율주행

- 로봇: ESP32 PCB, 4륜 스키드 스티어 (DC 모터 + 엔코더 4개), LiDAR, MPU6050 (미사용)
- 실제 로봇용 `nav2_params.yaml` 변경

| 파라미터 | 값 | 이유 |
| :--- | :---: | :--- |
| local / global `robot_radius` | 0.15 | 바퀴 포함 외곽 ±0.115 × ±0.086 m → 외접원 √(0.115² + 0.086²) ≈ 0.144 m |
| MPPI `vx_max` | 0.3 | `main.cpp` `MAX_LINEAR` 와 일치. 크면 MPPI 의 예측 궤적과 실제가 달라진다 |
| MPPI `wz_max` | 1.0 | `main.cpp` `MAX_ANGULAR` 와 일치 |
| `default_nav_to_pose_bt_xml` | `$(env HOME)/robot_navigation/colcon_ws/behavior_trees/nav_to.xml` | 프로젝트 #2 BT |

> TODO: 유효 바퀴 간격 `W_eff` 측정값, 맵핑 결과(`final_map`), 자율주행 결과

시연 영상: [`docs/videos/final_project.mp4`](docs/videos/final_project.mp4)

---

## 7. 실행 방법

### 7.1 필수 의존성
- Ubuntu 24.04, ROS 2 Jazzy
- `nav2_bringup`, `slam_toolbox`, `robot_state_publisher`, `tf2_ros`, `rviz2`
- `micro_ros_agent` (micro-ROS 워크스페이스에서 빌드)
- ESP-IDF v5.5 + `micro_ros_espidf_component` (`idf_component.yml`)
- (시뮬레이션) Gazebo Harmonic, `turtlebot3_gazebo` / (선택) Groot2

### 7.2 파일 배치

```bash
git clone https://github.com/HyeonGyeongHoon/Robotics-202235357.git
SRC=Robotics-202235357/Final_Project/robot_navigation

mkdir -p ~/robot_navigation/colcon_ws/src ~/robot_navigation/firmware ~/robot_navigation/scripts

# ROS2 패키지
cp -r $SRC/colcon_ws/src/final_project ~/robot_navigation/colcon_ws/src/

# BT, 지도, RViz 설정 (코드에서 이 위치를 사용한다)
cp -r $SRC/colcon_ws/behavior_trees ~/robot_navigation/colcon_ws/   # nav2_params.yaml 의 BT 경로
cp -r $SRC/colcon_ws/map            ~/robot_navigation/colcon_ws/   # full_navigation 의 map 기본값
cp -r $SRC/colcon_ws/rviz           ~/robot_navigation/colcon_ws/   # full_navigation 의 rviz 기본값

# 펌웨어, 스크립트
cp -r $SRC/firmware/esp32 ~/robot_navigation/firmware/
cp $SRC/scripts/* ~/robot_navigation/scripts/ && chmod +x ~/robot_navigation/scripts/*
```

### 7.3 펌웨어 빌드와 업로드

```bash
idfsh
cd ~/robot_navigation/firmware/esp32
idf.py menuconfig        # micro-ROS Settings: Wi-Fi SSID/PW, Agent IP (PC IP), Port 8888
idf.py build
idf.py -p /dev/ttyUSB0 flash monitor
```

### 7.4 ROS2 패키지 빌드

```bash
cd ~/robot_navigation/colcon_ws
colcon build --packages-select final_project
source install/setup.bash
```

### 7.5 실행 (단일 명령)

```bash
# (1) 맵핑: SLAM Toolbox. teleop 으로 주행하며 지도를 만든다
ros2 launch final_project full_navigation.launch.py slam:=True
ros2 run teleop_twist_keyboard teleop_twist_keyboard
ros2 run nav2_map_server map_saver_cli -f ~/robot_navigation/colcon_ws/map/final_map

# (2) 자율주행: 저장된 지도 + AMCL + Nav2. RViz 에서 2D Pose Estimate → Nav2 Goal
ros2 launch final_project full_navigation.launch.py

# 옵션
#   map:=<지도 yaml 경로>   rviz_config:=<rviz 경로>
#   wheel_separation:=<W_eff>   use_agent:=false (Agent 를 따로 실행할 때)
```

`full_navigation.launch.py` 가 실행하는 것: `micro_ros_agent`(UDP 8888), `pcb_robot_state_publisher`, `odom_dynamic_tf`, `nav_bringup_final`(SLAM 또는 AMCL + Nav2), `rviz2 -d final_config.rviz`

### 7.6 점검

```bash
ros2 topic hz /scan /encoder_counts /odom
ros2 run tf2_tools view_frames            # map → odom → base_footprint → base_link → base_scan
```

- 로봇을 손으로 앞으로 밀 때 `/encoder_counts` 4개가 모두 증가해야 한다. 아니면 `main.cpp` 의 해당 바퀴 `sign` 을 바꾼다.
- 로봇 왼쪽에 손을 대면 RViz 에서 스캔 점이 왼쪽에 찍혀야 한다.

---

## 8. 제출 파일 구성

```text
Final_Project/
├── docs/
│   ├── images/        project1.png, project2.png, fsm_diagram.png, ros2_mcu_pipeline.png
│   ├── videos/        project1.mp4, obstacle_avoider_mapping.mp4, costmap_and_mppi.mp4, project2.mp4, final_project.mp4
│   └── *.pdf          발표 자료
├── robot_navigation/
│   ├── colcon_ws/
│   │   ├── src/final_project/
│   │   │   ├── config/nav2_params.yaml
│   │   │   ├── final_project/odom_dynamic_tf.py
│   │   │   ├── launch/full_navigation.launch.py, nav_bringup_final.launch.py, pcb_robot_state_publisher.launch.py
│   │   │   ├── urdf/pcb_robot.urdf
│   │   │   ├── worlds/custom_world.world, narrow_world.world   (보관용, setup.py 미포함)
│   │   │   └── package.xml, setup.py, setup.cfg, resource/, test/
│   │   ├── behavior_trees/nav_to.xml
│   │   ├── map/custom_map.*, narrow_map.*, final_map.*
│   │   └── rviz/final_config.rviz
│   ├── firmware/esp32/  main/(main.cpp, CMakeLists.txt, ...), CMakeLists.txt, dependencies.lock, sdkconfig
│   └── scripts/         arduino-ide, groot2, idfsh
└── README.md
```

| 파일 | 설명 |
| :--- | :--- |
| `odom_dynamic_tf.py` | `/encoder_counts` → `/odom` + TF `odom → base_footprint` (1.2 절) |
| `pcb_robot_state_publisher.launch.py` | `pcb_robot.urdf` → `robot_state_publisher` (static TF) |
| `nav_bringup_final.launch.py` | `nav2_bringup` 의 `bringup_launch.py` 기반, params 기본값만 `final_project/config/nav2_params.yaml` |
| `full_navigation.launch.py` | 위 노드들 + Agent + RViz 를 한 번에 실행 (7.5 절) |
| `main.cpp` | ESP32 펌웨어 (1.3 절) |

---

## 9. 기타 참고 사항
- `nav2_params.yaml` 은 실제 로봇 기준 값이다. `narrow_world` 시뮬레이션(TurtleBot3 Burger)은 4절의 값을 사용했다.
- `sdkconfig` 에는 Wi-Fi SSID/비밀번호와 Agent IP 가 들어 있으므로, 다른 환경에서는 `idf.py menuconfig` 로 바꿔야 한다.
- LaserScan 360점(약 1.5 KB)이 micro-ROS 전송 버퍼보다 크면 publish 가 실패할 수 있다. `ros2 topic hz /scan` 이 0 이면 각도 해상도를 2°(180점)로 줄이거나 micro-ROS 버퍼 설정을 늘린다.
