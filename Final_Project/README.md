# [Final Project] 로봇 자율주행: 고수준 판단 및 저수준 제어

- **학과:** 컴퓨터공학부 (컴퓨터공학전공)
- **학번:** 202235357
- **이름:** 현경훈
- **제출일:** 2026-12-13

---

## 목차

| 번호 | 내용 | 진행 결과 | 시연 영상 |
| :---: | :--- | :--- | :--- |
| 1 | 프로젝트 #1: LiDAR 장애물 회피 자동차 | 완료 | `docs/videos/project1.mp4` |
| 2 | `3_lidar` FSM 장애물 회피 + `custom_world` 맵핑 | 코드 완료, 맵핑 실패 (3절) | 없음 |
| 3 | `narrow_world` 동서남북 방 자율주행 | Nav2 실행 단계에서 막힘 (4절) | 없음 |
| 4 | 프로젝트 #2: Behavior Tree | 완료 | `docs/videos/project2.mp4` |
| 5 | 실제 로봇 맵핑과 자율주행 | 펌웨어, 통신, 센서 점검까지 진행 (6절) | 없음 |

발표 자료: [`docs/presentation.pdf`](docs/presentation.pdf)

---

## 1. 최종 프로젝트 개요

시뮬레이션에서 사용한 SLAM, AMCL, Nav2 구성을 실제 로봇에 적용하는 것이 목표이다. Gazebo에서는 플러그인이 `/scan`, `/odom`, TF를 만들어 주지만, 실제 로봇에서는 센서와 ESP32에서 직접 만들어야 한다.

| 필요한 데이터 | Gazebo | 실제 로봇 |
| :--- | :--- | :--- |
| `/scan` | LiDAR 플러그인, `ros_gz_bridge` | LiDAR를 ESP32 `lidar_task`가 읽어 micro-ROS로 발행 |
| `/odom`, TF `odom → base_footprint` | DiffDrive 플러그인 | ESP32가 엔코더 count를 보내고 PC의 `odom_dynamic_tf`가 계산 |
| TF `base_footprint → base_link → base_scan` | `robot_state_publisher` (TurtleBot3) | `robot_state_publisher` (`pcb_robot.urdf`) |
| `/cmd_vel`로 바퀴 구동 | DiffDrive 플러그인 | ESP32 `motor_task`가 PWM 출력 |
| TF `map → odom` | SLAM Toolbox / AMCL | 동일 |

![ROS2-MCU 파이프라인](docs/images/ros2_mcu_pipeline.png)

### 1.1 TF 트리

```text
map ──(SLAM Toolbox / AMCL)──▶ odom ──(odom_dynamic_tf)──▶ base_footprint
                                                            └─(URDF)─▶ base_link (z 0.0325)
                                                                        ├─▶ base_scan (x 0.064, z 0.0642)
                                                                        └─▶ wheel_fl / fr / rl / rr_link
```

- `pcb_robot.urdf`의 joint는 모두 `fixed`라서 `/joint_states` 없이 `robot_state_publisher`만 실행하면 static TF가 나온다.
- URDF 트리의 맨 위가 `base_footprint`이므로 odom 노드는 `odom → base_footprint`를 발행한다. `odom → base_link`로 발행하면 `base_link`의 부모가 두 개가 되어 TF 트리가 깨진다.
- 엔코더 odom은 바퀴가 미끄러지면 오차가 쌓인다. 이 오차는 SLAM / AMCL이 `map → odom`을 조정해서 보정한다.

### 1.2 Odometry 계산 (`odom_dynamic_tf.py`)

| 값 | 크기 | 출처 |
| :--- | :---: | :--- |
| 바퀴 반지름 `r` | 0.0325 m | URDF 바퀴 collision |
| 좌우 바퀴 간격 `W` | 0.145 m | URDF `wheel_*_joint` y = ±0.0725 |
| 엔코더 분해능 | 8332 count/rev | 2083 pulse × 4 (쿼드러처) |
| count 당 이동거리 | 0.0245 mm | 2π × 0.0325 / 8332 |

```text
d_left   = (ΔFL + ΔRL) / 2 · m_per_count
d_right  = (ΔFR + ΔRR) / 2 · m_per_count
d_center = (d_left + d_right) / 2
d_theta  = (d_right − d_left) / W
x += d_center · cos(θ + d_theta / 2)
y += d_center · sin(θ + d_theta / 2)
θ += d_theta
```

- 4륜 스키드 스티어라서 회전할 때 바퀴가 옆으로 미끄러진다. 그래서 실제 회전에 맞는 간격(`W_eff`)은 0.145 m와 다르다. 제자리 360° 회전 실험으로 `W_eff = W × (odom 회전각 / 360°)`를 구해 `wheel_separation` 인자로 넣으면 된다. (측정은 못 했다)
- ESP32가 재부팅되면 count가 0으로 돌아간다. 한 번에 2000 count(`max_delta_counts`) 넘게 바뀌면 그 값은 버린다.
- 좌우 계산에 쓸 엔코더는 `left_wheels`, `right_wheels` 파라미터로 정한다. 실습 로봇은 RL 엔코더가 고장 나서(6.2절) `full_navigation.launch.py`에서 `left_wheels: [0]`으로 FL만 쓴다. 같은 쪽 앞뒤 바퀴는 같은 명령으로 돌기 때문에 하나만 써도 그쪽 이동거리는 구할 수 있다.

### 1.3 ESP32 펌웨어 (`main.cpp`)

| 구성 | 우선순위 | 주기 | 역할 |
| :--- | :---: | :---: | :--- |
| `encoder_isr` | 인터럽트 | 핀 변화마다 | 바퀴 4개 count 증감 (ISR 하나를 공유하고 인자로 바퀴 구분) |
| `lidar_task` | 7 | 계속 | UART2(230400 baud) 패킷 파싱, 한 바퀴가 모이면 `ready[360]`에 복사 |
| `motor_task` | 6 | 20 ms | 목표 속도를 좌우 PWM으로 출력, `/cmd_vel`이 1초 없으면 정지 |
| `micro_ros_task` | 5 | 50 ms | `/cmd_vel` 구독, `/encoder_counts`와 `/scan` 발행 |

- 엔코더는 0.3 m/s에서 약 80 μs마다 값이 바뀐다. 주기적으로 읽으면 중간 상태를 놓치기 때문에 인터럽트로 처리했다.
- UART 수신 버퍼(2048 B)는 230400 baud 기준 약 90 ms면 찬다. 네트워크가 늦어져도 LiDAR 데이터가 버려지지 않게 `lidar_task`를 따로 두고 우선순위를 가장 높게 했다.
- 스캔은 `working[]`에 채우고 한 바퀴가 끝나면 `ready[]`로 복사한다(mutex 사용). 보내는 도중에 값이 바뀌면 한 메시지에 두 바퀴 데이터가 섞이기 때문이다.
- `/cmd_vel` 콜백은 목표 속도만 저장하고, 실제 출력과 1초 타임아웃은 `motor_task`에서 한다. 통신이 끊겨도 로봇이 멈추게 하기 위해서이다.
- 이 LiDAR는 정면이 180°이고 각도가 시계 방향으로 커진다. ROS `LaserScan`(정면 0°, 반시계 방향)에 맞추려고 `ROS 각도 = 180 − LiDAR 각도 (mod 360)`으로 바꿨고, 측정값이 없는 0은 `inf`로 보낸다.
- `rmw_uros_sync_session()`으로 PC와 시간을 맞춘 다음 `header.stamp`를 넣는다. 부팅 후 시간을 그대로 쓰면 SLAM이 TF를 찾지 못해 스캔을 버린다.

| 토픽 | 타입 | 방향 | 내용 |
| :--- | :--- | :---: | :--- |
| `/scan` | `sensor_msgs/LaserScan` | MCU → PC | `frame_id` `base_scan`, 360점, m |
| `/encoder_counts` | `std_msgs/Int32MultiArray` | MCU → PC | `[FL, FR, RL, RR]` 누적 count, 20 Hz |
| `/cmd_vel` | `geometry_msgs/Twist` | PC → MCU | Nav2 MPPI 출력 |

---

## 2. 프로젝트 #1: LiDAR 장애물 회피 자동차

![프로젝트 1 알고리즘](docs/images/project1.png)

- ESP32, LiDAR(UART2 RX GPIO16), DC 모터 4개로 구성했다. LiDAR 패킷 파싱은 `Lidar` 클래스, 모터 제어는 `MotorController` 클래스로 나눴다.
- 100 ms마다 전방 ±30° 구간의 최소 거리로 상태를 정한다.
  - `MOVE`: 150 mm보다 멀면 전진, 가까우면 좌우 평균 거리가 큰 쪽으로 `TURN`
  - `TURN`: 200 mm보다 멀어지면 `MOVE`, 5초가 지나도 안 되면 `ESCAPE`
  - `ESCAPE`: 후진하다가 300 mm보다 멀어지면 크게 돌고 `MOVE`

시연 영상: [`docs/videos/project1.mp4`](docs/videos/project1.mp4)

---

## 3. `3_lidar` FSM 장애물 회피와 `custom_world` 맵핑

![FSM 다이어그램](docs/images/fsm_diagram.png)

| 상태 | 출력 | 전이 |
| :--- | :--- | :--- |
| `MOVE` | 0.2 m/s 전진 | `front_min ≤ 0.25 m`이면 `TURN` (좌우 평균거리가 큰 쪽으로 30°) |
| `TURN` | 0.5 rad/s 제자리 회전 | 목표 yaw에 도달하면 `MOVE`, 마지막 직진 후 5초가 지나면 `ESCAPE` |
| `ESCAPE` | 0.2 m/s 후진 | `front_min > 0.5 m`이면 60°로 `TURN` |

- `turn_dir`은 직진에 성공할 때만 초기화한다. 막혀 있는 동안 회전 방향이 바뀌지 않아서 코너에서 좌우로 왔다 갔다 하지 않는다.
- `turn_start_time`은 마지막으로 직진한 시각이다. `MOVE`와 `TURN`을 반복해도 시간이 계속 쌓이므로 5초 뒤 `ESCAPE`로 넘어간다.
- 빠져나올 때의 기준(0.5 m, 60°)을 들어갈 때(0.25 m, 30°)보다 크게 잡았다(히스테리시스). 같은 자리에서 상태가 반복되는 것을 막는다.
- 한계: `ESCAPE`는 뒤쪽 거리를 보지 않고 시간 제한도 없다. 뒤에도 벽이 있으면 계속 후진한다.

### 맵핑 결과: 실패

- `custom_world`에서 `simple_oa_and_escape`로 자동 주행하며 맵핑을 했는데, `ESCAPE`에서 후진하다가 뒤쪽 벽에 부딪혀서 주행이 이어지지 않았다. 그래서 지도를 완성하지 못했다.
- 위의 한계가 그대로 원인이다. `ESCAPE`는 `front_min > 0.5 m`가 될 때까지 뒤를 확인하지 않고 0.2 m/s로 후진만 한다.
- 고칠 방법: 후방 ±30° 거리가 가까우면 후진을 멈추고 회전으로 넘어가게 하고, `ESCAPE`에 시간 제한을 둔다.
- 시연 영상: 없음

---

## 4. `narrow_world` 자율주행

- `narrow_world`에서 Nav2를 띄우는 단계부터 `navigate_to_pose` action server를 쓸 수 없다는 오류가 나서 Goal을 보내지 못했다. Costmap, MPPI 튜닝은 진행하지 못했다.
- 이 오류는 `bt_navigator`가 활성화되지 않았을 때 나온다. 다음에 확인할 것:
  1. `bt_navigator` 로그에서 BT XML(`default_nav_to_pose_bt_xml`)을 읽지 못했는지
  2. `lifecycle_manager_navigation` 로그에서 어떤 노드가 configure / activate에 실패했는지
  3. `use_sim_time:=True`가 모든 노드에 들어갔는지, 초기 위치를 준 뒤 `map → odom` TF가 나오는지
- 시연 영상: 없음

---

## 5. 프로젝트 #2: Behavior Tree

![수정한 BT](docs/images/project2.png)

기본 BT(`navigate_to_pose_w_replanning_and_recovery.xml`)의 복구 동작(ClearCostmap, Spin, Wait, BackUp)에는 위치를 다시 찾는 노드가 없다. 그래서 AMCL 위치가 틀어지면 같은 실패를 반복한다. 복구 부분의 `RoundRobin`을 두 Sequence로 바꿨다.

| 묶음 | 상황 | 동작 순서 |
| :--- | :--- | :--- |
| `AvoidObstacles` | 장애물에 막힘 | local, global costmap clear 후 `BackUp` 0.30 m (0.15 m/s) |
| `Relocalization` | 위치 추정 실패 | `ReinitializeGlobalLocalization`, `Spin` 6.28 rad, `Wait` 1.5 s, local·global costmap clear |

- AMCL은 0.2 rad(`update_min_a`) 이상 돌아야 갱신된다. 입자를 지도 전체에 다시 뿌린 뒤 360° 돌면 약 31번 갱신되어 위치가 수렴한다.
- costmap clear는 위치를 다시 잡은 다음에 한다. 틀린 위치에서 쌓인 장애물 흔적을 지우기 위해서이다.
- 한계: 원인을 구분하지 않고 번갈아 실행하기 때문에, 위치는 맞고 장애물만 있을 때도 재초기화가 실행될 수 있다. `IsPathValid`, `IsStuck` 같은 Condition 노드로 나누면 개선할 수 있다.

시연 영상: [`docs/videos/project2.mp4`](docs/videos/project2.mp4)

---

## 6. 실제 로봇 하드웨어 자율주행

- 로봇: ESP32 PCB, 4륜 스키드 스티어(DC 모터, 엔코더 4개), LiDAR, MPU6050(사용 안 함)
- 실제 로봇에 맞춰 바꾼 `nav2_params.yaml` 값

| 파라미터 | 값 | 이유 |
| :--- | :---: | :--- |
| local / global `robot_radius` | 0.15 | 바퀴 포함 외곽 ±0.115 × ±0.086 m, 외접원 √(0.115² + 0.086²) ≈ 0.144 m |
| MPPI `vx_max` | 0.3 | `main.cpp`의 `MAX_LINEAR`와 맞춤. 다르면 MPPI가 예측한 궤적과 실제 움직임이 달라진다 |
| MPPI `wz_max` | 1.0 | `main.cpp`의 `MAX_ANGULAR`와 맞춤 |
| `default_nav_to_pose_bt_xml` | `$(env HOME)/robot_navigation/colcon_ws/behavior_trees/nav_to.xml` | 프로젝트 #2 BT |

### 6.1 진행 결과

| 단계 | 결과 |
| :--- | :--- |
| 펌웨어 빌드, 플래시 | 성공 |
| Wi-Fi 연결, micro-ROS 세션·노드·토픽 생성 | 성공 (Agent 재시작 후, 6.2절) |
| `/scan`, `/encoder_counts`, `/cmd_vel` 통신 | 성공 |
| 엔코더 점검 | FL, FR, RR 정상 / RL 고장. FL만 쓰도록 바꿈 |
| `W_eff` 측정 | 못 함 |
| SLAM 맵핑, AMCL + Nav2 자율주행 | 못 함, 영상 없음 |

### 6.2 문제 해결 기록

| 문제 | 증상 | 원인 | 해결 |
| :--- | :--- | :--- | :--- |
| micro-ROS 라이브러리 빌드 실패 | `libmicroros.a` 빌드 중 `micro_ros_src/install/include: No such file or directory` | 새 폴더에 `managed_components`가 없어서 micro-ROS를 처음부터 빌드하다가 실패 | 전에 빌드가 됐던 펌웨어 폴더에 `main.cpp`와 `main/CMakeLists.txt`만 바꿔 넣고 빌드 |
| `/cmd_vel` 구독 생성 실패 | 모니터에 `RCCHECK failed: rclc_subscription_init_default(...)`, 4초 정도 응답 없음 | Wi-Fi와 노드 생성은 됐으므로 Agent에 남은 이전 세션 문제로 봄 | Agent를 먼저 켜고 ESP32를 EN 버튼으로 리셋 |
| RL count가 0에서 안 변함, FL은 0~2 반복 | 바퀴를 밀어도 `/encoder_counts`가 안 올라감 | `motor_task`에 0.5초마다 핀 8개 레벨을 찍는 로그를 넣고 바퀴를 하나씩 돌려 봄. RL의 A, B가 변하지 않음 | 34, 35번을 뺀 엔코더 핀에 내부 풀업 적용. 이후 RL만 비정상이라 odom에서 RL 제외(`left_wheels: [0]`) |

시연 영상: 없음

---

## 7. 실행 방법

### 7.1 필수 의존성
- Ubuntu 24.04, ROS 2 Jazzy
- `nav2_bringup`, `slam_toolbox`, `robot_state_publisher`, `tf2_ros`, `rviz2`
- `micro_ros_agent` (micro-ROS 워크스페이스에서 빌드)
- ESP-IDF v5.5, `micro_ros_espidf_component` (`idf_component.yml`)
- (시뮬레이션) Gazebo Harmonic, `turtlebot3_gazebo` / (선택) Groot2

### 7.2 파일 배치

```bash
git clone https://github.com/HyeonGyeongHoon/Robotics-202235357.git
SRC=Robotics-202235357/Final_Project/robot_navigation

mkdir -p ~/robot_navigation/colcon_ws/src ~/robot_navigation/firmware ~/robot_navigation/scripts

# ROS2 패키지
cp -r $SRC/colcon_ws/src/final_project ~/robot_navigation/colcon_ws/src/

# BT, 지도, RViz 설정 (코드에서 이 경로를 사용)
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

`managed_components`가 없는 상태에서 빌드가 실패하면 6.2절 첫 번째 항목처럼 기존 펌웨어 폴더에서 빌드한다.

### 7.4 ROS2 패키지 빌드

```bash
cd ~/robot_navigation/colcon_ws
colcon build --packages-select final_project
source install/setup.bash
```

### 7.5 실행

```bash
# (1) 맵핑: SLAM Toolbox, teleop으로 주행
ros2 launch final_project full_navigation.launch.py slam:=True
ros2 run teleop_twist_keyboard teleop_twist_keyboard
ros2 run nav2_map_server map_saver_cli -f ~/robot_navigation/colcon_ws/map/final_map

# (2) 자율주행: 저장한 지도 + AMCL + Nav2. RViz에서 2D Pose Estimate 후 Nav2 Goal
ros2 launch final_project full_navigation.launch.py

# 옵션
#   map:=<지도 yaml 경로>   rviz_config:=<rviz 경로>
#   wheel_separation:=<W_eff>   use_agent:=false (Agent를 따로 실행할 때)
```

`full_navigation.launch.py`는 `micro_ros_agent`(UDP 8888), `pcb_robot_state_publisher`, `odom_dynamic_tf`, `nav_bringup_final`(SLAM 또는 AMCL + Nav2), `rviz2`를 함께 실행한다. ESP32는 Agent가 켜진 다음에 리셋한다.

### 7.6 점검

```bash
ros2 topic hz /scan /encoder_counts /odom
ros2 run tf2_tools view_frames            # map → odom → base_footprint → base_link → base_scan
```

- 로봇을 손으로 앞으로 밀면 `/encoder_counts`가 모두 올라가야 한다. 내려가는 바퀴가 있으면 `main.cpp`에서 그 바퀴의 `sign`을 바꾼다.
- 로봇 왼쪽에 손을 대면 RViz에서 스캔 점이 왼쪽에 보여야 한다.

---

## 8. 제출 파일 구성

```text
Final_Project/
├── docs/
│   ├── images/        project1.png, project2.png, fsm_diagram.png, ros2_mcu_pipeline.png
│   ├── videos/        project1.mp4, project2.mp4
│   └── presentation.pdf
├── robot_navigation/
│   ├── colcon_ws/
│   │   ├── src/final_project/
│   │   │   ├── config/nav2_params.yaml
│   │   │   ├── final_project/odom_dynamic_tf.py
│   │   │   ├── launch/full_navigation.launch.py, nav_bringup_final.launch.py, pcb_robot_state_publisher.launch.py
│   │   │   ├── urdf/pcb_robot.urdf
│   │   │   ├── worlds/custom_world.world, narrow_world.world   (보관용, setup.py에 없음)
│   │   │   └── package.xml, setup.py, setup.cfg, resource/, test/
│   │   ├── behavior_trees/nav_to.xml
│   │   ├── map/custom_map.*, narrow_map.*   (final_map은 맵핑을 못 해서 없음)
│   │   └── rviz/final_config.rviz
│   ├── firmware/esp32/  main/(main.cpp, CMakeLists.txt, ...), CMakeLists.txt, dependencies.lock, sdkconfig
│   └── scripts/         arduino-ide, groot2, idfsh
└── README.md
```

| 파일 | 설명 |
| :--- | :--- |
| `odom_dynamic_tf.py` | `/encoder_counts`로 `/odom`과 TF `odom → base_footprint` 발행 (1.2절) |
| `pcb_robot_state_publisher.launch.py` | `pcb_robot.urdf`를 `robot_state_publisher`로 발행 |
| `nav_bringup_final.launch.py` | `nav2_bringup`의 `bringup_launch.py` 기반, params 기본값만 `final_project/config/nav2_params.yaml` |
| `full_navigation.launch.py` | 위 노드들과 Agent, RViz를 한 번에 실행 (7.5절) |
| `main.cpp` | ESP32 펌웨어 (1.3절) |

---

## 9. 참고 사항
- `nav2_params.yaml`은 실제 로봇 기준 값이다.
- `sdkconfig`의 Wi-Fi SSID/비밀번호는 비워 두었다. 빌드 전에 `idf.py menuconfig`에서 Wi-Fi 정보와 Agent IP(PC IP)를 설정해야 한다.
- `scripts/idfsh`의 `source` 줄은 ESP-IDF activate 스크립트 경로가 PC마다 달라서 직접 지정해야 한다. (`find ~/.espressif -name 'activate_idf_v5.5.5.sh'`로 찾은 경로를 넣는다)
- LaserScan 360점(약 1.5 KB)이 micro-ROS 전송 버퍼보다 크면 publish가 안 될 수 있다. `ros2 topic hz /scan`이 0이면 해상도를 2°(180점)로 줄이거나 버퍼 설정을 늘린다.

---

## 10. 생성형 AI 활용 명시

생성형 AI(Anthropic Claude)를 개념 학습과 코드, 문서 초안 작성에 사용했다.

| 항목 | 직접 한 것 | Claude 도움 |
| :--- | :--- | :--- |
| 1. 프로젝트 #1 | 코드, 시연 영상 (이전 제출물) | 없음 |
| 2. FSM 장애물 회피 | `simple_oa_and_escape.py` 코드 (20261128 실습) | FSM 다이어그램 이미지, 설명 정리 |
| 3. narrow_world | Nav2 실행 시도 | 오류에서 확인할 순서 제시 |
| 4. Behavior Tree | BT 설계와 `nav_to.xml`, BT 경로 설정 수정, 시연 영상 | 적용 경로 점검 |
| 5. 실제 로봇 | 실습 PC 빌드·플래시, 하드웨어 점검, 엔코더 진단, `encoder_init()` 수정 적용 | `main.cpp` 통합 (수업 제공 샘플 기반), `odom_dynamic_tf.py`, launch 파일, 오류 원인 분석 |
| README | 내용 검토, 사실 확인 | 초안 작성 |
| 발표 자료 | 내용 검토, 시연 영상·강조 표시 추가 | 초안 작성 (README 기반) |

Claude가 작성한 코드는 설명을 듣고 질문에 답하면서 동작을 이해한 뒤 적용했다.
