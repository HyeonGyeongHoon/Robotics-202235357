# 로봇 자율주행: 고수준 판단 및 저수준 제어

ROS 2 기반의 SLAM·자율주행(고수준 판단)과 MCU·RTOS 기반의 모터 제어(저수준 제어)를 학습하고, micro-ROS로 두 계층을 하나의 로봇에 연결해 본 Physical AI 실습 저장소입니다.

- **학과:** 컴퓨터공학부 (컴퓨터공학전공)
- **학번:** 202235357
- **이름:** 현경훈

---

## 바로가기

| 구분 | 주제 | 결과 | 시연 영상 |
| :--- | :--- | :--- | :---: |
| [Project 01](Project01/README.md) | LiDAR 장애물 회피 자동차 (ESP32) | 완료 | [영상](Project01/lidar_car_demo.mp4) |
| [Project 02](Project02/README.md) | Behavior Tree 수정으로 Nav2 Recovery 동작 개선 | 완료 | [영상](Project02/nav_to_demo.mp4) |
| [Final Project](Final_Project/README.md) | 시뮬레이션의 SLAM·Nav2 구성을 실제 로봇에 적용 | 펌웨어·통신·센서 점검까지 진행, 실제 로봇 자율주행은 미완 | - |

최종 발표 자료: [presentation.pdf](Final_Project/docs/presentation.pdf)

---

## 주차별 실습

| 날짜 | 주제 | 핵심 기술 |
| :---: | :--- | :--- |
| [11/14](20261114/README.md) | LED 점멸 제어 | Arduino (Tinkercad), GPIO |
| [11/15](20261115/README.md) | 디지털·아날로그 입출력, 서보모터 제어 | Arduino, ESP32, ADC, PWM |
| [11/21](20261121/README.md) | IMU·LiDAR·DC 모터, ROS 2 Pub/Sub 기초 | I2C, UART, H-브리지, rclpy |
| [11/22](20261122/README.md) | Launch 파일, 커스텀 인터페이스, Service 통신 | `.launch.py`, `.msg` / `.srv` |
| [11/28](20261128/README.md) | LiDAR 장애물 회피 (상태 머신) | Gazebo, RViz2, `LaserScan`, `Odometry` |
| [11/29](20261129/README.md) | TF 실습, SLAM·위치 추정 이론 | tf2, Particle Filter, AMCL |
| [12/05](20261205/README.md) | SLAM 맵핑, 센서 융합, 커스텀 설정 | SLAM Toolbox, EKF (`robot_localization`) |
| [12/06](20261206/README.md) | Navigation2, Costmap, 경로 계획 | AMCL, NavFn, MPPI, Dijkstra / A* |
| [12/12](20261212/) | Behavior Tree, micro-ROS 모터 제어 펌웨어 | Nav2 BT, ESP-IDF, FreeRTOS |

---

## 최종 프로젝트 구조

아래는 최종 프로젝트의 **목표 구성**입니다. 단계별 진행 결과는 [Final Project README](Final_Project/README.md)에 정리했습니다.

![ROS 2와 MCU 파이프라인](Final_Project/docs/images/ros2_mcu_pipeline.png)

- **PC (ROS 2 Jazzy):** SLAM Toolbox / AMCL, Nav2, 엔코더 기반 odometry
- **ESP32 (FreeRTOS, micro-ROS):** LiDAR 수신, 엔코더 인터럽트, 모터 PWM 제어
- **통신:** Wi-Fi(UDP)를 통한 `/scan`, `/encoder_counts`, `/cmd_vel`

---

## 개발 환경

| 분류 | 사용 도구 |
| :--- | :--- |
| OS / 미들웨어 | Ubuntu 24.04, ROS 2 Jazzy |
| 시뮬레이션·시각화 | Gazebo Harmonic, RViz2, Groot2 |
| 자율주행 | SLAM Toolbox, Navigation2, TurtleBot3 |
| 임베디드 | ESP32, Arduino IDE, ESP-IDF v5.5, micro-ROS |
| 언어 | Python, C / C++ |

---

## 저장소 구성

```text
Robotics-202235357/
├── 20261114/ ~ 20261212/   # 날짜별 실습 코드와 보고서
├── Project01/              # LiDAR 장애물 회피 자동차
├── Project02/              # Behavior Tree 개선
└── Final_Project/          # ROS 2 패키지, ESP32 펌웨어, 발표 자료
```

실행 방법과 의존성은 각 폴더의 README를 참고하세요.
