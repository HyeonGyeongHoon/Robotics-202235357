# [Project01] LiDAR를 활용한 장애물 회피 자동차 제작

- **학과:** 컴퓨터공학부 (컴퓨터공학전공)
- **학번:** 202235357
- **이름:** 현경훈
- **제출일:** 2026-11-27
- **수정일:** 2026-11-29

## 1. 프로젝트 수행 과정
- **프로젝트 목표:** UART로 들어오는 LiDAR 패킷을 객체로 파싱하기 위해 별도 클래스로 분리, Lidar 객체를 불러오고 거리값을 메인 실행 코드로 불러와서 LiDAR와 장애물 간의 간격을 확인한다. 자동차 구동을 위한 4개의 DC 모터를 제어하기 위해 별도 클래스로 분리, MotorController 객체를 불러오고 간격 값을 기반으로 장애물 회피를 수행한다. 자동차는 전방 좌우 30° 구간의 최소 거리를 구하여 판단하고, 상태를 기반으로 동작을 수행한다.
- **환경 / 회로 구성:**
    - 보드 : ESP32 연결, LiDAR의 TX → ESP32 `GPIO16` (UART2 RX), GND 공통 연결

    | 모터 | IN1 | IN2 |
    | :---: | :---: | :---: |
    | Front Right (FR) | GPIO26 | GPIO25 |
    | Front Left (FL) | GPIO19 | GPIO27 |
    | Rear Right (RR) | GPIO23 | GPIO12 |
    | Rear Left (RL) | GPIO0 | GPIO15 |

  > 모터 전원은 ESP32와 별도 전원(배터리)을 쓰고, 드라이버, ESP32의 GND를 공통으로 연결한다.
- **코드 구현 및 디버깅:**
    - **Lidar.h**
        - `class Lidar` 선언
        - `uint8_t _packet[47]` : private 변수
        - `uint16_t readUInt16(uint8_t low, uint8_t high)` : 1byte 패킷 2개를 하나의 2byte 패킷으로 변환 (`[low, high]`)
        - `bool FindHeader()` : Header 값을 찾기 위한 함수
        - `void updatePacket()` : 47개의 바이트 길이의 데이터를 읽기 위한 함수
        - `uint16_t distances[360]` : 0~360도 거리값을 저장하기 위한 배열, 메인 코드에서 접근하기 위해 public으로 설정
        - `void begin()` : 메인 코드에서 객체 생성 후 Serial2 초기화를 위한 함수
        - `void updateDistance()` : 메인 코드에서 `distances`배열을 갱신하기 위한 함수
    - **MotorController.h**
        - `class MotorController` 선언
        - `int _motorPins[8]` : 모터가 연결된 핀번호 배열
        - `begin()` : 메인 코드에서 객체 생성 후 출력 핀으로 설정 후 LOW 값으로 초기화 하기 위한 함수
        - `forward()` : 전진
        - `backward()` : 후진
        - `stop()` : 정지
        - `turnLeft()` : 좌회전
        - `turnRight()` : 우회전
    - **lidar_car.ino**
        - `#include "Lidar.h"`, `#include "MotorController.h"` : 구현한 LiDAR 거리 측정 클래스 및 DC 모터 제어 클래스 호출
        - **알고리즘**

            ![LiDAR 장애물 회피 알고리즘](images/algorithm.png)

            - 상태를 `MOVE`, `TURN`, `ESCAPE` 세 가지로 나누어 관리한다.
            - 100ms마다 LiDAR 전방 좌우 30° 구간의 최소 거리 `d_F`를 구하여 판단한다.
            - `MOVE`: 정면 거리가 임계값(150mm)보다 크면 전진하고, 이하이면 정지한다. 이때 좌우 평균 거리를 비교해 더 트인 쪽을 회전 방향으로 정하고 `TURN`으로 전환한다.
            - `TURN`: 정해진 방향으로 회전하고, 정면 거리가 임계값에 여유값(50mm)을 더한 값(200mm)을 넘으면 `MOVE`로 복귀한다. 5초가 지나도 해결되지 않으면 `ESCAPE`로 전환한다.
            - `ESCAPE`: 후진한 뒤 정면 거리가 300mm를 넘으면 크게 회전하고 `MOVE`로 복귀한다.

---

## 2. 제출 파일 구성 및 실행 방법

### 2.1 디렉터리 구조
```text
├── lidar_car/
│   └── Lidar.h                       # LiDAR 거리 측정 클래스
│   └── MotorController.h             # DC 모터 제어 클래스
│   └── lidar_car.ino                 # 프로젝트 수행 메인 코드
├── images/
│   └── algorithm.png                 # 알고리즘 캡처 이미지
├── README.md                         # 프로젝트 결과 보고서
└── lidar_car_demo.mp4                # 프로젝트 시연 영상
```

### 2.2 실행 방법
1. Arduino IDE에서 해당 `.ino` 파일을 열고 보드를 `WeMos D1 R32`, 포트를 ESP32가 연결된 포트로 선택한다. (Arduino IDE는 스케치 폴더 이름과 `.ino` 파일 이름이 같아야 한다.)
2. 회로를 구성한 뒤 업로드한다.