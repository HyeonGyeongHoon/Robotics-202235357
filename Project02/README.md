# [Project02] Behavior Tree 수정을 통한 Nav2 자율주행 Recovery 동작 개선

- **학과:** 컴퓨터공학부 (컴퓨터공학전공)
- **학번:** 202235357
- **이름:** 현경훈
- **제출일:** 2026-12-11
- **수정일:** 2026-12-13

## 1. 프로젝트 수행 과정

### 1.1 프로젝트 목표
Nav2의 `bt_navigator`가 사용하는 Behavior Tree(`nav_to.xml`)를 수정하여, 자율주행이 **Localization 실패**(RViz2 Initial Pose를 잘못 지정한 경우) 또는 **장애물**(Gazebo `custom_world`에 추가한 장애물)로 막혔을 때 로봇이 적절한 Recovery 동작을 수행하고 주행을 재개하도록 한다.

### 1.2 원본 트리 분석 (`navigate_to_pose_w_replanning_and_recovery.xml`)
- 최상위 `RecoveryNode`(재시도 6회) 아래에 **주행 파트**(`PipelineSequence`: 경로 계산 → 경로 추종)와 **복구 파트**(`RoundRobin`)가 있다.
- 주행 파트의 `ComputePathToPose`, `FollowPath`에는 각각 자체 `RecoveryNode`(재시도 1회)가 있어, 에러 코드에 따라 코스트맵을 지우고 다시 시도한다.
- 복구 파트는 `ClearingActions` / `Spin(1.57)` / `Wait(5)` / `BackUp` 을 한 번에 하나씩 돌아가며 실행한다.
- **약점:** 로봇의 위치를 다시 찾는 노드가 없다. 코스트맵을 지우고 회전·대기·후진을 해도, 위치 추정(AMCL)이 틀린 상태라면 같은 실패가 반복된다.

### 1.3 설계 (수정 내용)
복구 파트(`RoundRobin`)를 **두 개의 Sequence 묶음**으로 교체하였다. `RoundRobin`이 호출될 때마다 한 묶음씩 번갈아 실행한다.

| 묶음 | 대상 상황 | 동작 순서 |
| :--- | :--- | :--- |
| `AvoidObstacles` | 장애물에 막힘 | local·global 코스트맵 clear → `BackUp` 0.30 m (0.15 m/s) |
| `Relocalization` | 위치 추정 실패 | `ReinitializeGlobalLocalization` → `Spin` 6.28 rad → `Wait` 1.5 s → local·global 코스트맵 clear |

복구 호출 순서(총 6회): AvoidObstacles → Relocalization → AvoidObstacles → Relocalization → AvoidObstacles → Relocalization.

### 1.4 설계 판단과 근거
- **전역 위치 재초기화 + 360° 회전:** AMCL은 로봇이 `update_min_a`(0.2 rad) 이상 움직여야 갱신된다. 틀린 방에 입자가 뭉쳐 있으면 제자리에서 스스로 복구되지 않으므로, 입자를 지도 전체에 다시 뿌리고(`ReinitializeGlobalLocalization`) 360° 회전(약 31회 갱신)시켜 주변 라이다 데이터로 입자를 수렴시킨다. 90° 회전(약 7회 갱신)은 수렴에 부족하다고 판단했다.
- **회전 후 `Wait` 1.5 s:** 마지막 갱신 결과가 반영되고 로봇이 완전히 멈춘 뒤 다음 단계로 넘어가기 위함이다.
- **코스트맵 clear를 위치 재설정 이후에 배치:** 틀린 위치에서 쌓인 잘못된 장애물 흔적을 올바른 위치 확정 뒤에 지우기 위함이다. 경로 계산은 global costmap을 사용하므로 local·global 둘 다 지운다.
- **원본의 `WouldAPlannerRecoveryHelp`/`WouldAControllerRecoveryHelp` 관문 Fallback 제거:** 관문이 복구를 일찍 중단시킬 수 있어 제거했다. 그 대신 에러 코드와 무관하게 복구가 실행된다.
- **`ReactiveFallback`/`GoalUpdated` 제거:** 새 목표 입력에 대한 반응성보다 정확한 위치 확보를 우선했다. 위험은 복구 중 새 목표를 바로 받지 못하고 중단이 느려지는 것이다.
- **장애물 묶음에서 `Wait`·`Spin` 제외:** Gazebo의 장애물이 정적이라 기다려도 사라지지 않는다고 가정하여 시간을 줄였다.

### 1.5 BT 해석
```text
MainTree
└─ RecoveryNode "NavigateRecovery" (retries = 6)
   ├─ [주행] PipelineSequence "NavigateWithReplanning"          ← 원본 그대로
   │    ├─ RateController(1Hz) → RecoveryNode(1): ComputePathToPose  | 실패 시 ClearEntireCostmap(global)
   │    └─ RecoveryNode(1): FollowPath                                | 실패 시 ClearEntireCostmap(local)
   └─ [복구] RoundRobin "RecoveryActions"                       ← 수정
        ├─ Sequence "AvoidObstacles":  ClearingActions → BackUp
        └─ Sequence "Relocalization":  ReinitializeGlobalLocalization → Spin(6.28) → Wait(1.5) → ClearingActions
```
동작 흐름: 주행 파트가 FAILURE → `RecoveryNode`가 복구 파트를 1회 실행(RoundRobin이 한 묶음 선택) → 성공하면 주행 파트를 다시 시도 → 최대 6회 복구 후에도 실패하면 `NavigateRecovery`가 FAILURE가 되어 `bt_navigator`가 목표를 중단하고 로봇이 정지한다. 묶음 안의 노드가 하나라도 FAILURE이면 그 Sequence가 FAILURE가 되고, `RoundRobin`이 같은 호출 안에서 다음 묶음을 실행한다.

**Groot2 캡처 (수정한 `nav_to.xml`):**

![수정한 Behavior Tree](images/bt_edit.png)

### 1.6 구현 결과
> **장애물 시나리오:** 지도에 없는 상자 장애물을 Gazebo에 추가하고 목표를 주었다. 로봇은 LiDAR로 감지한 장애물을 우회해 목표 부근에 도착했다. 시연에서는 `AvoidObstacles` 복구 동작이 실행되는 장면은 확인하지 못했다.
>
> **잘못된 Initial Pose 시나리오:** 로봇이 지도 오른쪽 위에 있는 상태에서 Initial Pose를 왼쪽 아래로 지정하고 목표를 주었다. 복구 과정에서 파티클이 지도 전체에 다시 뿌려졌고, 이후 실제 위치로 수렴했다. 로봇은 목표를 지정한 뒤 약 70초 후 목표 부근에 도착했다.

### 1.7 한계 및 개선 방향
- **원인을 구분하지 않고 번갈아 실행**한다. 장애물만 막은 상황(위치는 정확)에서도 복구 2, 4, 6번째 호출에서 `ReinitializeGlobalLocalization`이 실행되어, 입자가 비슷한 모양의 다른 방에 수렴하는 오위치 위험이 있다. → `IsPathValid`, `AreErrorCodesPresent`, `IsStuck` 같은 Condition 노드로 원인별 분기를 만드는 개선이 가능하다.
- 움직이는 장애물은 고려하지 않았다(`Wait` 없음).
- 장애물 묶음에는 방향 전환이 없어, 좁은 곳에서 끼었을 때 후진만으로 해결되지 않을 수 있다.
- ROS2 실행 환경에서 확인이 필요한 값: `ReinitializeGlobalLocalization`의 서비스 이름, `Spin`의 `time_allowance`(기본값 때문에 360° 회전이 시간 초과될 수 있음), `Wait` 1.5 s의 충분성.

---

## 2. 제출 파일 구성 및 실행 방법

### 2.1 디렉터리 구조
```text
Project02/
├── nav_to.xml                # 수정한 Behavior Tree
├── images/
│   └── bt_edit.png           # Groot2 캡처 이미지
├── README.md                 # 프로젝트 결과 보고서
└── nav_to_demo.mp4           # 프로젝트 시연 영상
```
> 패키지 폴더는 제출하지 않는다. 아래 2.3은 `nav_to.xml`을 실행하기 위해 ROS 워크스페이스에서 구성하는 방법이다.

### 2.2 필수 의존성
ROS 2, Nav2(`nav2_bringup`, `nav2_behavior_tree`), Gazebo, `turtlebot3` 시뮬레이션 패키지, RViz2, (선택) Groot2

### 2.3 실행 방법
1. 수업에서 사용한 `10_costmap` 패키지를 복사해 `11_bt` 패키지를 만들고, `package.xml`, `setup.py`의 패키지 이름을 `11_bt`로 바꾼다.
2. `11_bt/behavior_trees/edit/` 폴더를 만들어 제출한 `nav_to.xml`과 원본 `nav_thru.xml`을 넣는다. (`setup.py`는 `launch`, `config`만 설치하면 되며, BT XML은 아래 3번처럼 `src` 경로를 직접 지정하므로 `data_files`에 추가하지 않는다.)
3. `config/nav2_params.yaml`의 `bt_navigator` 항목에 아래 두 줄을 추가한다.
   ```yaml
   default_nav_to_pose_bt_xml: "<워크스페이스 절대경로>/src/11_bt/behavior_trees/edit/nav_to.xml"
   default_nav_through_poses_bt_xml: "<워크스페이스 절대경로>/src/11_bt/behavior_trees/edit/nav_thru.xml"
   ```
4. `launch/nav_bringup_bt.launch.py`는 `10_costmap`의 launch 파일에서 패키지 이름만 `11_bt`로 바꿔 사용한다. (`get_package_share_directory('10_costmap')`를 `'11_bt'`로 바꾸지 않으면 `10_costmap`의 yaml이 로드되어 수정한 BT가 적용되지 않는다.)
5. 빌드 후 실행한다.
   ```bash
   colcon build --packages-select 11_bt && source install/setup.bash
   ros2 launch 11_bt nav_bringup_bt.launch.py
   ```
6. RViz2에서 **일부러 틀린 Initial Pose**를 지정하거나, Gazebo `custom_world`에 장애물을 추가한 뒤 `Nav2 Goal`을 지정하여 Recovery 동작을 확인한다.

### 2.4 파일별 세부 설명
- **`nav_to.xml`:** 수정한 BT. 주행 파트는 원본과 동일하고 복구 `RoundRobin`만 `AvoidObstacles`/`Relocalization` 두 Sequence로 바꾸었다. blackboard 변수 이름(`{path}`, `{goal}`, `{spin_error_code}` 등)은 Nav2가 사용하므로 변경하지 않았다.
- **`nav2_params.yaml`(`global_costmap`):** `robot_radius`는 수업 설정(`10_costmap`)과 동일하게 0.5로 유지했다. (기본값 0.22 사용 시 좁은 통로로 우회하는 경로가 나와 장애물 시나리오에서 Recovery가 발동하지 않을 수 있다.)
- **`nav2_params.yaml`:** `bt_navigator`의 `default_nav_to_pose_bt_xml`을 수정한 `nav_to.xml`로 지정한다. 다른 파라미터(AMCL `update_min_a: 0.2`, `update_min_d: 0.25`, `behavior_server`의 회전·후진 속도 등)는 그대로이며 Recovery 시간 계산의 기준이 된다.
- **`nav_bringup_bt.launch.py`:** `10_costmap`의 launch 파일을 기반으로 패키지 이름만 바꾸었다. `get_package_share_directory('11_bt')`로 params를 찾고, `localization_launch.py`와 `navigation_launch.py`를 include하여 AMCL·Nav2를 함께 실행한다.
- **`setup.py`:** `10_costmap`과 동일하게 `launch`, `config` 폴더만 설치(`data_files`)하고 패키지 이름을 `11_bt`로 바꾼다. BT XML은 yaml에서 `src` 경로의 절대경로로 직접 읽으므로 설치 항목을 추가하지 않았다.
