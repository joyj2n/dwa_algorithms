# DWA Planner for F1TENTH

이 패키지는 F1TENTH 시뮬레이션 환경에서 사용할 수 있는 DWA(Dynamic Window Approach) 경로 추종기를 C++로 구현한 코드입니다.

## 소개

Dynamic Window Approach(DWA)는 로봇 내비게이션에 널리 사용되는 지역 경로 계획 알고리즘입니다. 이 알고리즘은 로봇의 동역학적 제약 조건을 고려하여 속도 공간에서 최적의 제어 입력을 선택합니다.

이 구현에서는 F1TENTH 차량의 자전거 모델을 사용하여 DWA 알고리즘을 적용하고, 전역 경로를 따라 주행하면서 라이다 데이터를 활용해 장애물을 회피할 수 있도록 구현되었습니다.

## 주요 기능

- C++로 구현된 DWA 알고리즘
- YAML 파일을 통한 파라미터 튜닝
- NPY 파일에서 전역 경로 로드
- 라이다 데이터를 활용한 장애물 회피
- RViz2를 통한 경로, 궤적, 장애물 시각화
- F1TENTH 시뮬레이션과 통합
- 실시간 최적화를 위한 효율적인 구현

## 의존성

- ROS 2 Foxy 이상
- Eigen3
- YAML-CPP
- F1TENTH 시뮬레이션 환경

## 설치 방법

1. 의존성 설치
```bash
sudo apt-get install -y libeigen3-dev libyaml-cpp-dev ros-$ROS_DISTRO-ackermann-msgs ros-$ROS_DISTRO-visualization-msgs
```

2. ROS 2 개발 환경이 설정된 워크스페이스에서:
```bash
cd ~/your_workspace/src
git clone https://github.com/your_username/dwa_planner_cpp.git
cd ..
colcon build --packages-select dwa_planner_cpp
source install/setup.bash
```

## 사용법

### NPY 글로벌 경로 파일 준비

`paths` 폴더에 NPY 형식의 글로벌 경로 파일을 준비합니다. 각 경로 파일은 (N, 2) 형태의 NumPy 배열로, 각 행은 (x, y) 좌표를 나타냅니다.

```python
# 예시: Python에서 글로벌 경로 생성 및 저장
import numpy as np

# (x, y) 좌표의 배열 생성
path = np.array([
    [0.0, 0.0],
    [1.0, 0.0],
    [2.0, 0.0],
    # ... 더 많은 웨이포인트 ...
])

# .npy 파일로 저장
np.save('global_path.npy', path)
```

생성한 `.npy` 파일을 `dwa_planner_cpp/paths/` 디렉토리에 복사하거나, 절대 경로를 사용할 수 있습니다.

### 실행 방법

### 1. F1TENTH 시뮬레이션 실행

먼저 F1TENTH 시뮬레이션을 실행합니다:

```bash
ros2 launch f1tenth_gym_ros bringup_launch.py
```

### 2. DWA 플래너 실행

DWA 플래너를 실행합니다:

```bash
# 패키지 내 경로 사용
ros2 launch dwa_planner_cpp dwa_planner.launch.py path_file:=$(ros2 pkg prefix dwa_planner_cpp)/share/dwa_planner_cpp/paths/your_path.npy

# 또는 절대 경로 사용
ros2 launch dwa_planner_cpp dwa_planner.launch.py path_file:=/absolute/path/to/your/global_path.npy
```

### 3. RViz2로 시각화

시각화를 위해 RViz2를 별도로 실행합니다:

```bash
ros2 run rviz2 rviz2
```

RViz2에서 다음 토픽을 추가하여 시각화합니다:

- `/global_path` (nav_msgs/Path): 전역 경로
- `/dwa_trajectories` (visualization_msgs/MarkerArray): DWA가 생성한 후보 궤적 및 최적 궤적
- `/obstacles` (visualization_msgs/MarkerArray): 라이다로 감지된 장애물

## 파라미터 튜닝

성능 향상을 위해 `config/dwa_params.yaml` 파일에서 다음 파라미터들을 조정할 수 있습니다:

- **max_speed**: 최대 속도 (m/s)
- **min_speed**: 최소 속도 (m/s)
- **max_accel/max_decel**: 최대 가속도/감속도 (m/s²)
- **max_steer_angle**: 최대 조향각 (rad)
- **predict_time**: 궤적 예측 시간 (s)
- **num_v_samples/num_w_samples**: 속도/각속도 샘플 수
- **heading_weight/path_weight/velocity_weight/obstacle_weight**: 비용 가중치
- **robot_radius**: 충돌 체크를 위한 로봇 반경 (m)
- **safety_dist**: 장애물로부터의 안전 거리 (m)

파라미터를 수정한 후에는 패키지를 다시 빌드해야 합니다.

## ROS 토픽

### 구독하는 토픽
- `/pf/pose/odom` (nav_msgs/Odometry): 차량 현재 위치 및 속도
- `/scan` (sensor_msgs/LaserScan): 라이다 스캔 데이터

### 발행하는 토픽
- `/drive` (ackermann_msgs/AckermannDriveStamped): 차량 제어 명령
- `/global_path` (nav_msgs/Path): 전역 경로
- `/dwa_trajectories` (visualization_msgs/MarkerArray): DWA 후보 궤적
- `/obstacles` (visualization_msgs/MarkerArray): 감지된 장애물

## 장애물 회피 동작 방식

DWA 알고리즘은 라이다 데이터를 활용해 다음과 같은 방식으로 장애물을 회피합니다:

1. 라이다 스캔 데이터를 처리하여 차량 주변의 장애물 위치를 파악합니다.
2. 각 후보 궤적에 대해 장애물과의 충돌 가능성을 검사합니다.
3. 충돌 가능성이 있는 궤적에는 높은 비용을 부여합니다.
4. 장애물과의 거리가 가까울수록 비용이 높아지며, 최소 안전거리를 유지하도록 합니다.
5. 최종적으로 경로 추종과 장애물 회피를 모두 고려한 최적의 제어 입력을 선택합니다.

## 라이센스

MIT

## 참고 자료

- Fox, D., Burgard, W., & Thrun, S. (1997). The dynamic window approach to collision avoidance.
- F1TENTH Autonomous Racing: https://f1tenth.org 