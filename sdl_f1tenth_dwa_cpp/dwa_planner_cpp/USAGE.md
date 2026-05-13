# DWA 플래너 사용 가이드 for F1TENTH

이 문서는 F1TENTH 시뮬레이션 환경에서 DWA(Dynamic Window Approach) 플래너를 사용하는 방법을 설명합니다.

## 빌드 방법

```bash
# 의존성 설치
sudo apt-get install -y ros-foxy-ackermann-msgs libyaml-cpp-dev libeigen3-dev

# ROS2 워크스페이스에 패키지 추가
cd ~/your_workspace/src
git clone https://github.com/your_username/dwa_planner_cpp.git

# 패키지 빌드
cd ~/your_workspace
colcon build --packages-select dwa_planner_cpp
source install/setup.bash
```

## 글로벌 경로 준비

DWA 플래너는 미리 생성된 글로벌 경로를 따라 주행하도록 설계되었습니다. 
numpy의 `.npy` 파일 형식으로 저장된 글로벌 경로를 준비해야 합니다.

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

## 실행 방법

### 1. F1TENTH 시뮬레이션 실행

먼저 F1TENTH 시뮬레이션을 실행합니다:

```bash
ros2 launch f1tenth_gym_ros bringup_launch.py
```

F1TENTH 시뮬레이션이 제대로 실행되면 다음 토픽이 활성화됩니다:
- `/pf/pose/odom` (현재 위치)
- `/scan` (라이다 데이터)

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

#### RViz2 설정 방법

1. RViz2 실행 후 왼쪽 하단의 "Add" 버튼을 클릭합니다.
2. "By topic" 탭에서 다음 항목을 추가합니다:
   - `/global_path` -> Path
   - `/dwa_trajectories` -> MarkerArray
   - `/obstacles` -> MarkerArray
3. Fixed Frame을 "map"으로 설정합니다.

## 파라미터 튜닝

성능 향상을 위해 `config/dwa_params.yaml` 파일에서 다음 파라미터들을 조정할 수 있습니다:

### 주요 파라미터

#### 로봇 파라미터
- **max_speed**: 최대 속도 (m/s)
- **min_speed**: 최소 속도 (m/s)
- **max_accel/max_decel**: 최대 가속도/감속도 (m/s²)
- **max_steer_angle**: 최대 조향각 (rad)
- **max_steer_angle_rate**: 최대 조향각 변화율 (rad/s)
- **wheelbase**: 휠베이스 (m)

#### DWA 알고리즘 파라미터
- **dt**: 시간 간격 (s)
- **predict_time**: 궤적 예측 시간 (s)
- **num_v_samples**: 속도 샘플 개수
- **num_w_samples**: 각속도 샘플 개수

#### 비용 가중치 파라미터
- **obstacle_weight**: 장애물 비용 가중치
- **heading_weight**: 방향 비용 가중치
- **path_weight**: 경로 비용 가중치
- **velocity_weight**: 속도 비용 가중치

#### 장애물 회피 파라미터
- **robot_radius**: 충돌 체크를 위한 로봇 반경 (m)
- **safety_dist**: 장애물로부터의 안전 거리 (m)

### 파라미터 튜닝 팁

1. **장애물 회피 강화**:
   - `obstacle_weight` 값을 높여 장애물 회피에 더 높은 우선순위 부여
   - `safety_dist` 값을 높여 장애물과의 최소 거리 확보

2. **경로 추종 강화**:
   - `path_weight`, `heading_weight` 값을 높여 경로 추종에 더 높은 우선순위 부여

3. **속도 제어 개선**:
   - `velocity_weight` 값을 조정하여 속도 프로파일 변경
   - 좁은 구간에서는 `max_speed` 값을 낮춰 안전성 확보

4. **궤적 계획 세밀도 향상**:
   - `num_v_samples`, `num_w_samples` 값을 높여 더 많은 후보 궤적 생성
   - `predict_time` 값을 조정하여 예측 범위 변경

파라미터를 수정한 후에는 패키지를 다시 빌드해야 합니다.

## 장애물 회피 작동 방식

DWA 알고리즘은 차량의 동역학적 제약 조건 내에서 최적의 속도와 조향각을 선택하여 장애물을 회피합니다:

1. **동적 윈도우 계산**: 현재 속도에서 가능한 속도와 조향각 범위 계산
2. **궤적 생성**: 샘플링된 속도와 조향각 쌍에 대해 후보 궤적 생성
3. **비용 계산**: 각 궤적에 대해 다음 비용 요소 계산
   - 장애물 비용: 궤적과 장애물 간의 최소 거리
   - 경로 비용: 궤적과 전역 경로 간의 거리
   - 방향 비용: 궤적과 전역 경로의 방향 일치도
   - 속도 비용: 최대 속도에 대한 현재 속도의 비율
4. **최적 궤적 선택**: 가중치가 적용된 총 비용이 최소인 궤적 선택
5. **제어 입력 적용**: 선택된 궤적에 해당하는 속도와 조향각 명령 전송

라이다 데이터 처리 과정은 다음과 같습니다:
1. 유효한 라이다 측정값 필터링
2. 극좌표 데이터를 직교좌표로 변환
3. 각 후보 궤적의 모든 포인트에 대해 충돌 검사 수행

## ROS 토픽

### 구독하는 토픽
- `/pf/pose/odom` (nav_msgs/Odometry): 차량 현재 위치 및 속도

### 발행하는 토픽
- `/drive` (ackermann_msgs/AckermannDriveStamped): 차량 제어 명령
- `/global_path` (nav_msgs/Path): 전역 경로
- `/dwa_trajectories` (visualization_msgs/MarkerArray): DWA 후보 궤적
