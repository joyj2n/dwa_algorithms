# 빌드 및 실행 방법

## 패키지 빌드하기

1. Cython 모듈 빌드:
```bash
cd ~/sdl_f1tenth_dwa_ws/src/dwa_planner
pip3 install cython numpy
python3 setup_cython.py build_ext --inplace
```

2. ROS2 패키지 빌드:
```bash
cd ~/sdl_f1tenth_dwa_ws
colcon build --symlink-install --packages-select dwa_planner
source install/setup.bash
```

## 실행 순서

F1TENTH 시뮬레이션 또는 실제 차량에서는 다음 순서로 실행합니다:

1. F1TENTH 기본 스택 실행:
```bash
ros2 launch f1tenth_stack bringup_launch.py
```

2. 로컬라이제이션을 위한 Particle Filter 실행:
```bash
ros2 launch particle_filter particle_filter.py
```

3. DWA 플래너 실행:
```bash
ros2 launch dwa_planner dwa_planner.py
```

## RViz2에서 시각화

RViz2를 실행하여 DWA 생성 트래젝토리 및 결과를 시각화합니다:
```bash
ros2 run rviz2 rviz2
```

RViz2에서 다음 토픽 표시:
- `/global_path` (Path)
- `/dwa_trajectories` (MarkerArray)
- `/current_goal` (Marker)
- `/scan` (LaserScan)
- `/odom` (Odometry)

Fixed Frame을 `map`으로 설정하세요.

## 문제 해결

1. **Cython 모듈 빌드 실패 시**:
   - Python 구현 버전으로 대체됩니다 (성능은 떨어지지만 동작은 보장됨)
   - 명시적으로 Python 구현 사용: `ros2 launch dwa_planner dwa_planner.py use_cython_dwa:=false`

2. **TF 관련 오류 발생 시**:
   - Particle filter가 제대로 실행되고 있는지 확인
   - `ros2 topic list`로 `/map`, `/odom` 등 필요한 토픽이 발행되고 있는지 확인

3. **글로벌 경로 파일 부재 시**:
   - 경로 파일이 없는 경우, 자동으로 원형 샘플 경로가 생성됩니다
   - 커스텀 경로는 `install/dwa_planner/share/dwa_planner/paths/` 디렉토리에 `.npy` 형식으로 저장

4. **성능 문제 발생 시**:
   - `dwa_predict_time` 값 줄이기 (예: 2.0 → 1.0)
   - `dwa_dt` 값 늘리기 (예: 0.1 → 0.2)
   - `controller_freq` 값 줄이기 (예: 10.0 → 5.0)