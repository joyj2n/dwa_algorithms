# F1TENTH 실시간 DWA 컨트롤러

Jetson Orin Nano에 최적화된 실시간 Dynamic Window Approach (DWA) 구현

## 주요 기능

- 비트맵 기반 초고속 충돌 감지 (비트 연산 최적화)
- ARM 아키텍처 최적화 (Neon SIMD 지원)
- 비동기 멀티스레딩 계산으로 실시간 성능 보장
- 메모리 풀링 및 재사용으로 실시간 연산 최적화
- ROS2 통합 및 시각화 지원

## 빠른 시작 가이드

### 설치 및 컴파일

일반 PC에서:
```bash
pip install -r requirements.txt
python setup.py build_ext --inplace
```

Jetson Orin Nano에서:
```bash
chmod +x compile_for_jetson.sh
./compile_for_jetson.sh
```

### 실행 방법

1. 표준 DWA 컨트롤러 실행
```bash
python dwa_controller_node.py path_file.npy
```

2. 실시간 최적화 DWA 컨트롤러 실행
```bash
python dwa_controller_realtime_node.py path_file.npy
```

3. ROS2 환경에서 실행
```bash
# ROS2 워크스페이스에서
colcon build --packages-select f1tenth_dwa
source install/setup.bash
ros2 run f1tenth_dwa dwa_controller_realtime_node.py path_file.npy
```

### 성능 모니터링

실행 중 성능 지표를 확인하려면:
```bash
ros2 topic echo /dwa_stats
```

시각화는 RViz2에서 다음 토픽을 구독하여 확인:
- `/global_path`: 전역 경로
- `/trajectory`: DWA 궤적
- `/dwa_markers`: 차량 및 목표점 시각화

## 구현 설명

### 비트맵 기반 충돌 검사

- 메모리 효율적인 비트맵 그리드 사용
- 한 바이트당 8개 셀 표현으로 메모리 사용량 1/8로 감소
- 비트 연산을 통한 고속 충돌 감지

### Numba 가속 최적화

- JIT 컴파일을 통한 성능 향상
- 멀티코어 병렬 처리 지원 (prange)
- 캐시 재사용 최적화

### ARM 아키텍처 최적화

- Neon SIMD 벡터화 지원
- ARM Cortex-A78 코어 최적화 컴파일
- 메모리 정렬 및 캐시 최적화

### 실시간 성능 모니터링

- 계산 시간 측정 및 통계 수집
- ROS2 토픽을 통한 성능 지표 게시
- 비상 상황 감지 및 처리

## 주요 구성 요소

- `bitmap_collision.py`: 비트맵 기반 고효율 충돌 감지
- `realtime_dwa.py`: 실시간 최적화 DWA 알고리즘
- `dwa_controller_realtime_node.py`: ROS2 노드 구현
- `dwa_core.pyx`: Cython 최적화 코어 구현

## 성능 최적화 팁

1. **Grid 크기 조정**: 그리드 크기를 환경에 맞게 조정 (기본값: 0.05m)
2. **예측 시간 조정**: 속도에 따라 예측 시간을 동적으로 조정
3. **샘플링 밀도**: 속도/각속도 샘플링 분해능 조정으로 연산량 제어
4. **Numba 캐시 활성화**: Numba 함수의 `cache=True` 설정으로 재컴파일 방지
5. **SIMD 최적화 사용**: Jetson Orin Nano에서 Neon SIMD 사용 활성화

## 설정 파라미터

설정 파일 (`config/dwa_params.yaml`)에서 다음 파라미터를 조정할 수 있습니다:

```yaml
dwa:
  max_speed: 3.0          # 최대 속도 [m/s]
  min_speed: 0.0          # 최소 속도 [m/s]
  max_accel: 2.0          # 최대 가속도 [m/s^2]
  max_yawrate: 1.5        # 최대 각속도 [rad/s]
  max_dyawrate: 3.0       # 최대 각가속도 [rad/s^2]
  v_resolution: 0.1       # 속도 샘플링 해상도 [m/s]
  yawrate_resolution: 0.1 # 각속도 샘플링 해상도 [rad/s]
  dt: 0.1                 # 시간 간격 [s]
  predict_time: 2.0       # 예측 시간 [s]
  to_goal_cost_gain: 1.0  # 목표 비용 가중치
  speed_cost_gain: 1.0    # 속도 비용 가중치
  yaw_cost_gain: 1.0      # 회전 비용 가중치
```

## 라이센스

MIT 라이센스

## 문의

- 이재운 (jaewoon99@pusan.ac.kr)
- 이재원 (risiowon@pusan.ac.kr) 