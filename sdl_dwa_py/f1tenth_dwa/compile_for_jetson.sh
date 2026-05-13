#!/bin/bash

# Compile optimized DWA implementation for Jetson Orin Nano (ARM64)
# This script should be run on the Jetson device directly

echo "F1TENTH 실시간 DWA 컨트롤러 최적화 컴파일 (Jetson Orin Nano 용)"
echo "=============================================================="

# 필요한 패키지 확인
MISSING_PKGS=""

# Python 패키지 확인
for PKG in numpy numba cython; do
    if ! python3 -c "import $PKG" &> /dev/null; then
        MISSING_PKGS="$MISSING_PKGS $PKG"
    fi
done

# 필요한 패키지 설치
if [ ! -z "$MISSING_PKGS" ]; then
    echo "필요한 패키지를 설치합니다: $MISSING_PKGS"
    pip3 install $MISSING_PKGS
fi

# 환경 변수 설정 - ARM Neon 및 최적화 플래그
export CFLAGS="-O3 -march=armv8.2-a -mcpu=cortex-a78 -mtune=cortex-a78 -ffast-math -funsafe-math-optimizations -ftree-vectorize"
export CXXFLAGS=$CFLAGS

# Numba 캐시 정리 (이전 컴파일의 영향을 제거)
echo "Numba 캐시를 정리합니다"
python3 -c "import numba; numba.cuda.close(); numba.pycc.cc._cleanup(); print('Numba cache cleaned')" || echo "Numba cache clean failed but continuing..."

# Cython 모듈 컴파일
echo "DWA 코어 모듈을 컴파일합니다..."
cd "$(dirname "$0")"

# 기존 빌드 디렉토리 정리
rm -rf build *.so dwa_algorithm/*.so

# Cython 컴파일
python3 setup.py build_ext --inplace

# 권한 설정
chmod +x dwa_controller_realtime_node.py

echo "컴파일 완료!"
echo "다음 명령으로 실행하세요:"
echo "python3 dwa_controller_realtime_node.py [경로 파일]"
echo "또는 ROS2 노드로 실행:"
echo "ros2 run f1tenth_dwa dwa_controller_realtime_node.py [경로 파일]" 