#!/bin/bash
# install_final_demo.sh 설치·실행 검증은 주성호 담당
# ADP 17조 최종 데모 설치 스크립트. misys:forza_full 컨테이너 안에서 실행한다(root·sudo 가능).
#   bash install_final_demo.sh                      # 아래 ADP_COMMIT 커밋의 코드를 GitHub에서 받아 설치(인터넷 필요)
#   bash install_final_demo.sh --local /경로/ADP    # 이미 받아 둔 저장소 폴더로 설치(인터넷 불필요, 로컬 시험용)
# 여러 번 실행해도 된다: 이미 적용된 변경은 건너뛰고 다시 빌드만 한다.
# 하는 일
#   1) 저장소를 /home/misys/ADP 에 둔다(--local 이나 이 스크립트가 든 저장소가 있으면 그 위치를 링크, 없으면 ADP_COMMIT 을 받음)
#   2) race_stack 패치 7개 적용(final_demo/race_stack_changes, 내용은 README [변경 사항들])
#   3) berlin 맵이 없으면 복사(있으면 건드리지 않음)
#   4) race_stack 의 바뀐 패키지 빌드, 시뮬레이터 numba 캐시 준비(소스는 그대로)
#   5) MPPI 노드(C++, adp_mppi_racer)를 /home/misys/adp_ws 에 빌드
#   6) 실행 스크립트 /home/misys/run_final_demo.sh 설치와 점검
set -eo pipefail

# 설치할 코드의 커밋(전체 해시 하나로 고정): final_demo 패키지 내용의 마지막 커밋. 비우면 ADP_REPO_BRANCH 최신을 받고 경고한다.
ADP_COMMIT=${ADP_COMMIT:-a6430d102f67e632dde065c2d1dd1ef588a1a761}
REPO_URL=${ADP_REPO_URL:-https://github.com/juwjang/ADP.git}
REPO_BRANCH=${ADP_REPO_BRANCH:-main}

HOME_DIR=/home/misys
RS=$HOME_DIR/forza_ws/race_stack
ADP=$HOME_DIR/ADP
WS=$HOME_DIR/adp_ws
say() { echo "[설치] $*"; }

LOCAL=${ADP_LOCAL:-}
if [ "$1" = "--local" ]; then
  [ -n "$2" ] || { say "--local 다음에 저장소 폴더를 주세요"; exit 1; }
  LOCAL=$2
fi

# 1. 저장소 위치
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
if [ -n "$LOCAL" ]; then SRC=$(cd "$LOCAL" && pwd)
elif [ -d "$HERE/final_demo/race_stack_changes" ]; then SRC=$HERE
elif [ -d "$HERE/../final_demo/race_stack_changes" ]; then SRC=$(cd "$HERE/.." && pwd)
else SRC=""; fi
if [ -n "$SRC" ] && [ "$SRC" != "$ADP" ]; then
  if [ -e "$ADP" ] && [ ! -L "$ADP" ]; then mv "$ADP" "$ADP.bak_$(date +%s)"; fi
  ln -sfn "$SRC" "$ADP"
elif [ -z "$SRC" ]; then
  if [ -n "$ADP_COMMIT" ]; then
    if [ ! -d "$ADP/.git" ] || [ "$(git -C "$ADP" rev-parse HEAD 2>/dev/null)" != "$ADP_COMMIT" ]; then
      if [ -e "$ADP" ]; then mv "$ADP" "$ADP.bak_$(date +%s)"; fi
      say "저장소를 받는 중: $REPO_URL 커밋 $ADP_COMMIT"
      git init -q "$ADP"
      git -C "$ADP" remote add origin "$REPO_URL"
      git -C "$ADP" fetch -q --depth 1 origin "$ADP_COMMIT"
      git -C "$ADP" checkout -q --detach FETCH_HEAD
    fi
  elif [ ! -d "$ADP/final_demo" ]; then
    say "경고: ADP_COMMIT 이 비어 있어 브랜치 $REPO_BRANCH 의 최신을 받습니다"
    git clone --depth 1 -b "$REPO_BRANCH" "$REPO_URL" "$ADP"
  fi
fi
PKG=$ADP/final_demo
[ -d "$PKG/race_stack_changes" ] || { say "final_demo 폴더를 찾지 못함: $PKG"; exit 1; }
say "저장소: $(readlink -f "$ADP") 커밋 $(git -C "$ADP" rev-parse --short HEAD 2>/dev/null || echo '(git 아님)')"

# 2. race_stack 패치
cd "$RS"
for d in "$PKG"/race_stack_changes/*.diff; do
  n=$(basename "$d")
  if patch -p1 -R --dry-run -s -f < "$d" >/dev/null 2>&1; then
    say "이미 적용됨: $n"
  elif patch -p1 -N --dry-run -s -f < "$d" >/dev/null 2>&1; then
    patch -p1 -N -s -f --no-backup-if-mismatch < "$d"
    say "적용: $n"
  else
    say "적용 실패: $n (race_stack 이 misys:forza_full 원본과 다름)"; exit 1
  fi
done

# 3. berlin 맵(race manager 가 읽는 원본 경로). 이미 있으면 그대로 둔다.
MAPS=$RS/stack_master/maps
if [ ! -f "$MAPS/berlin/berlin.yaml" ]; then
  mkdir -p "$MAPS/berlin" && cp -n "$PKG"/maps/berlin/* "$MAPS/berlin/"
  say "berlin 맵 복사"
fi

# 4. race_stack 빌드(바뀐 패키지만)
set +u
source /opt/ros/humble/setup.bash
source "$RS/install/setup.bash"
say "race_stack 빌드"
colcon build --packages-select perception perception_cpp state_estimation particle_filter \
  frenet_odom_republisher speed_scaler global_planner --cmake-args -DCMAKE_BUILD_TYPE=Release
source "$RS/install/setup.bash"

# 4-1. 시뮬레이터(f1tenth_gym)의 numba 캐시를 미리 만든다. 소스는 바꾸지 않는다.
#   장애물 레이캐스트 함수(ray_cast 등)는 처음 쓰일 때 컴파일되는데, 깨끗한 이미지의 첫 실행에서는 그 순간이
#   출발 직후라 시뮬이 약 3초 멈칫하고 PF가 무너져 벽에 부딪혔다(12/10 시험). 같은 함수를 같은 형식의 가짜 값으로
#   한 번 불러 캐시 파일(__pycache__)을 써 두면 주행 중에는 컴파일이 일어나지 않는다.
say "시뮬레이터 numba 캐시 준비"
python3 - <<'PYEOF'
import numpy as np
from f110_gym.envs.collision_models import get_vertices
from f110_gym.envs.laser_models import ray_cast
pose = np.append(np.zeros(2) + 0.27 * np.array([1.0, 0.0]), 0.0)
scan = np.full((1080, ), 10.0)
angles = np.linspace(-2.35, 2.35, 1080)
vertices = get_vertices(np.array([2.0, 0.0, 0.0]), 0.5, 0.5)
ray_cast(pose, scan, angles, vertices)
print('numba warm-up done')
PYEOF

# 5. MPPI 노드 빌드
mkdir -p "$WS" && cd "$WS"
say "MPPI 노드 빌드"
colcon build --base-paths "$ADP/c++2/ros/adp_mppi_racer" \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -DADP_A_SOURCE="$ADP/c++1/cpp"

# 6. 실행 스크립트와 점검
install -m 755 "$PKG/run_final_demo.sh" "$HOME_DIR/run_final_demo.sh"
if [ "$(id -u)" = 0 ]; then chown -R 1000:1000 "$WS" "$RS/build" "$RS/install" "$RS/log" "$HOME_DIR/run_final_demo.sh" "$RS/base_system/f110_simulator/f1tenth_gym/gym/f110_gym" 2>/dev/null || true; fi
source "$WS/install/setup.bash"
ok=1
[ -x "$WS/install/adp_mppi_racer/lib/adp_mppi_racer/mppi_racer_cpp" ] || { say "점검 실패: mppi_racer_cpp 없음"; ok=0; }
[ -f "$MAPS/berlin/berlin.yaml" ] || { say "점검 실패: berlin 맵 없음"; ok=0; }
[ -f "$PKG/config/st82_params.yaml" ] || { say "점검 실패: 설정 파일 없음"; ok=0; }
[ -f "$PKG/raceline/global_waypoints.json" ] || { say "점검 실패: 레이스라인 없음"; ok=0; }
[ $ok = 1 ] || exit 1
say "완료. 실행: bash $HOME_DIR/run_final_demo.sh <장애물 수> [seed]"
