#!/usr/bin/env bash
set -eo pipefail
base=/home/misys/shared_dir/adp-joint-20261201
out=${OUT:?set OUT to a fresh evidence directory}
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 NUMBA_CACHE_DIR="$out/numba"
mkdir -p "$out"
n=$1
test ! -e "$out/release$n"
a="$base/a$n/c++1/cpp"
b="$base/b$n/c++2/cpp"
flags=(-DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_COMPILER=/usr/bin/g++ -DCMAKE_CXX_STANDARD=17 "-DCMAKE_CXX_FLAGS_RELEASE=-O3 -DNDEBUG -fno-fast-math -ffp-contract=off" -DCMAKE_EXPORT_COMPILE_COMMANDS=ON "-DADP_A_SOURCE=$a")
cmake -S "$b" -B "$out/release$n" "${flags[@]}"
cmake --build "$out/release$n" --parallel "${JOBS:-3}"
ctest --test-dir "$out/release$n" -N > "$out/registered$n.log"
ctest --test-dir "$out/release$n" -j3 --output-on-failure | tee "$out/ctest$n.log"
cp "$out/release$n/Testing/Temporary/LastTest.log" "$out/ctest$n-detail.log"
if [[ $n == 2 ]]; then
  ctest --test-dir "$out/release2" -R '^B[.]' -V | tee "$out/b-only.log"
  "$out/release2/control_core_tests" --gtest_filter=Control.H3MalformedResponseMatrixKeepsStopLatched | tee "$out/h3.log"
fi
cmake -S "$base/b2/c++2/cpp/test/trace_build" -B "$out/trace$n" "${flags[@]}" "-DB_SOURCE=$b" "-DPHASE2=$([[ $n == 2 ]] && echo ON || echo OFF)"
cmake --build "$out/trace$n" --parallel "${JOBS:-3}"
