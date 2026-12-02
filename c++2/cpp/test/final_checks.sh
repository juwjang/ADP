#!/usr/bin/env bash
set -eo pipefail
cmake --build /tmp/adp-phase2-sanitize --target control_core_tests escape_parity node_parity -j4 > /tmp/adp-final-san-build.log 2>&1
ASAN_OPTIONS=detect_leaks=1 UBSAN_OPTIONS=halt_on_error=1 ctest --test-dir /tmp/adp-phase2-sanitize -R 'B.ControlCore|B.NodeParity|B.EscapeAdditionalEdges|B.StrictComparator' --output-on-failure > /tmp/adp-final-san.log 2>&1
bash /work/c++2/cpp/test/build_acceptance_ros.sh > /tmp/adp-final-ros.log 2>&1
sha256sum /tmp/adp-acceptance-ros-install/adp_mppi_racer/lib/adp_mppi_racer/mppi_racer_cpp > /tmp/adp-final-binary.sha256
bash /work/c++2/cpp/test/run_load.sh
