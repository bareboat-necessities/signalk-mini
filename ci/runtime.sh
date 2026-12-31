#!/usr/bin/env bash
set -euo pipefail
profile=$1
build=build-$profile
mkdir -p "$build/reports"
reports=$PWD/$build/reports
cmake --preset "$profile" -DSIGNALK_MINI_CLIENT=ON -DFETCHCONTENT_SOURCE_DIR_ARDUINOJSON="${JSON_SOURCE:-$PWD/build-json}"
tests=(test_bbn_selection test_bbn_edges test_instrument_selection test_fix_replay test_navigation_snapshot test_navigation_peers test_ais_replay
       test_snapshot_handoff test_signalk_mini_tcp_integration test_gpsd_runtime
       test_signalk_slow_client test_websocket_codec test_nmea_multipart test_ubx_parser
       test_model_store_perf test_signalk_mini_websocket_integration)
case "$profile" in
  strict|address-undefined)
    cmake --build "$build" -j3
    ;;
  thread|memcheck)
    cmake --build "$build" -j3 --target test_signalk_client "${tests[@]}"
    ;;
  *) exit 2 ;;
esac
cd "$build"
case "$profile" in
  address-undefined)
    ldd test_snapshot_handoff | grep libasan
    ldd test_snapshot_handoff | grep libubsan
    export ASAN_OPTIONS=detect_leaks=1:halt_on_error=1:detect_stack_use_after_return=1:strict_string_checks=1:symbolize=1
    export UBSAN_OPTIONS=print_stacktrace=1:halt_on_error=1
    ;;
  thread)
    ldd test_snapshot_handoff | grep libtsan
    export TSAN_OPTIONS=halt_on_error=1
    ;;
  memcheck)
    for test in "${tests[@]}"; do
      timeout -k 5 180 valgrind --tool=memcheck --leak-check=full --show-leak-kinds=all \
        --errors-for-leak-kinds=definite,indirect --track-origins=yes --error-exitcode=97 \
        --log-file="reports/$test.log" "./$test"
      grep 'ERROR SUMMARY: 0 errors' "reports/$test.log"
    done
    cat >client-memcheck <<'EOF'
#!/usr/bin/env bash
exec valgrind --tool=memcheck --leak-check=full --errors-for-leak-kinds=definite,indirect \
  --error-exitcode=97 --log-file=reports/client-%p.log ./test_signalk_client "$@"
EOF
    chmod +x client-memcheck
    timeout 150 python3 ../tests/mock_signalk.py ./client-memcheck
    exit 0 ;;
esac
tests+=(test_signalk_client)
filter="^($(IFS='|'; echo "${tests[*]}"))$"
args=(--no-tests=error --output-on-failure --timeout 90 -j2)
if [[ $profile == thread ]]; then
    ctest "${args[@]}" -R "$filter" -V |& tee reports/thread.log
else
    ctest "${args[@]}" -V |& tee reports/suite.log
fi
if [[ ${EXTENDED:-false} == true ]]; then
    ctest "${args[@]}" -R "$filter" --repeat until-fail:10 -V |& tee reports/extended.log
fi
