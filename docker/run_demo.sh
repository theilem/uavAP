#!/usr/bin/env bash
# uavAP replication demo: (1) the upstream Catch2 unit tests, (2) the geofencing
# trajectory-estimation check (docker/geofencing/geofencing_demo.cpp).
# Prints "[demo] RESULT: PASS" only if both succeed.
set -uo pipefail
BLD=${UAVAP_BUILD_DIR:-/uavAP/bld}
WORK=$(mktemp -d)
trap 'rm -rf "$WORK"' EXIT

echo "[demo] 1/2 uavAP unit tests (Catch2, tests/ target)"
# The tests read their JSON configs relative to the working directory.
cp -r "$BLD/tests" "$WORK/tests"
(cd "$WORK/tests" && ./tests) > "$WORK/tests.log" 2>&1
tests_rc=$?
grep -v "\[DEBUG\]" "$WORK/tests.log" | tail -n 15
summary=$(grep -E "All tests passed|test cases:" "$WORK/tests.log" | tail -n 1)
echo "[demo] unit tests: ${summary:-no summary} (exit $tests_rc)"

echo "[demo] 2/2 geofencing trajectory estimation (ConstRollRateModel vs RK4)"
"$BLD/geofencing/geofencing_demo" | grep -v "RESULT:"
geo_rc=${PIPESTATUS[0]}
echo "[demo] geofencing demo exit $geo_rc"

if [ "$tests_rc" -eq 0 ] && [ "$geo_rc" -eq 0 ]; then
    echo "[demo] RESULT: PASS"
    exit 0
fi
echo "[demo] RESULT: FAIL"
exit 1
