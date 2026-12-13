#!/usr/bin/env bash
# Builds the geofencing trajectory-estimation demo against an existing uavAP build.
# The geofencing module (src/MissionControl/Geofencing) is commented out of the upstream
# CMake build and still uses 2019 include paths; compat/ maps those paths to cpsCore,
# and a copy of ConstRollRateModel.h with its private section opened lets the demo call
# calculatePoint() as the upstream test did. Patched copies are written to the build dir;
# upstream files are not modified.
# Usage: docker/geofencing/build.sh <uavAP source dir> <uavAP build dir>
set -euo pipefail
SRC=$(cd "$1" && pwd)
BLD=$(cd "$2" && pwd)
HERE=$(cd "$(dirname "$0")" && pwd)
OUT="$BLD/geofencing"
mkdir -p "$OUT/include/uavAP/MissionControl/Geofencing"
sed 's/^private:/public:/' "$SRC/include/uavAP/MissionControl/Geofencing/ConstRollRateModel.h" \
    > "$OUT/include/uavAP/MissionControl/Geofencing/ConstRollRateModel.h"
# cpsCore now defines FloatingType as float (it was double in 2019); the orbit formula mixes
# it with std::complex<double> (the 1i literal). Do that one expression in double.
sed -e 's/Complex point = velocity_ \/ psiDot \*/std::complex<double> point = static_cast<double>(velocity_ \/ psiDot) */' \
    -e 's/std::exp(1i \* psiDot \* time)/std::exp(1i * static_cast<double>(psiDot * time))/' \
    "$SRC/src/MissionControl/Geofencing/ConstRollRateModel.cpp" > "$OUT/ConstRollRateModel.cpp"
grep -q 'static_cast<double>(psiDot \* time)' "$OUT/ConstRollRateModel.cpp"
grep -q 'std::complex<double> point' "$OUT/ConstRollRateModel.cpp"

g++ -std=c++17 -O2 -Wall -Wno-int-in-bool-context -Wno-parentheses -fPIC \
    -I"$OUT/include" -I"$HERE/compat" -I"$SRC/include" -I"$SRC/extern/cpsCore/include" \
    -I/usr/include/eigen3 \
    "$OUT/ConstRollRateModel.cpp" "$HERE/geofencing_demo.cpp" \
    -o "$OUT/geofencing_demo" \
    -L"$BLD/src/Core" -L"$BLD/src/FlightControl/Controller/ControlElements" -L"$BLD/src/MissionControl" \
    -L"$BLD/extern/cpsCore/src" \
    -Wl,-rpath,"$BLD/src/Core:$BLD/src/FlightControl/Controller/ControlElements:$BLD/src/MissionControl:$BLD/extern/cpsCore/src" \
    -luavap_mission_control -luavap_control -luavap_core -lcps_core -lflint-arb -lflint -lmpfr -lgmp -lpthread
echo "built $OUT/geofencing_demo"
