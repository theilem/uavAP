# uavAP (IROS 2019 replication) - modular fixed-wing autopilot framework + the
# constant-roll-rate trajectory estimation used for geofencing.
#
# Build:   docker build -t uavap .        (the build uses make -j3)
# Run:     docker run --rm uavap                      # full demo, ends with [demo] RESULT: PASS|FAIL
#          docker run --rm -w /uavAP/bld/tests uavap ./tests               # Catch2 unit tests only
#          docker run --rm uavap /uavAP/bld/geofencing/geofencing_demo     # geofencing check only
#
# The demo runs the upstream unit tests and then checks the geofencing trajectory
# estimation (ConstRollRateModel: closed-form roll-in with the incomplete beta function,
# then orbit) against an RK4 integration, including fence safe/unsafe decisions.
# The geofencing module is not part of the upstream CMake build; docker/geofencing/build.sh
# compiles it with include-path shims (docker/geofencing/compat) and a float/double fix.
#
# The git submodules (cpsCore with Catch2/cpp_redis/tacopie) are fetched as source archives
# at the pinned commits (docker/fetch_submodules.sh) when the build context was cloned
# without --recurse-submodules; populated submodule folders are kept.
# Ground station (uavGS, Qt) and the X-Plane plugin (uavEE) are not built: they need
# X-Plane 11, which is licensed software.

FROM ubuntu:22.04

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake curl ca-certificates \
        libeigen3-dev libboost-system-dev nlohmann-json3-dev libflint-arb-dev libflint-dev \
    && rm -rf /var/lib/apt/lists/*

COPY . /uavAP
WORKDIR /uavAP

RUN docker/fetch_submodules.sh /uavAP

RUN cmake -S . -B bld -DCMAKE_BUILD_TYPE=Release \
    && cmake --build bld -j3 \
    && cmake --build bld -j3 --target tests \
    && docker/geofencing/build.sh /uavAP /uavAP/bld

RUN useradd --create-home --shell /bin/bash uav
USER uav

CMD ["/uavAP/docker/run_demo.sh"]
