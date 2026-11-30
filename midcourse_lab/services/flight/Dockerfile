# 机载程序依赖包只提供 ubuntu22.04 x86_64 构件，因此构建和运行基线固定为该版本。
# 外层宿主机仍只要求 Ubuntu 24.04；运行时隔离在 OCI 镜像中。
FROM ubuntu:22.04 AS algorithm-builder

ARG BUILD_JOBS=2

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update \
    && apt-get install --yes --no-install-recommends \
        build-essential ca-certificates cmake libzmq3-dev patchelf pkg-config \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /work

# 此 stage 不含项目源码，只提供算法 SDK 的固定编译环境。构建机可以单独
# 导出它，让外部算法开发机在不持有 onboard、PX4 或 Gazebo 源码时离线编译。
FROM algorithm-builder AS builder

ARG BUILD_JOBS=2

COPY sources /work/sources

RUN cmake -S /work/sources/algorithm/midcourse_alg \
        -B /work/sources/algorithm/midcourse_alg/build \
        -DCMAKE_BUILD_TYPE=Release \
        -DMIDCOURSE_BUILD_PYTHON=OFF \
        -DMIDCOURSE_COMMON_INCLUDE=/work/sources/common/common_include \
        -DBUILD_TESTING=ON \
    && cmake --build /work/sources/algorithm/midcourse_alg/build --parallel "${BUILD_JOBS}" \
    && ctest --test-dir /work/sources/algorithm/midcourse_alg/build --output-on-failure

RUN cmake -S /work/sources/onboard -B /work/build/onboard \
        -DCMAKE_BUILD_TYPE=Release \
        -DPLANE_3RDPARTY_DIR=/work/sources/thirdparty/common \
        -DPLANE_COMMON_INCLUDE_DIR=/work/sources/common/common_include \
        -DPLANE_MIDCOURSE_ALG_LIBRARY=/work/sources/algorithm/midcourse_alg/build/libmidcourse_alg.so \
        -DPLANE_PLATFORM_DIR=x64/ubuntu22.04 \
        -DBUILD_TESTING=ON \
    && cmake --build /work/build/onboard --parallel "${BUILD_JOBS}" \
    && ctest --test-dir /work/build/onboard --output-on-failure \
    && patchelf --set-rpath '$ORIGIN/lib' /work/build/onboard/gcs_sim \
    && { \
        printf '%s\n' '; 此文件由 services/flight/Dockerfile 在构建 plane 时生成。'; \
        printf '%s\n' '[algorithm]' 'format = 1' 'library = libmidcourse_alg.so' 'architecture = x86_64' 'soname = libmidcourse_alg.so' ''; \
        printf '%s\n' '[contract]'; \
        printf 'midcourse_alg_h_sha256 = %s\n' "$(sha256sum /work/sources/common/common_include/algorithm/midcourse_alg.h | awk '{print $1}')"; \
        printf 'geo_types_h_sha256 = %s\n' "$(sha256sum /work/sources/common/common_include/geo_types.h | awk '{print $1}')"; \
      } > /work/build/onboard/plane/algorithm-abi.ini

FROM ubuntu:22.04 AS runtime-base

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update \
    && apt-get install --yes --no-install-recommends ca-certificates libstdc++6 libzmq5 \
    && rm -rf /var/lib/apt/lists/*

FROM runtime-base AS plane

COPY --from=builder /work/build/onboard/plane /opt/plane
COPY services/flight/plane-entrypoint.sh /usr/local/bin/plane-entrypoint
RUN chmod 0755 /usr/local/bin/plane-entrypoint
WORKDIR /opt/plane
ENTRYPOINT ["/usr/local/bin/plane-entrypoint"]

FROM runtime-base AS radar-bridge

RUN apt-get update \
    && apt-get install --yes --no-install-recommends python3 \
    && rm -rf /var/lib/apt/lists/*
COPY --from=builder /work/build/onboard/gcs_sim /opt/radar-bridge/gcs_sim
COPY --from=builder /work/build/onboard/plane/lib /opt/radar-bridge/lib
COPY services/radar_bridge/bridge.py /opt/radar-bridge/bridge.py
COPY services/radar_bridge/entrypoint.sh /usr/local/bin/radar-bridge-entrypoint
RUN chmod 0755 /opt/radar-bridge/gcs_sim /opt/radar-bridge/bridge.py /usr/local/bin/radar-bridge-entrypoint
ENTRYPOINT ["/usr/local/bin/radar-bridge-entrypoint"]
