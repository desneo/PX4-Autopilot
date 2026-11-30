# 构建上下文由 scripts/build_release.py 生成，必须包含真实的 px4/ 与 assets/ 快照。
FROM ubuntu:24.04

ARG BUILD_JOBS=2

ENV DEBIAN_FRONTEND=noninteractive \
    RUNS_IN_DOCKER=true \
    GZ_IP=127.0.0.1 \
    GIT_SUBMODULES_ARE_EVIL=1 \
    PX4_GAZEBO_ASSETS_ROOT=/opt/px4-gazebo-assets

COPY px4 /opt/PX4-Autopilot
COPY assets /opt/px4-gazebo-assets
COPY lab/services/simulator /opt/midcourse

WORKDIR /opt/PX4-Autopilot
RUN printf '%s\n' \
        'Acquire::Retries "8";' \
        'Acquire::http::Timeout "120";' \
        'Acquire::https::Timeout "120";' \
        'Acquire::http::Pipeline-Depth "0";' \
        > /etc/apt/apt.conf.d/80midcourse-network \
    && bash Tools/setup/ubuntu.sh --no-nuttx --no-sim-tools \
    && apt-get update \
    && apt-get install --yes --no-install-recommends \
        bc \
        curl \
        dmidecode \
        git \
        gstreamer1.0-libav \
        gstreamer1.0-plugins-bad \
        gstreamer1.0-plugins-base \
        gstreamer1.0-plugins-good \
        gstreamer1.0-plugins-ugly \
        libgl1-mesa-dri \
        libeigen3-dev \
        libgstreamer-plugins-base1.0-dev \
        libimage-exiftool-perl \
        libopencv-dev \
        libunwind-dev \
        libxml2-utils \
        pkg-config \
        protobuf-compiler \
        qtbase5-dev \
    && curl --fail --location --retry 5 --retry-all-errors --connect-timeout 20 \
        --output /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg \
        https://packages.osrfoundation.org/gazebo.gpg \
    && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable noble main" \
        > /etc/apt/sources.list.d/gazebo-stable.list \
    && apt-get update \
    && apt-get install --yes --no-install-recommends \
        cppzmq-dev \
        gz-harmonic \
        libgz-gui8-dev libgz-msgs10-dev libgz-sim8-dev libgz-transport13-dev \
    && rm -rf /var/lib/apt/lists/*

# 发布上下文不携带上游 Git 历史；PX4 的 Makefile 仅要求有效工作树元数据。
# 子模块内容已由快照携带，禁止构建时回写或从网络更新子模块。
RUN git init --quiet \
    && git config user.email "build@midcourse-lab.invalid" \
    && git config user.name "midcourse-lab build" \
    && git commit --allow-empty --quiet -m "PX4 build snapshot" \
    && git config --file .gitmodules --get-regexp '^submodule\..*\.path$' \
        | while read -r _ path; do \
            test ! -d "$path" || ( \
                git -C "$path" init --quiet \
                && git -C "$path" config user.email "build@midcourse-lab.invalid" \
                && git -C "$path" config user.name "midcourse-lab build" \
                && git -C "$path" commit --allow-empty --quiet -m "submodule build snapshot" \
            ); \
        done

RUN python3 /opt/midcourse/patch_scenario_launcher.py \
    && make -j"${BUILD_JOBS}" px4_sitl_default \
    && chmod 0755 /opt/midcourse/entrypoint.sh

EXPOSE 8082
ENTRYPOINT ["/opt/midcourse/entrypoint.sh"]
