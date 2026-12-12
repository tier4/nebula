ARG ROS_DISTRO=humble
FROM ros:${ROS_DISTRO}-ros-base

SHELL ["/bin/bash", "-eo", "pipefail", "-c"]
ENV ENABLE_AGNOCAST=0
WORKDIR /workspace

# ROS distributions pin the dependency set through their apt repository.
# hadolint ignore=DL3008
RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential git python3-colcon-common-extensions python3-rosdep \
    && rm -rf /var/lib/apt/lists/*

COPY src src
# rosdep resolves the build dependencies to apt packages and shells out to
# apt-get, so this layer needs its own package index: the layer above ends by
# deleting /var/lib/apt/lists, and without a refresh apt cannot find packages
# that are in the ROS repository, such as ros-${ROS_DISTRO}-autoware-cmake.
RUN apt-get update \
    && source "/opt/ros/${ROS_DISTRO}/setup.bash" \
    && rosdep update --rosdistro "${ROS_DISTRO}" \
    && mapfile -t packages < <(colcon list --packages-up-to nebula_seyond --paths-only) \
    && rosdep install --from-paths "${packages[@]}" \
       --ignore-src --rosdistro "${ROS_DISTRO}" -y \
    && rm -rf /var/lib/apt/lists/* \
    && colcon build --packages-up-to nebula_seyond --parallel-workers 2 \
       --cmake-args -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release

CMD ["bash", "-eo", "pipefail", "-c", "source /opt/ros/${ROS_DISTRO}/setup.bash; source install/setup.bash; status=0; ctest --test-dir build/nebula_seyond -R '^test_seyond_packet_to_cloud$' --repeat until-fail:${REPETITIONS:-5} --output-on-failure || status=$?; cp -r build/nebula_seyond/Testing /results/; exit \"$status\""]
