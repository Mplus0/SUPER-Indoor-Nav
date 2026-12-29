FROM ros:noetic-ros-base-focal@sha256:72b8bc59035dc0a5b8e07aae28c16caa84192971d72d207c72ed734fb1d5e97d
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
ARG ROS_MIRROR=https://mirrors.tuna.tsinghua.edu.cn/ros/ubuntu
ARG UBUNTU_MIRROR=https://mirrors.tuna.tsinghua.edu.cn
# The legacy Noetic image contains the pre-2025 ROS signing key.
COPY ros-archive-keyring.gpg /usr/share/keyrings/ros-archive-keyring.gpg
RUN --mount=type=cache,target=/var/cache/apt/archives,sharing=locked echo '4a91c49af0d6f0016108b93698782b596c27ccd836937e18e0e36c3347dc602f  /usr/share/keyrings/ros-archive-keyring.gpg' | sha256sum -c - && \
    rm -f /etc/apt/sources.list.d/ros*.list && \
    echo "deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] ${ROS_MIRROR} focal main" >/etc/apt/sources.list.d/ros1.list && \
    case "$(dpkg --print-architecture)" in arm64) repo=ubuntu-ports;; amd64) repo=ubuntu;; *) exit 1;; esac && \
    for suite in focal focal-updates focal-security; do \
      echo "deb ${UBUNTU_MIRROR}/${repo} ${suite} main restricted universe multiverse"; \
    done > /etc/apt/sources.list && rm -rf /var/lib/apt/lists/* && \
    apt-get -o Acquire::Retries=3 update && \
    DEBIAN_FRONTEND=noninteractive apt-get -o Acquire::Retries=3 install -y --no-install-recommends \
      build-essential cmake git rsync python3-catkin-pkg python3-yaml python3-numpy python3-scipy \
      libeigen3-dev libyaml-cpp-dev libfmt-dev libdw-dev libncurses-dev libomp-dev libopencv-dev libpcl-dev \
      libglew-dev libglfw3-dev libgl1-mesa-dev libgl1-mesa-dri mesa-utils xvfb xauth \
      ros-noetic-pcl-conversions ros-noetic-tf2-ros ros-noetic-tf2-eigen ros-noetic-mavros-msgs \
      ros-noetic-rviz ros-noetic-rosbag ros-noetic-rosfmt ros-noetic-tf ros-noetic-pcl-ros ros-noetic-cv-bridge && \
    ln -sfn /usr/include/eigen3/Eigen /usr/include/Eigen && rm -rf /var/lib/apt/lists/*

RUN useradd -m -s /bin/bash nav && mkdir -p /ws/src && chown -R nav:nav /ws && \
    printf '\nsource /opt/ros/noetic/setup.bash\nif [ -f /ws/devel/setup.bash ]; then source /ws/devel/setup.bash; fi\n' >> /home/nav/.bashrc
USER nav
WORKDIR /ws
ENTRYPOINT ["/bin/bash", "/project/docker/nav.sh"]
CMD ["shell"]
