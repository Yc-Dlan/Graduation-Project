FROM osrf/ros:humble-desktop-full

# 定义用户和用户组
ARG USERNAME=yc-dlan
ARG USER_UID=1000
ARG USER_GID=$USER_UID

# 安装相关包
ARG ROS_DISTRO=humble


RUN apt-get update \
    && apt-get install -y sudo vim nautilus curl lsb-release gnupg git wget cmake build-essential python3-pip

# 创建用户组和用户
RUN groupadd --gid $USER_GID $USERNAME \
    && useradd --uid $USER_UID --gid $USER_GID -m $USERNAME \
    # 配置环境变量
    && echo "$USERNAME:'" | chpasswd \
    # 允许用户使用 sudo
    && usermod -aG sudo $USERNAME \
    && echo "$USERNAME ALL=(ALL) NOPASSWD:ALL" >> /etc/sudoers \
    && echo 'source /opt/ros/humble/setup.bash' >> /home/$USERNAME/.bashrc \
    && chown -R $USERNAME:$USERNAME /home/$USERNAME \
    # 使新用户的 `.bashrc` 文件生效
    && chown $USERNAME:$USERNAME /home/$USERNAME/.bashrc

USER root

# Gazebo Fortress deb packages for Ubuntu Jammy
RUN curl -fsSL https://packages.osrfoundation.org/gazebo.gpg \
        -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg \
    && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] https://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" \
        > /etc/apt/sources.list.d/gazebo-stable.list

# 安装必要依赖
RUN apt-get update \
    && apt-get install -y \
        sudo vim nautilus curl lsb-release gnupg git wget cmake build-essential \
        python3-pip fish python3-colcon-common-extensions \
        ignition-fortress libignition-gazebo6-dev libignition-common4-dev \
        libignition-math6-dev libignition-msgs8-dev libignition-transport11-dev \
        libsdformat12-dev \
        ros-humble-ament-cmake ros-humble-launch-ros ros-humble-rclpy \
        ros-humble-std-msgs ros-humble-rosgraph-msgs \
        ros-humble-ros-gz-sim \
        ros-humble-ros-gz-bridge \
        libgl1-mesa-dri libglx-mesa0 \
        xvfb xauth \
        python3-pil

# 清理apt缓存以减少镜像大小
RUN apt-get clean \
    && rm -rf /var/lib/apt/lists/*

# 切回普通用户，并明确 fish 的配置目录
USER ${USERNAME}
ENV HOME=/home/${USERNAME}

# 直接安装 bass；下载或安装失败时终止构建，避免生成缺失插件的镜像
RUN git clone --depth 1 https://github.com/edc/bass.git /tmp/bass \
    && make -C /tmp/bass install \
    && rm -rf /tmp/bass

# 复制fish配置
COPY --chown=${USERNAME}:${USERNAME} packages/fish /home/${USERNAME}/.config/fish
RUN fish -c 'type -q bass'

WORKDIR /home/${USERNAME}

CMD [ "/bin/bash" ]
