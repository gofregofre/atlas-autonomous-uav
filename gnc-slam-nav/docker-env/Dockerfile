FROM osrf/ros:jazzy-desktop-full

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y \
    git wget curl gnupg lsb-release cmake ninja-build build-essential \
    astyle libxml2-utils cppzmq-dev libunwind-dev libeigen3-dev \
    genromfs xxd zip rsync libopencv-dev \
    python3-pip python3-colcon-common-extensions \
    libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev \
    gstreamer1.0-plugins-base gstreamer1.0-plugins-good \
    gstreamer1.0-plugins-bad gstreamer1.0-plugins-ugly \
    ros-jazzy-foxglove-bridge \
    && rm -rf /var/lib/apt/lists/*

# Gazebo Harmonic oficial + pont ROS 2 Jazzy <-> Harmonic
RUN curl https://packages.osrfoundation.org/gazebo.gpg --output /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg \
    && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] https://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" \
    > /etc/apt/sources.list.d/gazebo-stable.list \
    && apt-get update && apt-get install -y \
    gz-harmonic \
    ros-jazzy-ros-gz \
    && rm -rf /var/lib/apt/lists/*

# Micro-XRCE-DDS-Agent fixat a v2.4.3 (obligatori per ROS 2 Jazzy)
RUN git clone -b v2.4.3 https://github.com/eProsima/Micro-XRCE-DDS-Agent.git /opt/Micro-XRCE-DDS-Agent \
    && cd /opt/Micro-XRCE-DDS-Agent && mkdir build && cd build \
    && cmake .. && make -j$(nproc) && make install && ldconfig

# Dependències Python requerides per compilar PX4 SITL
RUN pip3 install --break-system-packages \
    kconfiglib jsonschema jinja2 pyros-genmsg empy==3.3.4 \
    packaging toml numpy pyyaml future lxml

RUN git config --global --add safe.directory '*'

WORKDIR /workspace
