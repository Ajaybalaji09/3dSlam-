# LVIO SLAM pod build image: ROS 2 Humble + pinned deps. Same image on laptop and robot
# computer (build for arm64 on the Jetson with the same file).
#   docker build -f docker/Dockerfile -t lvio_pod:humble .
#   docker run --rm -it --net=host --privileged -v /dev:/dev lvio_pod:humble
FROM ros:humble-perception

ARG DEBIAN_FRONTEND=noninteractive
# GTSAM 4.1.1 is not in Ubuntu 22.04: take it from the borglab PPA (same build as the dev PC;
# the PPA has amd64 and arm64)
RUN apt-get update && apt-get install -y --no-install-recommends software-properties-common \
 && add-apt-repository -y ppa:borglab/gtsam-release-4.1 \
 && apt-get update && apt-get install -y --no-install-recommends \
      git cmake build-essential python3-vcstool python3-colcon-common-extensions \
      libeigen3-dev libpcl-dev libopencv-dev libgoogle-glog-dev libboost-all-dev \
      libgtsam-dev libgtsam-unstable-dev libceres-dev libtbb-dev \
      ros-humble-pcl-ros ros-humble-pcl-conversions ros-humble-cv-bridge ros-humble-image-transport \
      ros-humble-realsense2-camera ros-humble-realsense2-description ros-humble-librealsense2 \
      ros-humble-diagnostic-updater ros-humble-robot-state-publisher ros-humble-xacro \
      ros-humble-rosbag2-storage-mcap ros-humble-demo-nodes-cpp libomp-dev linuxptp python3-scipy python3-yaml \
    && rm -rf /var/lib/apt/lists/*

# Livox SDK2 (pinned: Mid-360S/Mid-360L support)
RUN git clone https://github.com/Livox-SDK/Livox-SDK2.git /opt/Livox-SDK2 \
 && cd /opt/Livox-SDK2 && git checkout c0796f0 \
 && mkdir build && cd build && cmake .. -DCMAKE_BUILD_TYPE=Release && make -j2 install

# Sophus 1.22.10 (templated, header-only): needed by the ROS 2 FAST-LIVO2 port and its
# rpg_vikit fork (they include <sophus/se3.hpp>; the plan's a621ff is for the ROS 1 code)
RUN git clone -b 1.22.10 https://github.com/strasdat/Sophus.git /opt/Sophus \
 && cd /opt/Sophus && mkdir build && cd build \
 && cmake .. -DBUILD_SOPHUS_TESTS=OFF -DBUILD_SOPHUS_EXAMPLES=OFF -DBUILD_PYTHON_BINDINGS=OFF \
 && make install

WORKDIR /pod_ws
COPY pod.repos /pod_ws/pod.repos
COPY patches /pod_ws/patches
RUN mkdir -p src && vcs import --recursive src < pod.repos \
 && git -C src/third_party/FAST-LIVO2 apply /pod_ws/patches/fast_livo2_vikit_lib_path.patch \
 && git -C src/third_party/FAST-LIVO2 apply /pod_ws/patches/fast_livo2_stamps_full_cloud.patch
COPY src/pod_bringup src/pod_bringup
COPY src/pod_description src/pod_description
COPY src/pod_tools src/pod_tools
COPY src/pod_odom_adapter src/pod_odom_adapter
COPY src/pod_backend src/pod_backend
# livox_ros_driver2's package.xml is selected per ROS version by its build.sh
RUN cp src/livox_ros_driver2/package_ROS2.xml src/livox_ros_driver2/package.xml \
 && . /opt/ros/humble/setup.sh \
 && MAKEFLAGS=-j2 colcon build --executor sequential --parallel-workers 1 --cmake-args -DCMAKE_BUILD_TYPE=Release -DROS_EDITION=ROS2 -DDISTRO_ROS=humble \
 && rm -rf build log
RUN echo '. /pod_ws/install/setup.bash' >> /root/.bashrc
