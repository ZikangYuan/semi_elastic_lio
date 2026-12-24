# Semi-Elastic-LIO (ICRA 2025) on ROS Melodic, headless demo on complete public sequences of the paper.
#
#   docker build -t semielastic:demo .
#   python3 docker/fetch_data.py <data>        # utbm_3 and its ground truth, 1.1 GB
#   mkdir -p <out>
#   docker run --rm --user "$(id -u):$(id -g)" -v <data>:/data:ro -v <out>:/out semielastic:demo
#
# Options (-e): SEQUENCES="nclt_16 utbm_2 utbm_3 urban08" (give the same names to fetch_data.py);
# MOTION=CONTINUOUS replaces motion_compensation of the config; BETA=<weight> replaces the three
# weights of the logical constraint (1 in the config files).
# No GPU is needed. <out>/<sequence>/ gets the trajectory and the logs.
FROM ros:melodic-ros-core-bionic

SHELL ["/bin/bash", "-o", "pipefail", "-c"]
ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update \
 && apt-get install -y --no-install-recommends \
      build-essential ca-certificates curl libeigen3-dev libgflags-dev libgoogle-glog-dev \
      libpcl-dev libsuitesparse-dev python-numpy python3-numpy \
      ros-melodic-eigen-conversions ros-melodic-geometry-msgs ros-melodic-nav-msgs \
      ros-melodic-pcl-conversions ros-melodic-pcl-ros ros-melodic-rosbag \
      ros-melodic-sensor-msgs ros-melodic-tf ros-melodic-velodyne-pointcloud \
 && rm -rf /var/lib/apt/lists/*

# FetchContent needs CMake 3.11; Ubuntu 18.04 has 3.10. The README names 3.11.2.
RUN mkdir /opt/cmake \
 && curl -fsSL --retry 5 https://github.com/Kitware/CMake/releases/download/v3.11.2/cmake-3.11.2-Linux-x86_64.tar.gz \
      | tar xz -C /opt/cmake --strip-components=1
ENV PATH=/opt/cmake/bin:$PATH

# The README asks for Ceres 1.14; Ubuntu 18.04 has 1.13.
RUN mkdir -p /tmp/ceres/build \
 && curl -fsSL --retry 5 https://github.com/ceres-solver/ceres-solver/archive/1.14.0.tar.gz \
      | tar xz -C /tmp/ceres --strip-components=1 \
 && cd /tmp/ceres/build \
 && cmake .. -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -DBUILD_EXAMPLES=OFF \
 && make -j2 install \
 && rm -rf /tmp/ceres

COPY . /catkin_ws/src/semi_elastic_lio
RUN source /opt/ros/melodic/setup.bash \
 && cd /catkin_ws \
 && catkin_make -j2 \
 && rm -rf /catkin_ws/build \
 && useradd --create-home demo

ENV DATA_DIR=/data OUT_DIR=/out HOME=/home/demo
RUN mkdir -p /out && chmod 777 /out /home/demo
USER demo
CMD ["bash", "/catkin_ws/src/semi_elastic_lio/docker/run_demo.sh"]
