# LiDARTag (RA-L 2021) - headless replication image (ROS 1 Melodic, CPU only)
#
# Build (from the repository root, 3 parallel jobs):
#   docker build -t osrr/umich-bipedlab__lidartag:demo .
# Optional data for the false-positive test (public Google Cartographer
# Deutsches Museum bag, 253 MB):
#   docker/fetch_cartographer.sh <data>
# Run the demo (synthetic positive control + Cartographer false-positive test):
#   docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=21 \
#     -v <data>:/data:ro osrr/umich-bipedlab__lidartag:demo
# Without the bag only the synthetic test runs (the result line then says the
# Cartographer test was not run). Environment knobs: RANGE_SIGMA (synthetic range
# noise, default 0.01 m), FRAMES (scans per pose, default 10), RATE (bag
# playback rate, default 0.5), RUN_SYNTH=0, LIDARTAG_OUT (output dir).
FROM ros:melodic-perception-bionic

SHELL ["/bin/bash", "-o", "pipefail", "-c"]

# The image points apt at snapshots.ros.org (now HTTP 403) with an expired key:
# switch to packages.ros.org and the current ros.key.
RUN rm -f /etc/apt/sources.list.d/*ros* \
 && apt-get update && apt-get install -y --no-install-recommends curl ca-certificates gnupg \
 && curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key | gpg --dearmor -o /usr/share/keyrings/ros-archive-keyring.gpg \
 && echo "deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros/ubuntu bionic main" > /etc/apt/sources.list.d/ros1.list \
 && apt-get update \
 && apt-get install -y --no-install-recommends \
      build-essential cmake git libtbb-dev qtbase5-dev \
      ros-melodic-velodyne-pointcloud ros-melodic-tf ros-melodic-pcl-ros \
      python-numpy python-catkin-tools \
 && rm -rf /var/lib/apt/lists/*

# NLopt from source: Ubuntu 18.04's libnlopt-dev (2.4.2) ships no NLoptConfig.cmake,
# which find_package(NLopt) in the upstream CMakeLists needs.
RUN git clone --depth 1 -b v2.7.0 https://github.com/stevengj/nlopt.git /tmp/nlopt \
 && mkdir /tmp/nlopt/build && cd /tmp/nlopt/build \
 && cmake .. -DCMAKE_BUILD_TYPE=Release \
      -DNLOPT_PYTHON=OFF -DNLOPT_OCTAVE=OFF -DNLOPT_MATLAB=OFF -DNLOPT_GUILE=OFF -DNLOPT_SWIG=OFF \
 && make -j3 && make install && cd / \
 && ldconfig && rm -rf /tmp/nlopt

ENV WS=/opt/catkin_ws
RUN mkdir -p ${WS}/src \
 && git clone https://github.com/UMich-BipedLab/LiDARTag_msgs.git ${WS}/src/LiDARTag_msgs \
 && git -C ${WS}/src/LiDARTag_msgs checkout ea8488d879
COPY . ${WS}/src/LiDARTag
# Upstream CMakeLists uses -march=native; keep it (binary tied to build CPU).
RUN source /opt/ros/melodic/setup.bash \
 && cd ${WS} && MAKEFLAGS=-j3 catkin_make -DCMAKE_BUILD_TYPE=Release -j3 2>&1 | tail -n 40 \
 && test -x ${WS}/devel/lib/lidartag/lidartag_main

RUN useradd -m -s /bin/bash demo && chmod +x ${WS}/src/LiDARTag/docker/*.sh ${WS}/src/LiDARTag/docker/*.py
ENV ROSCONSOLE_STDOUT_LINE_BUFFERED=1 PYTHONUNBUFFERED=1
USER demo
WORKDIR /home/demo
CMD ["/opt/catkin_ws/src/LiDARTag/docker/run_demo.sh"]
