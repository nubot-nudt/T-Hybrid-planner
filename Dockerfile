# T-Hybrid A* planner on a hybrid (2D + 2.5D) map -- IROS 2023
# "Hybrid Map-Based Path Planning for Robot Navigation in Unstructured Environments"
#
# ROS 1 Noetic image that builds the three catkin packages (Thybrid_astar,
# terrain_analysis, read_pcd) and runs a headless, self-terminating planning
# benchmark on the hybrid map bundled with the repository
# (src/path_planner/maps/map.pgm + src/data/terrainData.txt).
#
# Build:   docker build --progress=plain -t thybrid .
# Run:     docker run --rm --cpus=3 -e ROS_DOMAIN_ID=17 thybrid
#          (prints per-query lines and "[demo] RESULT: PASS|FAIL ...")
# Options: -e DEMO_PAIRS=20 -e DEMO_SEED=0 -e DEMO_MIN_DIST=8 -e DEMO_MAX_DIST=15
#          -e DEMO_OUT=/some/dir  (CSV of all queries; default: a fresh temp dir)
#
# The upstream sources hard-code /home/nubot/T-Hybrid-planner/..., so the
# repository is copied exactly there and the image runs as user "nubot".
# No GPU is needed; RViz is not started (docker/demo/demo.launch).

FROM ros:noetic-perception-focal

ENV DEBIAN_FRONTEND=noninteractive \
    MAKEFLAGS=-j3 \
    ROSCONSOLE_STDOUT_LINE_BUFFERED=1 \
    PYTHONUNBUFFERED=1

# The base image points apt at snapshots.ros.org (now HTTP 403): use packages.ros.org
# with the current ROS signing key instead.
RUN rm -f /etc/apt/sources.list.d/ros1-snapshots.list /etc/apt/sources.list.d/ros1-latest.list \
    && apt-get update && apt-get install -y --no-install-recommends curl ca-certificates gnupg \
    && curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
         | gpg --dearmor -o /usr/share/keyrings/ros-archive-keyring.gpg \
    && echo "deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros/ubuntu focal main" \
         > /etc/apt/sources.list.d/ros1.list \
    && rm -rf /var/lib/apt/lists/*

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential \
        ros-noetic-map-server \
        ros-noetic-tf \
        ros-noetic-ompl \
        python3-numpy \
        python3-yaml \
    && rm -rf /var/lib/apt/lists/*

RUN useradd -m -s /bin/bash nubot
COPY --chown=nubot:nubot . /home/nubot/T-Hybrid-planner
USER nubot
WORKDIR /home/nubot/T-Hybrid-planner

# find_location*.cpp use boost::mutex / boost::this_thread without including them
# (older PCL headers pulled them in) and need -pthread at link time; force-include
# the headers and add the link flags instead of editing the sources.
# path_planner forces -std=c++11 but PCL 1.10 needs C++14: docker/cxx14-wrapper.sh
# rewrites the flag.
RUN . /opt/ros/noetic/setup.sh \
    && catkin_make -j3 -DCMAKE_BUILD_TYPE=Release \
         -DCMAKE_CXX_COMPILER=/home/nubot/T-Hybrid-planner/docker/cxx14-wrapper.sh \
         -DCMAKE_CXX_FLAGS="-include boost/thread/mutex.hpp -include boost/thread/thread.hpp" \
         -DCMAKE_CXX_STANDARD_LIBRARIES="-lboost_thread -lpthread" \
    && cp src/data/terrainData.txt docker/demo/terrainData.orig.txt

CMD ["bash", "/home/nubot/T-Hybrid-planner/docker/demo/run_demo.bash"]
