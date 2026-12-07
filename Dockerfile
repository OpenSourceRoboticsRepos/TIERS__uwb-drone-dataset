# [OSRR replication] UWB drone dataset (IROS 2020, TIERS / uwb-drone-dataset)
#
# CPU-only, headless. What the image contains:
#   * ROS Noetic (focal) + catkin build of ros_nodes/dwm1001_interface
#     (UART readers for DWM1001 active/passive tags: hardware-only, built and
#      import-checked, not run against hardware)
#   * arm-none-eabi-gcc build of anchor_positioning_firmware (ss_twr_init.hex,
#     via docker/firmware/Makefile; not flashed, no board available)
#   * docker/analysis/uwb_characterization.py: OUR OWN re-implementation of the
#     paper's accuracy characterization from the bundled rosbags (UWB tag
#     position vs. Optitrack ground truth; mean/std/RMSE per subset, error vs.
#     speed / height / distance to anchor centroid, inside vs. outside the
#     anchors' convex hull; CDF plots like Fig. 3/4/5/8/9 of the paper).
#
# Build (from the repository root; the rosbags are tracked in git, ~180 MB):
#   docker build --progress=plain -t osrr/tiers__uwb-drone-dataset:demo .
# Run the demo (results + plots written to ./uwb_results on the host):
#   mkdir -p uwb_results && docker run --rm --cpus=3 --name osrr_uwbds \
#     -e ROS_DOMAIN_ID=374 -v $PWD/uwb_results:/output \
#     osrr/tiers__uwb-drone-dataset:demo
# The demo prints per-subset statistics and ends with "[demo] RESULT: PASS|FAIL".
# A ROS master is not needed (bags are read offline); if you start one for the
# nodes use port 11674 (ROS_MASTER_URI is preset accordingly).

FROM ros:noetic-ros-base-focal

ENV DEBIAN_FRONTEND=noninteractive \
    ROS_MASTER_URI=http://localhost:11674 \
    MPLBACKEND=Agg \
    PYTHONUNBUFFERED=1

RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-noetic-serial python3-serial python3-catkin-tools \
        python3-numpy python3-scipy python3-matplotlib \
        gcc-arm-none-eabi libnewlib-arm-none-eabi make \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ws
COPY . /ws/src/uwb-drone-dataset

# The ROS package lives in ros_nodes/dwm1001_interface; catkin finds it by recursion.
# The repository root also contains the nRF SDK (CMakeLists of mbedtls etc. are not
# catkin packages), so only ros_nodes is whitelisted.
RUN . /opt/ros/noetic/setup.sh && \
    catkin_make -j3 -DCATKIN_WHITELIST_PACKAGES=dwm1001_interface \
        --source /ws/src/uwb-drone-dataset/ros_nodes \
        2>&1 | tail -n 20

# Firmware: same sources/defines as the SES project, GCC startup + linker script.
RUN make -f /ws/src/uwb-drone-dataset/docker/firmware/Makefile -j3 \
        FW=/ws/src/uwb-drone-dataset/anchor_positioning_firmware OUT=/opt/firmware_build \
        2>&1 | grep -v '^arm-none-eabi-gcc ' | grep -E 'error|text|ss_twr_init' ; \
    test -f /opt/firmware_build/ss_twr_init.hex

COPY docker/run_demo.sh /run_demo.sh
RUN chmod +x /run_demo.sh
CMD ["/run_demo.sh"]
