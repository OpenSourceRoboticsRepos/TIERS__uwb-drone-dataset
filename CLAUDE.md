# CLAUDE.md

Guidance for working in this repository (added by the OSRR replication; not upstream).

## What this is

Dataset + tools for "UWB-based System for UAV Localization in GNSS-Denied Environments:
Characterization and Dataset" (Pena Queralta et al., IROS 2020, arXiv 2003.04380).
Decawave DWM1001 UWB positions of a quadrotor recorded together with Optitrack ground truth
for several anchor layouts (room corners, a single corner, room center).

## Layout

- `dataset/` - the rosbags (tracked in plain git, ~180 MB, no LFS), one `Readme.md` per subset:
  - `UAV/anchors_in_room_corners/flight01.bag` - active tag on the UAV, autonomous circular flight, full MAVROS topics (paper Fig. 3)
  - `UAV/anchors_in_one_single_corner/flight01.bag` - 4 anchors within 0.6 m in one corner (Fig. 5)
  - `GS/anchors_in_room_corners/ANCHORS_4_TAG_{1,2}/` - passive tag at the ground station, manual flights, 1 or 2 tags on the UAV (Fig. 4)
  - `GS/anchors_in_room_center/` - 4 anchors 0.1 m high, 1.8 m apart, 4 tags on the UAV (Fig. 8, 9)
  - Topics: `/dwm1001/tag/<id>/position` and `/dwm1001/anchor/AN*/position` (geometry_msgs/Pose, no header, ~10 Hz, NaN when no fix),
    `/vrpn_client_node/drone/pose` (PoseStamped, 50 Hz). GS bags have ~0.4 s UWB latency. `AN*` topic names are not tied to a physical anchor.
- `ros_nodes/dwm1001_interface/` - catkin package; `src/dwm1001_active.py`, `src/dwm1001_passive.py` read a DWM1001 tag over UART (Decawave `lec` CSV) and publish the topics above. Written for Kinetic / Python 2 (bytes vs str, integer division); needs hardware.
- `anchor_positioning_firmware/` - nRF52832 (DWM1001) firmware for single-sided TWR anchor autopositioning; Segger Embedded Studio project in `src/ss_twr_init/SES/`, vendored nRF5 SDK 14.2 and DW1000 driver.

## Build / run (Docker, see the Dockerfile header)

```
docker build --progress=plain -t osrr/tiers__uwb-drone-dataset:demo .
mkdir -p uwb_results && docker run --rm --cpus=3 --name osrr_uwbds -e ROS_DOMAIN_ID=374 \
  -v $PWD/uwb_results:/output osrr/tiers__uwb-drone-dataset:demo
```

The image (ROS Noetic, CPU only) catkin-builds `dwm1001_interface`, builds the firmware with
`arm-none-eabi-gcc` via `docker/firmware/Makefile` (same sources/defines as the SES project,
GCC startup and linker script from the SDK), and the default command `docker/run_demo.sh`
runs `docker/analysis/uwb_characterization.py`, our own re-analysis of the bags
(time alignment by delay search, XY error vs. speed / height / distance to anchor centroid,
inside vs. outside the anchors' convex hull; CDF plots), ending with `[demo] RESULT: PASS|FAIL`.

## Replication files

- `Dockerfile`, `.dockerignore`, `docker/run_demo.sh`
- `docker/analysis/uwb_characterization.py` (own analysis, not from the authors)
- `docker/firmware/{Makefile,sources.txt,includes.txt}` (GCC build of the SES project)
