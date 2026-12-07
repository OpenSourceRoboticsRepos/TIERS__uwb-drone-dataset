---
venue: IROS
year: 2020
repo: TIERS__uwb-drone-dataset
url: https://github.com/TIERS/uwb-drone-dataset
commit: ef44fc6
paper: "UWB-based System for UAV Localization in GNSS-Denied Environments: Characterization and Dataset"
languages: Python (ROS nodes), C (DWM1001/nRF52 firmware + vendored nRF5 SDK), rosbag dataset
ros: ROS 1 Noetic (upstream targets Kinetic)
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, .dockerignore, docker/run_demo.sh, docker/analysis/uwb_characterization.py, docker/firmware/Makefile, docker/firmware/sources.txt, docker/firmware/includes.txt
base_image: ros:noetic-ros-base-focal
gpu_required: "no"
data: bundled (14 rosbags in dataset/, ~180 MB, plain git, no LFS)
demo: catkin build of dwm1001_interface + arm-none-eabi build of the anchor autopositioning firmware + own re-analysis of all bags (UWB vs Optitrack XY error per subset, vs speed/height/distance to anchor centroid, inside/outside hull, CDF plots)
run_command: docker build -t osrr/tiers__uwb-drone-dataset:demo . && docker run --rm --cpus=3 -e ROS_DOMAIN_ID=374 -v $PWD/uwb_results:/output osrr/tiers__uwb-drone-dataset:demo
result: partial
result_detail: "28927 aligned in-flight samples from 30 bag/tag streams; median XY error corners 0.12-0.16 m, center 0.28 m (x1.9, paper 'doubles'), single corner 0.53 m (max 9.5 m); 8/13 qualitative paper claims match; firmware hex 28.5 kB text; RESULT: PASS"
fixes: wrote GCC Makefile for the SES-only firmware project (SDK gcc startup + nrf52_xxaa.ld); catkin whitelist so the vendored SDK CMakeLists are not traversed; own analysis script (authors' analysis code not published) with delay search for the ~0.4 s passive-tag latency
image_size: 3.5 GB
build_minutes: 1
work_minutes: 55
date: "2026-12-07"
---

## Summary

A dataset paper. The repository bundles all its rosbags (14 bags, ~180 MB, tracked in plain git), a
small ROS 1 package to read Decawave DWM1001 tags over UART, and nRF52832 firmware for anchor
autopositioning. The Docker image (ROS Noetic, CPU only) builds the ROS package, compiles the firmware
with the free `arm-none-eabi-gcc` toolchain (upstream ships only a Segger Embedded Studio project), and
runs our own analysis script that reproduces the paper's UWB-vs-Optitrack accuracy characterization
from the bags, saving CDF/error plots, `summary.json` and `samples.csv`. The demo ends with
`[demo] RESULT: PASS`. Most qualitative claims are reproduced (center anchors about 2x worse than
corner anchors, single-corner layout unstable with metre-scale outliers, error grows with distance to
the anchors' centroid). Two do not match: the Fig. 3 "over 50 % of samples under 10 cm" figure (we get
35 % with the XY norm but 58 %/74 % per axis) and "higher flight leads to smaller error" (we see the
minimum near the anchor plane, which agrees with the paper's own text). The autopositioning accuracy and
latency (Table II) and power (Table IV, Fig. 7) claims need hardware and were not reproduced.

## Repository

- `dataset/UAV/anchors_in_room_corners/flight01.bag`: active tag on the UAV, autonomous circular flight (Fig. 3).
- `dataset/UAV/anchors_in_one_single_corner/flight01.bag`: 4 anchors within 0.6 m in one corner (Fig. 5).
- `dataset/GS/anchors_in_room_corners/ANCHORS_4_TAG_1` (2 bags) and `ANCHORS_4_TAG_2` (9 bags): passive tag at the ground station, manual flights (Fig. 4).
- `dataset/GS/anchors_in_room_center/` (2 bags, 4 tags on the UAV): anchors 0.1 m high, 1.8 m apart (Fig. 8, 9).
- The repository does not contain the 6-anchor subset (#5 of Table III) or the subsets with 3-4 anchors as separate folders.
- `ros_nodes/dwm1001_interface`: catkin package. `dwm1001_active.py`/`dwm1001_passive.py` are Python 2 (Kinetic) UART readers.
- `anchor_positioning_firmware`: SS-TWR autopositioning firmware (main.c, ss_init_main.c, UART), DW1000 driver, full nRF5 SDK 14.2, SES project files only.
- No analysis code for the paper's figures is included.

## Steps

1. Read the READMEs and the paper (arXiv 2003.04380v2, 9 pages; downloaded to the scratch dir). The paper's characterization is given only as figures (CDFs in Fig. 4 and 9, time series and box plots in Fig. 3, 5 and 8) plus a few numbers in the text: over 50 % of samples under 10 cm, x-error quartiles within 5 cm, "accuracy ... doubles" for center anchors. There is no table of per-subset errors.
2. Bags: they are in git, not LFS, so no download was needed. Inspected them inside `ros:noetic` with `rosbag`:
   - Tag positions are `geometry_msgs/Pose` with no header. They are NaN when there is no fix.
   - The anchor topics `AN0..AN3` are not tied to a physical anchor (the DRTLS list order changes), so anchor positions are recovered by clustering.
   - UWB XY is already in the Optitrack frame (mean offsets of a few cm), so no frame fit is needed.
   - UWB z is strongly biased (-0.5 to -1.9 m), because the anchors are close to coplanar.
   - In the room-center bags, tag `8A09` is the static ground-station tag (the same data as `fixed_tag`), not `581E` as the README says. It is excluded automatically.
3. Firmware: wrote `docker/firmware/Makefile`. It compiles the C sources listed in `ss_twr_init.emProject` (extracted to `sources.txt`, without the Keil-only `SEGGER_RTT_Syscalls_KEIL.c`) with the same include paths and preprocessor defines. Because the SES startup and placement files cannot be used with GCC, it uses the SDK's `gcc_startup_nrf52.S` and `nrf52_xxaa.ld`. The build worked on the first try, with only warnings (`TX_ANT_DLY redefined`, missing return in `ss_init_run`): text 28508 B, data 220 B, bss 1512 B, giving `ss_twr_init.hex`. The two SES projects (`ss_twr_init`, `ss_twr_RESPONDERS`) are identical, so one image covers both roles. The image was not flashed (no board).
4. ROS package: `catkin_make --source ros_nodes -DCATKIN_WHITELIST_PACKAGES=dwm1001_interface` (needs `ros-noetic-serial`). The scripts byte-compile under Python 3, but they are Python 2 code: `serial.read_until()` returns bytes and is then split with a str, and `(len-7)/6` gives a float passed to `range()`. They would need small fixes to run on Noetic. They need a tag on a UART anyway, so they were not run.
5. Analysis script `docker/analysis/uwb_characterization.py` (our own code, clearly labelled):
   - Ground truth is interpolated at the UWB times minus a per-bag delay. The delay is chosen by a 0-1.5 s grid search that minimises the median XY error. GS bags give 0.3-0.5 s, matching the README's ~400 ms. The UAV bag also gives 0.51 s.
   - Only in-flight samples are used (GT z > 0.3 m).
   - Metrics:
     - Main: XY error. The paper uses UWB for XY only, and UWB z is unusable.
     - Variants: 3D error; no-delay compensation; tag lever arm compensated (a constant body-frame XY offset fitted with the Optitrack orientation, because the tags sit up to about 30 cm from the rigid-body origin).
   - Binning as in the paper's legends: 1 m for distance and height, 1 m/s for speed (corners); 0.5 m (center).
   - Spearman correlation is used for the trend claims, and the hull test uses the anchors' 2D convex hull.
   - The first iteration found per-tag constant XY biases (+0.25 m for D3B8 and -0.09 m for 581E in the 2-tag bags), which are the tag mounting offsets. That is why the lever-arm variant was added.
6. Built the image (`--cpus=3`, `-j3`), ran the demo, and inspected the plots.

## Result

```
[demo] 1/3 ROS package (ROS_DOMAIN_ID=374, ROS_MASTER_URI=http://localhost:11674)
[demo]   rospack find dwm1001_interface -> /ws/src/uwb-drone-dataset/ros_nodes/dwm1001_interface
[demo]   py_compile dwm1001_active.py: ok   (also passive, apiCommands)
[demo] 2/3 DWM1001 anchor autopositioning firmware (arm-none-eabi-gcc build)
[demo]     28508	    220	   1512	  30240	   7620	/opt/firmware_build/ss_twr_init.elf
[demo] 3/3 UWB accuracy characterization from the bundled rosbags (own analysis script)
  subset             metric           n   mean    std   rmse    med    p25    p75    p95    max
  UAV-corners        exy            380  0.149  0.084  0.171  0.150  0.083  0.201  0.298  0.402
  UAV-corners        exy_la         380  0.125  0.063  0.140  0.112  0.081  0.150  0.255  0.362
  GS-corners-1tag    exy           3483  0.129  0.073  0.148  0.115  0.073  0.173  0.264  0.574
  GS-corners-1tag    exy_la        3483  0.100  0.068  0.121  0.084  0.052  0.133  0.227  0.622
  GS-corners-2tags   exy          13989  0.174  0.101  0.201  0.158  0.095  0.242  0.348  0.857
  GS-corners-2tags   exy_la       13989  0.085  0.065  0.107  0.071  0.043  0.110  0.191  0.717
  UAV-single-corner  exy           1366  0.905  1.090  1.417  0.526  0.318  0.999  3.227  9.545
  GS-center-4tags    exy           9709  0.310  0.169  0.353  0.282  0.188  0.414  0.611  2.837
  GS-center-4tags    exy_la        9709  0.236  0.130  0.269  0.218  0.151  0.297  0.457  2.691
  GS-center-4tags    XY inside hull: n=537 median=0.264 | outside: n=9172 median=0.283
  mean z bias (UWB - GT): corners -0.54/-0.87/-0.85 m, center -1.33 m, single corner -0.02 m
  (corner subsets: all samples inside the anchors' hull; single corner: all outside)
Room corners pooled (cf. Fig. 4), median XY error per bin:
  distance to centroid 0-1..5-6 m: 0.141 0.126 0.150 0.150 0.146 0.190   rho=+0.06
  height 0-1..3-4 m:               0.156 0.137 0.147 0.184               rho=+0.06
  speed 0-1..4-5 m/s:              0.145 0.146 0.156 0.167 0.165         rho=+0.04
  speed, NO latency compensation:  0.211 0.479 0.780 0.824 0.513         rho=+0.61
Room center (cf. Fig. 9): distance rho=+0.16 (0.22 m near -> 0.33 m at 5-5.5 m); height rho=-0.12
[analysis] paper claims vs. this re-analysis
  [MATCH ] Fig4a corners: error grows with distance to anchors' centre of mass: rho=+0.06
  [DIFFERS] Fig4b corners: higher flight -> smaller error: rho=+0.06
  [MATCH ] Fig4c corners: higher speed -> larger error: rho=+0.04
  [MATCH ] Fig9a center: error grows with distance to anchors' centre of mass: rho=+0.16
  [MATCH ] Fig9b center: no strong height dependence (|rho| < 0.3): rho=-0.12
  [DIFFERS] Fig3: >50% of samples with error < 10 cm (autonomous flight): 35% (XY norm)
  [DIFFERS] Fig3d: x-error quartiles within +-5 cm: [+2.7, +15.0] cm
  [MATCH ] Fig3 (per axis): >50% of samples with |x|,|y| error < 10 cm: x 58%, y 74%
  [DIFFERS] Fig3 (tag lever arm compensated): >50% of samples with error < 10 cm: 39%
  [DIFFERS] Fig3d (tag lever arm compensated): x-error quartiles within +-5 cm: [-5.6, +6.7] cm
  [MATCH ] Fig5 single corner: unstable (max XY error > 2 m) while median stays < 1 m: median=0.53 m, max=9.55 m
  [MATCH ] Fig8 center anchors: error larger than corners (paper: roughly x2): ratio=1.92
  [MATCH ] Center: error outside the anchors' convex hull > inside: inside 0.26 m vs outside 0.28 m
  8/13 qualitative claims reproduced
[analysis] 28927 aligned in-flight samples from 30 bag/tag streams; outputs in /output
[demo] RESULT: PASS
```

Output files: `fig3_uav_corners_xy_error.png`, `fig4_corners_cdf.png`, `fig4_corners_cdf_nodelay.png`, `fig5_single_corner_error.png`, `fig9_center_cdf.png`, `subset_boxplot.png`, `summary.json`, `samples.csv`, `ss_twr_init.hex`. The whole demo takes about 12 s on 3 CPUs.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/TIERS__uwb-drone-dataset.git
cd TIERS__uwb-drone-dataset
docker build --progress=plain -t osrr/tiers__uwb-drone-dataset:demo .
mkdir -p uwb_results
docker run --rm --cpus=3 --name osrr_uwbds -e ROS_DOMAIN_ID=374 \
  -v $PWD/uwb_results:/output osrr/tiers__uwb-drone-dataset:demo
# -> prints per-subset statistics, claim checks and "[demo] RESULT: PASS"; plots in uwb_results/
```

## Limitations / notes

- The analysis is ours. The authors' processing is unknown: their error norm, time alignment, in-flight filter and pooling for Fig. 4. Absolute numbers depend on those choices:
  - XY vs. 3D: the 3D error is dominated by the UWB z bias of 0.5-1.9 m.
  - Latency compensation.
  - Tag lever arm.
- Fig. 4c: with the ~0.4 s passive-tag latency compensated, the speed dependence is very weak (rho 0.04). Without compensation it is strong (rho 0.61; median 0.21 m at <1 m/s and 0.8 m at 2-4 m/s). The paper's speed trend, and its error axes extending to several metres, are probably partly a latency effect.
- Fig. 4b: the error is smallest at 1-2 m height, close to the anchor plane at about 1.55-1.65 m (the README says about 1.8 m), and grows above 3 m. This matches the paper's sentence "the error was smallest near the constant z plane defined by the anchor positions", but not the stated "higher altitudes resulted in smaller errors".
- Fig. 3: the autonomous flight (UAV-corners) has only about 38 s of in-flight samples above 0.3 m GT height. The estimated latency is 0.51 s even though this bag was recorded on the UAV.
- Corner subsets are flown entirely inside the anchors' convex hull, and the single-corner subset entirely outside it. Inside vs. outside can therefore only be compared within the center subset, where 95 % of samples are outside and the difference is small (median 0.26 vs 0.28 m).
- Not reproducible without hardware:
  - Anchor autopositioning latency and accuracy (Table II, Fig. 6).
  - Power consumption (Table IV, Fig. 7).
  - Running the ROS UART nodes, which are also Python 2 code that would need small fixes on Noetic.
  - Flashing and testing the firmware. It was only compiled, with GCC instead of SES, so this is not a byte-identical build.
- CPU-only. The image is 3.5 GB, mostly the ARM GCC toolchain and ROS.

## Reviewer note (result changed from success to partial)

The dataset is public and the re-analysis runs end to end, and several qualitative trends hold (center anchor
configuration about 2x worse than corners, error growing with distance from the anchors' centroid). But the
paper's headline accuracy claim is not reproduced: Fig. 3 states that over 50 % of autonomous-flight samples have
an error under 10 cm, while this re-analysis finds 35 % (39 % with the tag lever arm compensated), and the Fig. 3d
x-error quartiles and the Fig. 4b height trend also differ (5 of 13 checked claims). The 6-anchor and 3-4-anchor
subsets of Table III are not in the repository, and the latency and power results need the hardware. With the
main accuracy figure unconfirmed and part of the data missing, the result is partial.
