#!/bin/bash
# [OSRR replication] headless demo for TIERS/uwb-drone-dataset (IROS 2020).
#  1. ROS package dwm1001_interface: catkin-built, found by rospack, node scripts byte-compile
#     (they need a DWM1001 tag on a serial port, so they are not run).
#  2. Anchor autopositioning firmware: arm-none-eabi build product exists (not flashed).
#  3. Own re-analysis of the bundled rosbags (UWB vs Optitrack) -> /output.
set -u
OUT=${OUT:-/output}
mkdir -p "$OUT"
source /opt/ros/noetic/setup.bash
source /ws/devel/setup.bash
ok=1

echo "[demo] 1/3 ROS package (ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-unset}, ROS_MASTER_URI=$ROS_MASTER_URI)"
if pkg=$(rospack find dwm1001_interface 2>/dev/null); then
  echo "[demo]   rospack find dwm1001_interface -> $pkg"
  for f in dwm1001_active.py dwm1001_passive.py dwm1001_apiCommands.py; do
    if python3 -c "import py_compile,sys; py_compile.compile(sys.argv[1], cfile='/tmp/x.pyc', doraise=True)" "$pkg/src/$f"; then
      echo "[demo]   py_compile $f: ok"
    else
      echo "[demo]   py_compile $f: FAILED"; ok=0
    fi
  done
else
  echo "[demo]   dwm1001_interface not found"; ok=0
fi

echo "[demo] 2/3 DWM1001 anchor autopositioning firmware (arm-none-eabi-gcc build)"
if [ -s /opt/firmware_build/ss_twr_init.hex ]; then
  arm-none-eabi-size /opt/firmware_build/ss_twr_init.elf | sed 's/^/[demo]   /'
  cp /opt/firmware_build/ss_twr_init.hex "$OUT/" 2>/dev/null || true
else
  echo "[demo]   firmware image missing"; ok=0
fi

echo "[demo] 3/3 UWB accuracy characterization from the bundled rosbags (own analysis script)"
if python3 /ws/src/uwb-drone-dataset/docker/analysis/uwb_characterization.py \
      --dataset /ws/src/uwb-drone-dataset/dataset --out "$OUT"; then
  echo "[demo]   analysis finished; plots: $(cd "$OUT" && ls *.png | tr '\n' ' ')"
else
  echo "[demo]   analysis FAILED"; ok=0
fi

if [ $ok -eq 1 ]; then echo "[demo] RESULT: PASS"; exit 0; else echo "[demo] RESULT: FAIL"; exit 1; fi
