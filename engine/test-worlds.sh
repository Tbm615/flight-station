#!/bin/bash
# Fly the reference route in several worlds at once, without windows. No QGroundControl needed.
#   ./test-worlds.sh                      all worlds, BATCH of them at a time
#   ./test-worlds.sh lake_house cave_darpa
#   BATCH=3 SPEED=2 ./test-worlds.sh      fewer at once (less memory), fixed flight speed (default: suggested by the world)
H=~/px4_worlds; P=~/PX4-Autopilot/build/px4_sitl_default; L=$H/logs; mkdir -p $L; BATCH=${BATCH:-5}
WORLDS=("$@"); [ $# = 0 ] && WORLDS=($(cd $H/truth && ls *.json | sed 's/\.json//'))
pgrep -x MicroXRCEAgent >/dev/null && { echo "Stop the running simulation first: ~/sim.sh stop"; exit 1; }
RES=$(python3 $H/import_worlds.py --resources)
PIDS=(); start() { setsid "$@" & PIDS+=($!); }
stop() { for p in "${PIDS[@]}"; do kill -TERM -$p 2>/dev/null; done; sleep 1; for p in "${PIDS[@]}"; do kill -KILL -$p 2>/dev/null; done; PIDS=(); }
trap stop EXIT
source /opt/ros/jazzy/setup.bash; source ~/ws_px4/install/local_setup.bash
GPU=""; [ -e /dev/dxg ] && GPU="GALLIUM_DRIVER=d3d12 MESA_D3D12_DEFAULT_ADAPTER_NAME=${FLIGHT_STATION_GPU:-NVIDIA} MESA_GL_VERSION_OVERRIDE=4.2 MESA_EXTENSION_OVERRIDE=-GL_ARB_multi_draw_indirect"   # WSL
while [ ${#WORLDS[@]} -gt 0 ]; do
  NOW=("${WORLDS[@]:0:$BATCH}"); WORLDS=("${WORLDS[@]:$BATCH}"); i=0; FLY=()
  start MicroXRCEAgent udp4 -p 8888 > $L/agent.log 2>&1
  for w in "${NOW[@]}"; do
    i=$((i+1)); pose=$(python3 -c "import json,sys; x,y,z,a=json.load(open(sys.argv[1]))['start']; print(f'{x},{y},{z},0,0,{a}')" $H/truth/$w.json)
    start env -u LD_LIBRARY_PATH -u PYTHONPATH -u GZ_CONFIG_PATH PATH=/usr/bin:/bin:/usr/lib/wsl/lib $GPU GZ_PARTITION=t$i HEADLESS=1 PX4_GZ_WORLD=$w PX4_GZ_MODEL_POSE=$pose GZ_SIM_RESOURCE_PATH=$RES \
      PX4_SYS_AUTOSTART=4001 PX4_SIM_MODEL=gz_x500 PX4_PARAM_NAV_DLL_ACT=0 $P/bin/px4 -d -i $i > $L/$w.px4.log 2>&1
    GZ_PARTITION=t$i timeout 200 python3 $H/fly_route.py --world $w --ns /px4_$i --sysid $((i+1)) ${SPEED:+--speed $SPEED} --wait 90 > $L/$w.fly.log 2>&1 & FLY+=($!)
  done
  sleep 40; for n in $(seq 1 $i); do ( export GZ_PARTITION=t$n; echo "$(timeout 4 gz topic -e -t /stats -n 1 | grep real_time_factor | cut -c1-23)" > $L/rtf$n ) & done; free -m | awk 'NR==2{print "memory free: "$7" MB"}'
  wait "${FLY[@]}"
  n=0; for w in "${NOW[@]}"; do n=$((n+1)); r=$(grep -h '^{' $L/$w.fly.log | tail -1); echo "${r:-$w: no result, see $L/$w.fly.log}  $(cat $L/rtf$n)"; done
  stop
done
