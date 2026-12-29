#!/bin/bash
# Fly the reference route with several kinds of drones at once, without windows.
#   ./test-drones.sh                      all drones of make_drones.py and your own, BATCH of them at a time
#   WORLD=forest_dense ./test-drones.sh hexa_x4 rmf
H=~/px4_worlds; P=~/PX4-Autopilot/build/px4_sitl_default; M=~/PX4-Autopilot/Tools/simulation/gz/models; L=$H/logs; mkdir -p $L; BATCH=${BATCH:-5}; W=${WORLD:-race_gates}
DRONES=("$@"); [ $# = 0 ] && DRONES=($(cd $H/drones && ls -d */ | tr -d /))
pgrep -x MicroXRCEAgent >/dev/null && { echo "Stop the running simulation first: ~/sim.sh stop"; exit 1; }
RES=$(python3 $H/import_worlds.py --resources)
PIDS=(); start() { setsid "$@" & PIDS+=($!); }
stop() { for p in "${PIDS[@]}"; do kill -TERM -$p 2>/dev/null; done; sleep 1; for p in "${PIDS[@]}"; do kill -KILL -$p 2>/dev/null; done; PIDS=(); }
trap stop EXIT
source /opt/ros/jazzy/setup.bash; source ~/ws_px4/install/local_setup.bash
GPU=""; [ -e /dev/dxg ] && GPU="GALLIUM_DRIVER=d3d12 MESA_D3D12_DEFAULT_ADAPTER_NAME=${FLIGHT_STATION_GPU:-NVIDIA} MESA_GL_VERSION_OVERRIDE=4.2 MESA_EXTENSION_OVERRIDE=-GL_ARB_multi_draw_indirect"   # WSL
pose=$(python3 -c "import json,sys; x,y,z,a=json.load(open(sys.argv[1]))['start']; print(f'{x},{y},{z},0,0,{a}')" $H/truth/$W.json)
while [ ${#DRONES[@]} -gt 0 ]; do
  NOW=("${DRONES[@]:0:$BATCH}"); DRONES=("${DRONES[@]:$BATCH}"); i=0; FLY=()
  start MicroXRCEAgent udp4 -p 8888 > $L/agent.log 2>&1
  for d in "${NOW[@]}"; do
    i=$((i+1)); J=$H/drones/$d/drone.json; ln -sfn $H/drones/$d $M/$d; rm -rf $L/px4_$i; mkdir -p $L/px4_$i; cp $P/rootfs/gz_env.sh $L/px4_$i/   # a fresh set of parameters
    SET=$(python3 -c "import json,sys; d=json.load(open(sys.argv[1])); print('PX4_SYS_AUTOSTART=%d' % d['airframe'], *('PX4_PARAM_%s=%s' % p for p in d.get('px4', {}).items()))" $J)
    R=$(python3 -c "import json,sys; print(json.load(open(sys.argv[1])).get('radius', .38))" $J)
    start env -u LD_LIBRARY_PATH -u PYTHONPATH -u GZ_CONFIG_PATH PATH=/usr/bin:/bin:/usr/lib/wsl/lib $GPU GZ_PARTITION=t$i HEADLESS=1 PX4_GZ_WORLD=$W PX4_GZ_MODEL_POSE=$pose GZ_SIM_RESOURCE_PATH=$RES \
      $SET PX4_SIM_MODEL=gz_$d PX4_PARAM_NAV_DLL_ACT=0 $P/bin/px4 -d -i $i -w $L/px4_$i $P/etc > $L/$d.px4.log 2>&1
    GZ_PARTITION=t$i timeout 200 python3 $H/fly_route.py --world $W --model $d --radius $R --ns /px4_$i --sysid $((i+1)) ${SPEED:+--speed $SPEED} --wait 90 > $L/$d.fly.log 2>&1 & FLY+=($!)
  done
  wait "${FLY[@]}"
  for d in "${NOW[@]}"; do r=$(grep -h '^{' $L/$d.fly.log | tail -1); echo "$d ${r:-no result, see $L/$d.fly.log}"; done
  stop
done
