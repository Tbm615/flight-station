#!/bin/bash
# PX4 SITL + Gazebo + XRCE-DDS agent + ROS 2 shell, in one tmux session.
#   ~/sim.sh [world] [gz_model]   e.g. ~/sim.sh lake_house gz_x500_depth
#   ~/sim.sh list                 worlds and models
#   ~/sim.sh stop
#   ~/sim.sh window [close]       open or close the Gazebo window of the running simulation
#   ~/sim.sh follow | free        Gazebo camera follows the drone, or stays where you put it
#   HEADLESS=1 ~/sim.sh ...       no Gazebo window
#   FOLLOW=1 ~/sim.sh ...         Gazebo camera follows the drone from the start
#   QGC=1 ~/sim.sh ...            connect QGroundControl on Windows (not needed to fly)
S=px4sim; PX4=~/PX4-Autopilot; W=$PX4/Tools/simulation/gz/worlds; T=~/px4_worlds/truth; D=~/px4_worlds/drones
B=$PX4/build/px4_sitl_default/bin
MODEL=gz_x500; WORLD=default
# Only inside WSL. The two overrides stop Mesa's D3D12 driver from leaking memory (71 MB/s in lake_house). Fixed upstream in
# Mesa commit 86cc7324 (28 Nov 2026); they can go when Ubuntu ships it.
GPU=""; [ -e /dev/dxg ] && GPU="GALLIUM_DRIVER=d3d12 MESA_D3D12_DEFAULT_ADAPTER_NAME=${FLIGHT_STATION_GPU:-NVIDIA} MESA_GL_VERSION_OVERRIDE=4.2 MESA_EXTENSION_OVERRIDE=-GL_ARB_multi_draw_indirect"
# PX4 and Gazebo run without the ROS environment so they use the system Gazebo, not the ROS copy.
CLEAN="env -u AMENT_PREFIX_PATH -u CMAKE_PREFIX_PATH -u LD_LIBRARY_PATH -u PYTHONPATH -u GZ_CONFIG_PATH PATH=/usr/local/bin:/usr/bin:/bin:/usr/lib/wsl/lib $GPU"
RES=$(python3 ~/px4_worlds/import_worlds.py --resources 2>/dev/null)   # models of the realistic worlds
camera() { gz topic -t /gui/track -m gz.msgs.CameraTrack -p "$1" >/dev/null 2>&1; }
running_model() { tmux list-panes -t $S -F '#{pane_start_command}' 2>/dev/null | grep -oE '(PX4_SIM_MODEL=|px4_sitl )gz_\w+' | head -1 | sed 's/.*gz_//'; }
for a in "$@"; do case "$a" in
  stop) tmux kill-session -t $S 2>/dev/null; G='^gz sim (-g|.*PX4-Autopilot)'; pkill -f "$G"
        for i in 1 2 3 4 5 6; do pgrep -f "$G" >/dev/null || exit 0; sleep .5; done; pkill -9 -f "$G"; exit 0;;  # Gazebo sometimes hangs while it closes
  window) tmux has-session -t $S 2>/dev/null || { echo "No simulation is running."; exit 1; }
        [ "$2" = close ] && { pkill -f '^gz sim -g'; exit 0; }
        pgrep -f '^gz sim -g' >/dev/null && exit 0
        GZ_IP=127.0.0.1 GZ_SIM_RESOURCE_PATH=$RES:$PX4/Tools/simulation/gz/models setsid $CLEAN gz sim -g >/dev/null 2>&1 < /dev/null &
        python3 ~/px4_worlds/look.py start >/dev/null 2>&1; exit 0;;
  follow) camera "track_mode: FOLLOW, follow_target: {name: '$(running_model)_0'}, follow_offset: {x: -2.0, y: -2.0, z: 2.0}, follow_pgain: 1.0, track_pgain: 1.0"; exit 0;;
  free) camera "track_mode: NONE"; exit 0;;
  list) echo "Realistic:    $(cd $T 2>/dev/null && ls *.npz | sed 's/\.npz//' | tr '\n' ' ')"
        echo "Simple:       $(cd $T 2>/dev/null && for f in *.json; do [ -e ${f%.json}.npz ] || echo ${f%.json}; done | tr '\n' ' ')"
        echo "PX4 worlds:   $(cd $W && for f in *.sdf; do [ -L $f ] || echo ${f%.sdf}; done | tr '\n' ' ')"
        echo "My drones:    $(ls $D 2>/dev/null | sed 's/^/gz_/' | tr '\n' ' ')"
        echo "PX4 drones:   $(ls $PX4/ROMFS/px4fmu_common/init.d-posix/airframes | grep -oE 'gz_[a-z0-9_]+$' | tr '\n' ' ')"; exit 0;;
  gz_*) MODEL=$a;;
  *) WORLD=$a;;
esac; done
[ -e "$W/$WORLD.sdf" ] || { echo "No world '$WORLD'. See: ~/sim.sh list"; exit 1; }
if tmux has-session -t $S 2>/dev/null; then
  [ $# -gt 0 ] && { echo "A simulation is already running. Stop it first: ~/sim.sh stop"; exit 1; }
  exec tmux attach -t $S
fi
POSE=""
[ -f "$T/$WORLD.json" ] && POSE=$(python3 -c "import json,sys; x,y,z,w=json.load(open(sys.argv[1]))['start']; print(f'{x},{y},{z},0,0,{w}')" "$T/$WORLD.json")
WINIP=$(ip route show default | awk '{print $3; exit}')
CLEAN="$CLEAN PX4_GZ_WORLD=$WORLD"
[ -z "$FOLLOW" ] && CLEAN="$CLEAN PX4_GZ_NO_FOLLOW=1"   # free Gazebo camera; FOLLOW=1 locks it to the drone
[ -n "$POSE" ] && CLEAN="$CLEAN PX4_GZ_MODEL_POSE=$POSE"
[ -n "$RES" ] && CLEAN="$CLEAN GZ_SIM_RESOURCE_PATH=$RES"
[ -n "$HEADLESS" ] && CLEAN="$CLEAN HEADLESS=1"
[ -z "$QGC" ] && CLEAN="$CLEAN PX4_PARAM_NAV_DLL_ACT=0"   # allow arming without a ground station
CLEAN="$CLEAN PX4_PARAM_SIM_BAT_DRAIN=${BATTERY:-1200}"   # seconds until the simulated battery is empty (PX4 stops at 50 percent)
CLEAN="$CLEAN PX4_PARAM_COM_OBL_RC_ACT=4"   # when the program that flies the drone stops, land on the spot instead of climbing for a return flight
# PX4 saves its parameters, and those of one drone must not end up in the next: every drone keeps a set of its own.
R=$PX4/build/px4_sitl_default/rootfs; K=~/px4_worlds/params; mkdir -p $K $R; LAST=$(cat $K/last 2>/dev/null)
if [ "$LAST" != "$MODEL" ]; then
  for f in parameters parameters_backup; do
    [ -f $R/$f.bson ] && mv $R/$f.bson "$K/${LAST:-before}.$f.bson"
    [ -f "$K/$MODEL.$f.bson" ] && cp "$K/$MODEL.$f.bson" $R/$f.bson
  done
  echo "$MODEL" > $K/last
fi
OWN=$D/${MODEL#gz_}
if [ -f "$OWN/drone.json" ]; then   # own drone: PX4 borrows the settings of the airframe it is based on
  ln -sfn "$OWN" "$PX4/Tools/simulation/gz/models/${MODEL#gz_}"
  SET=$(python3 -c "import json,sys; d=json.load(open(sys.argv[1])); print('PX4_SYS_AUTOSTART=%d' % d['airframe'], *('PX4_PARAM_%s=%s' % p for p in d.get('px4', {}).items()))" "$OWN/drone.json")
  RUN="$CLEAN $SET PX4_SIM_MODEL=$MODEL GZ_IP=127.0.0.1 $B/px4"
  tmux new-session -d -s $S -n sim "cd $PX4/build/px4_sitl_default/rootfs && $RUN; exec bash"
else
  tmux new-session -d -s $S -n sim "cd $PX4 && $CLEAN make px4_sitl $MODEL; exec bash"
fi
tmux set-option -t $S mouse on
tmux split-window -t $S:sim -h "env -u LD_LIBRARY_PATH MicroXRCEAgent udp4 -p 8888; exec bash"
tmux split-window -t $S:sim -v "bash --rcfile <(cat ~/.bashrc; echo 'source /opt/ros/jazzy/setup.bash; source ~/ws_px4/install/local_setup.bash')"
[ -z "$HEADLESS$FOLLOW" ] && ( python3 ~/px4_worlds/look.py start >/dev/null 2>&1 & )   # opening view, then the camera is free
# Extra MAVLink stream to Windows, so QGroundControl there connects by itself.
[ -n "$QGC" ] && ( for i in $(seq 1 90); do
    sleep 2
    $B/px4-mavlink status >/dev/null 2>&1 || continue
    sleep 3
    $B/px4-mavlink start -x -u 14560 -r 4000000 -f -t "$WINIP" -o 14550 >/dev/null 2>&1
    break
  done ) &
[ -t 1 ] && exec tmux attach -t $S
exit 0
