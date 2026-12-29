#!/bin/bash
# Download the realistic worlds (about 4 GB) and convert them for PX4. Safe to run again: it only fetches what is missing.
set -u; mkdir -p ~/world_src/logs; cd ~/world_src || exit 1
get() {  # folder, repository, commit, wanted part
  [ -d "$1" ] && return
  git init -q "$1" && cd "$1" && git remote add origin "$2" && { [ -n "$4" ] && git sparse-checkout set "$4"; git fetch -q --depth 1 --filter=blob:none origin "$3" && git checkout -q FETCH_HEAD && echo "$1 ok"; }
}
( get clearpath https://github.com/clearpathrobotics/clearpath_simulator.git cabc660415ce610de11da702bcb8cf508e3f60bb clearpath_gz ) &
( get house https://github.com/aws-robotics/aws-robomaker-small-house-world.git ff9631ca6d1db9c1ba656498151464b5ab74aafe "" ) &
fuel() {  # the first load also downloads every model that the world uses
  gz fuel download -u "https://fuel.gazebosim.org/1.0/OpenRobotics/worlds/$1" > "logs/${1// /_}" 2>&1
  f=$(ls -d ~/.gz/fuel/fuel.gazebosim.org/openrobotics/worlds/"${1,,}"/*/*.sdf | tail -1); GZ_PARTITION="get_$$_$RANDOM" timeout 900 gz sim -s -r --iterations 1 "$f" >> "logs/${1// /_}" 2>&1; echo "$1 done"
}
for w in "Harmonic World" "Edifice demo" "industrial-warehouse" "Cave Circuit 08" "Urban Circuit 02" "Finals Prize Round World 07"; do fuel "$w" & [ "$(jobs -rp | wc -l)" -ge 4 ] && wait -n; done; wait
python3 -c "import trimesh, collada" 2>/dev/null || python3 -m pip install -q --user --break-system-packages "trimesh<5" pycollada "numpy<2"
cd ~/px4_worlds && python3 import_worlds.py && python3 map_worlds.py
