#!/bin/bash
# Installs everything Flight Station needs, on Ubuntu 24.04 (also inside WSL): ROS 2 Jazzy, Gazebo Harmonic, PX4 v1.18, the
# maps and the drones. About 25 GB and one to three hours, most of it downloads and compiling.
# Safe to run again: every step is skipped once it is done.
#   setup/install.sh            everything
#   setup/install.sh worlds     only the steps named: ros px4 agent messages engine worlds drones
set -euo pipefail
here=$(dirname "$(readlink -f "$0")"); root=$(dirname "$here"); W=~/px4_worlds; J=${JOBS:-$(( $(free -g | awk '/Mem/{print $2}') / 2 + 1 ))}
[ "$(id -u)" = 0 ] && { echo "Run this as your normal user, not as root. It asks for sudo when it needs it."; exit 1; }
grep -q 'VERSION_ID="24.04"' /etc/os-release || { echo "This needs Ubuntu 24.04."; exit 1; }
say() { printf '\n\033[1m== %s\033[0m\n' "$*"; }
A="sudo DEBIAN_FRONTEND=noninteractive apt-get -y -q -o DPkg::Lock::Timeout=300 -o Acquire::Retries=5"

ros() {
  [ -f /opt/ros/jazzy/setup.bash ] && dpkg -s ros-jazzy-ros-gz python3-aiohttp tmux >/dev/null 2>&1 && return
  $A update; $A install locales software-properties-common curl gnupg git
  sudo locale-gen en_US.UTF-8 >/dev/null; sudo add-apt-repository -y -n universe >/dev/null
  sudo curl -fsSL --retry 5 https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
  echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu noble main" | sudo tee /etc/apt/sources.list.d/ros2.list >/dev/null
  $A update; $A install ros-jazzy-desktop ros-dev-tools ros-jazzy-ros-gz build-essential cmake ninja-build ccache python3-pip python3-aiohttp python3-aiodns tmux
}

px4() {
  [ -x ~/PX4-Autopilot/build/px4_sitl_default/bin/px4 ] && return
  [ -d ~/PX4-Autopilot/.git ] || git clone -q -b v1.18.0 --filter=blob:none https://github.com/PX4/PX4-Autopilot.git ~/PX4-Autopilot
  git -C ~/PX4-Autopilot submodule update --init --recursive --filter=blob:none --jobs 8
  bash ~/PX4-Autopilot/Tools/setup/ubuntu.sh --no-nuttx
  # OpenCV, cv_bridge and SciPy of Ubuntu need numpy 1.x
  python3 -m pip install -q --user --break-system-packages "pandas<3" "numpy<2"
  make -C ~/PX4-Autopilot px4_sitl_default -j"$J"
}

agent() {
  command -v MicroXRCEAgent >/dev/null && return
  [ -d ~/Micro-XRCE-DDS-Agent ] || git clone -q -b v2.4.3 https://github.com/eProsima/Micro-XRCE-DDS-Agent.git ~/Micro-XRCE-DDS-Agent
  cmake -S ~/Micro-XRCE-DDS-Agent -B ~/Micro-XRCE-DDS-Agent/build -DCMAKE_BUILD_TYPE=Release
  make -C ~/Micro-XRCE-DDS-Agent/build -j"$J"; sudo make -C ~/Micro-XRCE-DDS-Agent/build install; sudo ldconfig /usr/local/lib/
}

messages() {
  [ -f ~/ws_px4/install/local_setup.bash ] && return
  mkdir -p ~/ws_px4/src; [ -d ~/ws_px4/src/px4_msgs ] || git clone -q -b release/1.18 https://github.com/PX4/px4_msgs.git ~/ws_px4/src/px4_msgs
  ( set +u; source /opt/ros/jazzy/setup.bash; cd ~/ws_px4; MAKEFLAGS=-j$J colcon build --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF )
}

engine() {
  python3 -c 'import trimesh, collada, fast_simplification, rtree' 2>/dev/null || python3 -m pip install -q --user --break-system-packages "trimesh<5" pycollada fast-simplification rtree "numpy<2"
  mkdir -p $W/studio/data
  if [ "$root" != "$W" ] && [ -d "$root/engine" ]; then
    if [ ! -f "$root/engine/studio/flightcore.so" ]; then  # the released apps carry it ready-made
      command -v cargo >/dev/null || [ -x ~/.cargo/bin/cargo ] || curl -fsSL https://sh.rustup.rs | sh -s -- -y --profile minimal
      bash "$root/engine/studio/core/build.sh"
    fi
    cp -r "$root/engine/." $W/
  fi
  chmod +x $W/*.sh $W/studio/*.sh
}

worlds() {
  cd $W; export PATH=$PATH:/opt/ros/jazzy/opt/gz_tools_vendor/bin
  [ -f truth/forest_dense.json ] || python3 generate_worlds.py
  [ -f truth/lake_house.json ] || ./fetch-worlds.sh
  ( set +u; source /opt/ros/jazzy/setup.bash; cd studio; for j in ../truth/*.json; do k=$(basename "$j" .json); [ -f "data/$k.mesh" ] || echo "$k"; done | xargs -r -P 3 -I{} python3 preview.py {} )
}

drones() { ( set +u; source /opt/ros/jazzy/setup.bash; cd $W; for k in $(python3 -c 'import make_drones; print(*make_drones.DRONES)'); do [ -f "drones/$k/drone.json" ] || python3 make_drones.py "$k"; done ); }

for step in ${@:-ros px4 agent messages engine worlds drones}; do say "$step"; $step; done
say "Done. Start Flight Station now."
