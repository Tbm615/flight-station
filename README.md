# Flight Station

A desktop control station for drone simulations with [PX4](https://px4.io), [ROS 2](https://www.ros.org) and [Gazebo](https://gazebosim.org). Choose a map and a drone, click a route into the 3D map, pick a path planner and fly.

It is a native program in Rust for Windows and Linux. No browser is involved.

![A drone circles the lake house on a planned route](docs/flight.jpg)

## What it does

- **3D map**: click to place way points, drag to move them, cut the map open at any height to look into caves and buildings.
- **Path planning**: 12 planners (A\*, Theta\*, Dijkstra, fast marching, CHOMP, RRT-Connect, RRT\*, PRM\*, FMT\*, particle swarm and more), a comparison of all of them on your route, and your own planner as a Python file.
- **Speed**: set it before or during the flight. The drone brakes by itself in narrow places and in turns.
- **Flying by hand**: keyboard, sticks on the screen, or a game controller. It can keep the drone away from obstacles.
- **3D mapping**: a smooth surface from lidar or depth camera, live in the app and in RViz, and saved as `.ply`.
- **16 maps**, from a lake house to the caves of the DARPA challenge. Import more from Gazebo Fuel or as `.glb`, `.obj`, `.dae`, `.stl`, `.ply`.
- **22 drones** with four or six rotors, from 0.5 to 5.4 kg. Build your own from 14 frames and 5 sensors.
- **What collides**: shows the collision shape of the drone as Gazebo uses it.
- **Flight log**: planned and flown route, closest distance to an obstacle, replay.

| 3D scan of a cave with lidar | Drone library |
|---|---|
| ![The scanned part of the Jenolan cave](docs/scan.jpg) | ![Drones with their sensors](docs/drones.jpg) |

## Install the app

Download it from [Releases](../../releases):

| System | File |
|---|---|
| Windows 11 | `FlightStation-windows-x64.exe`, no installation needed |
| Ubuntu, Debian | `flight-station_…_amd64.deb`, then `sudo apt install ./flight-station_*_amd64.deb` |
| Other Linux | `flight-station-…-linux-x64.tar.gz` |

Windows may warn about an unknown publisher, because the program is not signed.

## Install the simulation

PX4, ROS 2 and Gazebo run on Ubuntu 24.04. On Windows that is WSL, and the app starts it by itself. You need about 25 GB of free space, 16 GB of memory and a graphics card.

**Windows**: open PowerShell in the `setup` folder of this repository. If Ubuntu 24.04 was not there yet, run it a second time after you have chosen a user name.

```powershell
powershell -ExecutionPolicy Bypass -File .\install.ps1
```

**Ubuntu 24.04**:

```bash
git clone https://github.com/Tbm615/flight-station.git
flight-station/setup/install.sh
```

The script installs ROS 2 Jazzy, Gazebo Harmonic, PX4 v1.18 and the Micro XRCE-DDS Agent, downloads about 4 GB of maps and models, and prepares them. It skips what is already there, so you can run it again after an interruption. Its steps come from an installation that works, but the script as a whole has not been run on an empty computer yet.

## Your own planner

In the app: *Planner*, *Get the template*. Write one function:

```python
def plan(space, start, goal, p):
    """Returns points [x, y, z] from start to goal, or None when there is no way."""
    return space.find('a_star', start, goal, p)
```

Add the file with *Add a .py file*. It runs with your rights on your computer, so only add files that you trust.

## How it is built

```
app/      the program: Rust, egui, OpenGL. Contains the engine and puts it in place.
engine/   runs next to the simulation on Linux
  studio/       flies the drone (ROS 2), plans routes, builds the 3D map; Python with Rust inside
  studio/core/  the heavy computing: mapping, distances, planners (Rust, PyO3)
  *.py, *.sh    maps, drones, and sim.sh, which starts PX4 and Gazebo
setup/    installs the simulation
```

App and engine talk over a WebSocket on `127.0.0.1:8717`. The engine refuses requests from websites and from other computers.

Build it yourself with [Rust](https://rustup.rs):

```bash
engine/studio/core/build.sh          # on Ubuntu 24.04
cd app && cargo build --release      # Linux needs libudev-dev
app/build-wsl.sh both                # Linux app and Windows exe from one Ubuntu
```

Useful settings:

| Environment variable | Effect |
|---|---|
| `FLIGHT_STATION_GPU` | name of the graphics card for Gazebo in WSL, default `NVIDIA` |
| `FLIGHT_STATION_PORT` and `PORT` | port of the app and of the engine, default 8717 |
| `FLIGHT_STATION_KEEP_ENGINE=1` | do not replace the installed engine, for work on it |

## Tests

```bash
~/px4_worlds/test-worlds.sh          # flies the reference route of every map
~/px4_worlds/test-drones.sh          # flies every drone
```

## Sources

Maps and drone models are not part of this repository. The setup downloads them from their authors; see [THIRD-PARTY.md](THIRD-PARTY.md).
