"""Starts and stops the simulation and its windows. The simulation itself is started by sim.sh."""
import asyncio
import os
import re
import signal
import subprocess

from gz.transport13 import Node as GzNode

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = f'{os.path.dirname(HERE)}/sim.sh'
GPU = {'GALLIUM_DRIVER': 'd3d12', 'MESA_D3D12_DEFAULT_ADAPTER_NAME': os.environ.get('FLIGHT_STATION_GPU', 'NVIDIA')} if os.path.exists('/dev/dxg') else {}  # WSL


async def run(*cmd, timeout=20, env=None):
    p = await asyncio.create_subprocess_exec(*cmd, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, env={**os.environ, **(env or {})})
    try:
        return (await asyncio.wait_for(p.communicate(), timeout))[0].decode(errors='replace')
    except asyncio.TimeoutError:
        p.kill()
        return ''


def running_world():
    for t in GzNode().topic_list():
        if t.startswith('/world/') and t.endswith('/clock'):
            return t.split('/')[2]


async def session():
    """World and drone of a running simulation, also one that was started from a terminal."""
    out = await run('tmux', 'list-panes', '-t', 'px4sim', '-F', '#{pane_start_command}', timeout=5)
    m = re.search(r'PX4_GZ_WORLD=(\S+).*?(?:PX4_SIM_MODEL=|px4_sitl )gz_(\w+)', out.replace('\n', ' '))
    return (m[1], m[2]) if m else None


async def errors():
    out = await run('tmux', 'capture-pane', '-p', '-S', '-200', '-t', 'px4sim:sim.0', timeout=5)
    return [x.strip() for x in out.splitlines() if 'ERROR' in x][-3:]


class Helpers:
    """Programs next to the simulation: RViz, mapping, sensor reader."""

    def __init__(self):
        self.p = {}

    def on(self, name):
        return name in self.p and self.p[name].poll() is None

    def start(self, name, *cmd, env=None):
        if not self.on(name):
            os.makedirs(f'{HERE}/data', exist_ok=True)
            with open(f'{HERE}/data/{name}.log', 'w') as log:
                self.p[name] = subprocess.Popen(cmd, stdin=subprocess.DEVNULL, stdout=log, stderr=log, start_new_session=True, env={**os.environ, **(env or {})})

    def stop(self, *names):
        for n in names or list(self.p):
            p = self.p.pop(n, None)
            if p and p.poll() is None:
                os.killpg(p.pid, signal.SIGINT)
                try:
                    p.wait(3)
                except subprocess.TimeoutExpired:
                    os.killpg(p.pid, signal.SIGKILL)
                    p.wait()


def memory():
    m = {k: int(v.split()[0]) for k, v in (x.split(':') for x in open('/proc/meminfo'))}
    return {'free': m['MemAvailable'] // 1024, 'total': m['MemTotal'] // 1024}
