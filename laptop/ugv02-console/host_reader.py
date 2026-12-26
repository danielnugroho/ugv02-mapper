"""Run transiently through the existing Pi SSH login. No installation or I²C writes."""
import json
import select
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import time

try:
    import smbus
except ImportError:
    smbus = None


def battery(bus_number, device):
    """Read bus voltage and signed shunt drop even if the calibration register is zero."""
    if smbus is None:
        return None
    bus = smbus.SMBus(bus_number)
    try:
        def reg(address, signed=False):
            data = bus.read_i2c_block_data(device, address, 2)
            return int.from_bytes(data, 'big', signed=signed)
        voltage = (reg(2) >> 3) * .004
        # utilities/INA219.py uses 0.01 mV per bit across the UPS's 0.01-ohm shunt.
        current = reg(1, True) * .00001 / .01
        if not (0 < voltage < 20):
            return None
        return [voltage, current, voltage*current]
    finally:
        bus.close()


def parse(text):
    def read(pattern, conv=str):
        m = re.search(pattern, text, re.M)
        return conv(m.group(1)) if m else None
    info = {
        'rail': read(r'5V input ([\d.]+)', float),
        'flags': read(r'throttled=(0x[0-9a-fA-F]+)', lambda x: int(x, 16)),
        'clock': read(r'arm (\d+) MHz', int),
        'temp': read(r'temp ([\d.]+)', float),
        'docker': read(r'ugv_brain: +(\S+)'),
        'launch': read(r'launch: +(\S+)'),
        'net': [],
        'sync': read(r'^CLOCK +(.+)$'),
        'missing': re.findall(r'!! (/dev/\S+) missing', text)
    }
    for match in re.finditer(r'^WIFI +(\S+) +(\S+) +signal +(-?\d+) dBm +tx +(.+)$', text, re.M):
        name, ip, db, rate = match.groups()
        info['net'].append([name, ip.split('/')[0], int(db), rate.strip()])
    return info


def stat_cpu():
    v = [int(x) for x in Path('/proc/stat').read_text().splitlines()[0].split()[1:9]]
    return sum(v), v[3]+v[4]


def camera_version():
    """Identify the mounted server binary once per host-reader connection."""
    try:
        return subprocess.check_output(
            ['docker', 'exec', 'ugv_brain', '/root/mediamtx', '--version'],
            stderr=subprocess.DEVNULL, text=True, timeout=2).strip()
    except (OSError, subprocess.SubprocessError):
        return ''


def observe(repo, bus_number, device):
    version = camera_version()
    last = stat_cpu()
    path = Path.home() / repo / 'utilities' / 'rover_health.sh'
    heartbeat = time.monotonic()
    while True:
        start = time.monotonic()
        if select.select([0], [], [], 0)[0]:
            if not os.read(0, 4096):
                break
            heartbeat = start
        if start-heartbeat > 10:
            break
        try:
            res = subprocess.run(['bash', str(path)], capture_output=True, text=True, timeout=4)
            out = parse(res.stdout)
            if res.returncode:
                out['warning'] = 'rover_health.sh unavailable'
        except (OSError, subprocess.TimeoutExpired):
            out = {'warning': 'Health snapshot timed out'}
        # Some Pi iw snapshots report zero even while the interface is associated.
        # Keep the IP and look for a negative dBm sample from the same interface.
        try:
            for line in Path('/proc/net/wireless').read_text().splitlines()[2:]:
                parts = line.split()
                db = int(float(parts[3]))
                for row in out.get('net', []):
                    if row[0] == parts[0].rstrip(':') and row[2] >= 0 and db < 0:
                        row[2] = db
        except (IndexError, ValueError, OSError):
            pass
        total, idle = stat_cpu()
        if total > last[0]:
            out['cpu'] = round(100*(1 - (idle-last[1])/(total-last[0])), 1)
        last = (total, idle)
        mem = {l.split(':')[0]: int(l.split()[1]) for l in Path('/proc/meminfo').read_text().splitlines()
               if l.startswith(('MemTotal:', 'MemAvailable:'))}
        disk = shutil.disk_usage('/')
        out.update(mediamtx=version,
                   ram=[(mem['MemTotal']-mem['MemAvailable'])/2**20, mem['MemTotal']/2**20],
                   disk=[disk.used/2**30, disk.total/2**30],
                   uptime=float(Path('/proc/uptime').read_text().split()[0]), load=os.getloadavg())
        try:
            out['brain'] = battery(bus_number, device)
        except (OSError, ValueError):
            out['brain'] = None
        print(json.dumps({'host': out, 'sent': time.time()}, allow_nan=False), flush=True)
        time.sleep(max(.2, 2-(time.monotonic()-start)))


if __name__ == '__main__':
    try:
        observe(sys.argv[1], int(sys.argv[2]), int(sys.argv[3]))
    except (BrokenPipeError, KeyboardInterrupt):
        pass
