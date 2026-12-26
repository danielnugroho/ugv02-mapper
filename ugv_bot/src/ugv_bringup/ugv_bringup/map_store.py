"""Named SLAM snapshots on the Pi. The console supplies names, never file paths."""
import base64
import hashlib
import json
import math
import os
from pathlib import Path
import re
import sys
import tempfile
import time
import zlib

import yaml

FOLDER = Path('/root/ros2_ws/src/.ugv02-maps')
SELECTION = 'UGV02_SLAM'
PARTS = ('map.pgm', 'map.yaml', 'graph.posegraph', 'graph.data')
MAX_CELLS = 8_000_000
NAME = re.compile(r'[A-Za-z0-9][A-Za-z0-9 _-]{0,47}')


def check_name(name):
    if not isinstance(name, str) or name != name.strip() or not NAME.fullmatch(name):
        raise ValueError('Use 1–48 letters, digits, spaces, hyphens or underscores. Start with a letter or digit.')
    return name


def check_grid(w, h, resolution, origin):
    if not (type(w) is int and type(h) is int and 0 < w <= 8192 and 0 < h <= 8192
            and w*h <= MAX_CELLS and 0 < resolution < 10 and len(origin) == 3
            and all(math.isfinite(x) for x in origin)):
        raise ValueError('Invalid or oversized map.')


def write_grid(folder, grid):
    info = grid.info
    w, h = info.width, info.height
    p, q = info.origin.position, info.origin.orientation
    yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
    origin = [p.x, p.y, yaw]
    check_grid(w, h, info.resolution, origin)
    if grid.header.frame_id.lstrip('/') != 'map' or len(grid.data) != w*h or 0 not in grid.data:
        raise ValueError('No usable SLAM grid yet. Wait for the map to update.')
    # ROS stores the bottom row first. Save a standard top-down trinary PGM.
    shades = bytes(254 if i < 25 else 0 if 65 <= i <= 100 else 205 for i in range(256))
    pixels = bytes(grid.data).translate(shades)
    with (folder/'map.pgm').open('wb') as f:
        f.write(f'P5\n{w} {h}\n255\n'.encode())
        for y in reversed(range(h)):
            f.write(pixels[y*w:(y+1)*w])
    meta = dict(image='map.pgm', mode='trinary', resolution=info.resolution, origin=origin,
                negate=0, occupied_thresh=.65, free_thresh=.196)
    (folder/'map.yaml').write_text(yaml.safe_dump(meta))


def fingerprints(folder):
    result = {}
    for name in PARTS:
        path = folder/name
        if path.is_symlink() or not path.is_file() or not path.stat().st_size:
            raise ValueError('Incomplete map. Save a new snapshot.')
        digest = hashlib.sha256()
        with path.open('rb') as f:
            for block in iter(lambda: f.read(1024*1024), b''):
                digest.update(block)
        result[name] = digest.hexdigest()
    return result


def destination(name, root):
    dest = root/check_name(name)
    if root.is_symlink() or dest.is_symlink() or dest.exists() or name == 'COLCON_IGNORE':
        raise ValueError('That map already exists. Choose a new name.')
    return dest


def save(name, capture, root=FOLDER):
    """Publish the folder only once both the pose graph and preview are complete."""
    dest = destination(name, root)
    root.mkdir(mode=0o700, parents=True, exist_ok=True)
    (root/'COLCON_IGNORE').touch()
    with tempfile.TemporaryDirectory(dir=root, prefix='.saving-') as tmp:
        folder = Path(tmp)
        write_grid(folder, capture(folder/'graph'))
        (folder/'manifest.json').write_text(json.dumps(fingerprints(folder)))
        folder.rename(dest)


def map_folder(name, root):
    folder = root/check_name(name)
    if root.is_symlink() or folder.is_symlink() or not folder.is_dir():
        raise ValueError('Map not found. Refresh the map list.')
    return folder


def revision(folder):
    # A different snapshot may have acquired the same name since preview.
    info = folder.stat()
    return f'{info.st_ino}-{info.st_ctime_ns}'


def verify(folder):
    manifest = folder/'manifest.json'
    if manifest.is_symlink() or not manifest.is_file() or fingerprints(folder) != json.loads(manifest.read_text()):
        raise ValueError('Saved map files have changed. Choose another map.')


def read_grid(name, root=FOLDER):
    folder = map_folder(name, root)
    verify(folder)
    meta = yaml.safe_load((folder/'map.yaml').read_text())
    origin, res = meta['origin'], meta['resolution']
    with (folder/'map.pgm').open('rb') as f:
        magic = f.readline()
        w, h = map(int, f.readline().split())
        check_grid(w, h, res, origin)
        if magic != b'P5\n' or f.readline() != b'255\n' or len(pixels := f.read(w*h+1)) != w*h:
            raise ValueError('Invalid map preview.')
    return w, h, res, origin, pixels


def preview(name, root=FOLDER):
    w, h, res, origin, pixels = read_grid(name, root)
    # Match the console's existing /map decoder (bottom row first).
    values = pixels.translate(bytes(0 if i == 254 else 100 if i == 0 else 255 for i in range(256)))
    rows = b''.join(values[y*w:(y+1)*w] for y in reversed(range(h)))
    return [w, h, res, *origin, base64.b64encode(zlib.compress(rows)).decode()]


def slam_settings(choice, root=FOLDER):
    """Validate before starting any rover node. No fallback to an empty map."""
    if choice == {'mode': 'new'}:
        return 'sync_slam_toolbox_node', {'mode': 'mapping'}
    if not isinstance(choice, dict) or set(choice) - {'revision'} != {'mode', 'name', 'pose'}:
        raise ValueError('Invalid SLAM launch selection.')
    mode, name, pose = choice['mode'], choice['name'], choice['pose']
    if (mode not in ('continue', 'localize') or not isinstance(pose, list) or len(pose) != 3
            or not all(type(v) in (int, float) and math.isfinite(v) for v in pose)
            or abs(pose[2]) > math.pi):
        raise ValueError('Select a map, position and heading.')
    if 'revision' in choice and choice['revision'] != revision(map_folder(name, root)):
        raise ValueError('Saved map changed. Refresh and select the map again.')
    w, h, res, (ox, oy, angle), pixels = read_grid(name, root)
    dx, dy = pose[0]-ox, pose[1]-oy
    c, s = math.cos(angle), math.sin(angle)
    ix, iy = math.floor((c*dx+s*dy)/res), math.floor((-s*dx+c*dy)/res)
    if not (0 <= ix < w and 0 <= iy < h and pixels[(h-1-iy)*w+ix] == 254):
        raise ValueError('Place the rover on known free floor inside the saved map.')
    settings = dict(map_file_name=str(root/name/'graph'), map_start_pose=list(map(float, pose)),
                    map_start_at_dock=False, mode='mapping')
    if mode == 'localize':
        settings.update(mode='localization', use_map_saver=False)
        return 'localization_slam_toolbox_node', settings
    return 'sync_slam_toolbox_node', settings


def capture_graph(path):
    """One short-lived ROS client, separate from the drive loop and relay."""
    import rclpy
    from nav_msgs.msg import OccupancyGrid
    from slam_toolbox.srv import SerializePoseGraph
    from std_msgs.msg import String

    rclpy.init(args=[])
    node = rclpy.create_node('ugv_map_save_' + str(os.getpid()), enable_rosout=False)
    state = grid = None

    def drive(msg):
        nonlocal state
        state = (time.monotonic(), json.loads(msg.data).get('can_save_map') is True)

    def receive(msg):
        nonlocal grid
        grid = msg

    def wait(check, seconds, error):
        until = time.monotonic() + seconds
        while not check():
            if time.monotonic() >= until:
                raise ValueError(error)
            rclpy.spin_once(node, timeout_sec=.1)
            if state and (not state[1] or time.monotonic()-state[0] > 1.):
                raise ValueError('Park and disarm the rover before saving a map.')

    try:
        node.create_subscription(String, '/safety/drive_state', drive, 1)
        # Wait for the next published grid, not a latched frame from before parking.
        node.create_subscription(OccupancyGrid, '/map', receive, 1)
        service = node.create_client(SerializePoseGraph, '/slam_toolbox/serialize_map')
        wait(lambda: state and grid and service.service_is_ready(), 15.,
             'No live map or mapping service. Check the SLAM launch and drive state.')
        future = service.call_async(SerializePoseGraph.Request(filename=str(path)))
        wait(future.done, 45., 'SLAM did not finish saving in time.')
        result = future.result()
        if result.result != result.RESULT_SUCCESS:
            raise ValueError('SLAM could not save the pose graph. Check available space.')
        return grid
    finally:
        node.destroy_node()
        rclpy.shutdown()


def map_names():
    if FOLDER.is_symlink() or not FOLDER.is_dir():
        return []
    return sorted(d.name for d in FOLDER.iterdir() if not d.is_symlink()
                  and NAME.fullmatch(d.name) and d.name == d.name.strip()
                  and not (d/'manifest.json').is_symlink() and (d/'manifest.json').is_file())


def change_map(data):
    from .drive_relay import active_launch, launch_lock
    if not ((data.get('op') == 'rename' and set(data) == {'op', 'name', 'revision', 'new_name'}) or
            (data.get('op') == 'delete' and set(data) == {'op', 'name', 'revision'})):
        raise ValueError('Invalid map request.')
    with launch_lock():
        if active_launch():
            raise ValueError('A rover session is running. Save any work and stop the launch before managing maps.')
        folder = map_folder(data['name'], FOLDER)
        if data['revision'] != revision(folder):
            raise ValueError('Saved map changed. Refresh and select the map again.')
        # Only operate on an intact GUI snapshot. Leave other files untouched.
        if {p.name for p in folder.iterdir()} != {*PARTS, 'manifest.json'}:
            raise ValueError('Unexpected files in the map folder. Check the saved map on the Pi.')
        verify(folder)
        if data['op'] == 'rename':
            dest = destination(data['new_name'], FOLDER)
            folder.rename(dest)
            return dict(renamed=dest.name, names=map_names())
        # Remove the whole snapshot from the picker atomically before cleanup.
        with tempfile.TemporaryDirectory(dir=FOLDER, prefix='.deleting-') as tmp:
            folder.rename(Path(tmp)/'snapshot')
        return dict(deleted=folder.name, names=map_names())


def request(data):
    from .drive_relay import active_launch
    if data == {'op': 'list'}:
        if active_launch():
            return dict(active=True, names=[])
        return dict(active=False, names=map_names())
    if not isinstance(data, dict):
        raise ValueError('Invalid map request.')
    if set(data) == {'op', 'name'}:
        if data['op'] == 'preview':
            token = revision(map_folder(data['name'], FOLDER))
            return dict(grid=preview(data['name'], FOLDER), revision=token)
        if data['op'] == 'save':
            save(data['name'], capture_graph, FOLDER)
            return dict(saved=data['name'])
    if data.get('op') in ('rename', 'delete'):
        return change_map(data)
    raise ValueError('Invalid map request.')


if __name__ == '__main__':
    try:
        reply = request(json.loads(sys.stdin.buffer.read(1025)))
    except Exception as exc:
        reply = dict(error=str(exc)[:180])
    print(json.dumps(reply, allow_nan=False))
