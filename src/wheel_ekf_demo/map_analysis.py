"""Immutable map snapshots, four-connected regions and portable exports.

No ROS imports. Grid rows run bottom to top; world coordinates are metres.
"""
import base64
import csv
from datetime import datetime, timezone
import io
import json
import math
import zipfile

import numpy as np

MAX_CELLS = 4_000_000
FREE_MAX = 25
OCCUPIED_MIN = 65


def validate_map(grid, meta):
    grid = np.asarray(grid)
    if grid.ndim != 2 or not grid.size or grid.size > MAX_CELLS:
        raise ValueError('Map must contain 1..4,000,000 cells')
    if grid.shape != (meta['height'], meta['width']):
        raise ValueError('Map dimensions do not match data')
    if not np.issubdtype(grid.dtype, np.integer) or np.any((grid < -1) | (grid > 100)):
        raise ValueError('Occupancy values must be integers -1..100')
    if not all(math.isfinite(meta[k]) for k in ('resolution', 'ox', 'oy', 'yaw')) or meta['resolution'] <= 0:
        raise ValueError('Invalid map geometry')


def masks(grid):
    return {'mapped': grid >= 0, 'free': (grid >= 0) & (grid <= FREE_MAX),
            'occupied': grid >= OCCUPIED_MIN, 'uncertain': (grid > FREE_MAX) & (grid < OCCUPIED_MIN),
            'unknown': grid < 0}


def cell_world(col, row, meta):
    x = (np.asarray(col) + .5) * meta['resolution']
    y = (np.asarray(row) + .5) * meta['resolution']
    c, s = math.cos(meta['yaw']), math.sin(meta['yaw'])
    return meta['ox'] + c*x - s*y, meta['oy'] + s*x + c*y


def scan_points(ranges, angle_min, angle_increment, range_min, range_max, translation, quaternion):
    """Project valid laser returns using the TF at the scan acquisition stamp."""
    if not all(math.isfinite(v) for v in (angle_min, angle_increment, range_min, range_max,
                                          *translation, *quaternion)) or range_max <= range_min:
        raise ValueError('Invalid scan geometry')
    if len(ranges) > 100_000:
        raise ValueError('Scan exceeds 100,000 rays')
    qx, qy, qz, qw = quaternion
    norm = math.sqrt(qx*qx+qy*qy+qz*qz+qw*qw)
    if norm < 1e-6:
        raise ValueError('Invalid scanner transform quaternion')
    qx, qy, qz, qw = (v/norm for v in quaternion)
    r00, r01 = 1-2*(qy*qy+qz*qz), 2*(qx*qy-qz*qw)
    r10, r11 = 2*(qx*qy+qz*qw), 1-2*(qx*qx+qz*qz)
    values = np.asarray(ranges, dtype=float)
    angles = angle_min+np.arange(len(values))*angle_increment
    valid = np.isfinite(values)&(values >= range_min)&(values < range_max)&(values > 0)
    x, y = values[valid]*np.cos(angles[valid]), values[valid]*np.sin(angles[valid])
    points = np.column_stack((translation[0]+r00*x+r01*y, translation[1]+r10*x+r11*y))
    if not np.all(np.isfinite(points)):
        raise ValueError('Non-finite transformed scan')
    return points.tolist()


def totals(grid, resolution):
    return {name: {'cells': int(mask.sum()), 'area_m2': int(mask.sum())*resolution**2}
            for name, mask in masks(grid).items()}


def components(mask, resolution):
    """Row-run union/find, four-neighbour connectivity. No SciPy dependency."""
    height, width = mask.shape
    parent, runs = [], []

    def root(a):
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a

    previous = []
    for row in range(height):
        padded = np.pad(mask[row].astype(np.int8), (1, 1))
        changes = np.diff(padded)
        starts, ends = np.flatnonzero(changes == 1), np.flatnonzero(changes == -1)
        current, cursor = [], 0
        for start, end in zip(starts.tolist(), ends.tolist()):
            label = len(parent)
            parent.append(label)
            runs.append((label, row, start, end))
            while cursor < len(previous) and previous[cursor][1] <= start:
                cursor += 1
            j = cursor
            while j < len(previous) and previous[j][0] < end:
                parent[root(previous[j][2])] = root(label)
                j += 1
            current.append((start, end, label))
        previous = current
    grouped = {}
    for label, row, start, end in runs:
        identifier = root(label)
        region = grouped.setdefault(identifier, {'cells': 0, 'min_col': start, 'max_col': end-1,
            'min_row': row, 'max_row': row, 'touches_boundary': False})
        region['cells'] += end-start
        region['min_col'] = min(region['min_col'], start)
        region['max_col'] = max(region['max_col'], end-1)
        region['max_row'] = max(region['max_row'], row)
        region['touches_boundary'] |= row in (0, height-1) or start == 0 or end == width
    regions = sorted(grouped.values(), key=lambda r: (-r['cells'], r['min_row'], r['min_col']))
    for index, region in enumerate(regions, 1):
        region.update(id=index, area_m2=region['cells']*resolution**2)
    return regions


def snapshot_payload(grid, meta, state, scan=None):
    validate_map(grid, meta)
    return {'schema': 'swarm-map-snapshot-v1', 'created_utc': datetime.now(timezone.utc).isoformat(),
        'frame': 'map', 'map': dict(meta, grid_b64=base64.b64encode(grid.astype(np.int8).tobytes()).decode(),
            encoding='int8-row-major-bottom-up'),
        'state': state, 'scan': scan, 'totals': totals(grid, meta['resolution']),
        'definitions': {'connectivity': 4, 'free_max': FREE_MAX, 'occupied_min': OCCUPIED_MIN,
            'mapped': 'All observed cells (free, occupied and uncertain). Not traversable area.',
            'unknown': 'Unknown cells inside this finite map rectangle only; exterior size is unknown.',
            'point_cloud': 'Occupied grid-cell centres, not raw historical LiDAR returns.',
            'scan': 'Latest available map-transformed LiDAR scan, not accumulated scan history.'}}


def unpack(payload):
    if payload.get('schema') != 'swarm-map-snapshot-v1':
        raise ValueError('Unsupported snapshot schema')
    meta = payload['map']
    width, height = meta['width'], meta['height']
    if type(width) is not int or type(height) is not int or min(width, height) <= 0 or width*height > MAX_CELLS:
        raise ValueError('Invalid map dimensions')
    raw = base64.b64decode(meta['grid_b64'], validate=True)
    if len(raw) != width*height:
        raise ValueError('Invalid grid length')
    grid = np.frombuffer(raw, dtype=np.int8).reshape(height, width)
    validate_map(grid, meta)
    return grid, meta


def offline_html(template, payload):
    # Base64 prevents snapshot strings, e.g. a status containing </script>, from becoming HTML.
    embedded = base64.b64encode(json.dumps(payload, separators=(',', ':'), allow_nan=False).encode()).decode()
    return template.replace('const EMBEDDED = null;', 'const EMBEDDED = JSON.parse(new TextDecoder().decode(Uint8Array.from(atob('+json.dumps(embedded)+'),c=>c.charCodeAt(0))));', 1)


def export_zip(payload, template):
    grid, meta = unpack(payload)
    buffer = io.BytesIO()
    with zipfile.ZipFile(buffer, 'w', zipfile.ZIP_DEFLATED) as archive:
        archive.writestr('snapshot.json', json.dumps(payload, separators=(',', ':'), allow_nan=False))
        archive.writestr('viewer.html', offline_html(template, payload))
        rows, cols = np.nonzero(grid >= OCCUPIED_MIN)
        x, y = cell_world(cols, rows, meta)
        with archive.open('occupied_points.csv', 'w') as raw:
            with io.TextIOWrapper(raw, encoding='utf-8', newline='') as text:
                writer = csv.writer(text)
                writer.writerow(('x_m', 'y_m', 'occupancy', 'column', 'row'))
                writer.writerows((f'{a:.8f}', f'{b:.8f}', int(grid[r, c]), int(c), int(r))
                    for a, b, r, c in zip(x, y, rows, cols))
        cloud = payload.get('scan')
        if cloud:
            with archive.open('latest_scan_points.csv', 'w') as raw:
                with io.TextIOWrapper(raw, encoding='utf-8', newline='') as text:
                    writer = csv.writer(text)
                    writer.writerow(('x_m', 'y_m'))
                    writer.writerows(cloud['points'])
        with archive.open('regions.csv', 'w') as raw:
            with io.TextIOWrapper(raw, encoding='utf-8', newline='') as text:
                fields = ['kind', 'id', 'cells', 'area_m2', 'touches_boundary', 'min_col', 'max_col', 'min_row', 'max_row']
                writer = csv.DictWriter(text, fieldnames=fields)
                writer.writeheader()
                for name, mask in masks(grid).items():
                    for region in components(mask, meta['resolution']):
                        writer.writerow(dict(region, kind=name))
        archive.writestr('README.txt', 'Open viewer.html directly in a browser. No server or internet required.\n'
            'Distances use the map coordinate system in metres. Areas = cell count * resolution squared.\n'
            'Regions use FOUR-neighbour connectivity. Mapped includes obstacles and uncertain cells.\n'
            'Unknown area is restricted to map bounds; boundary-touching unknown regions may extend outside.\n'
            'occupied_points.csv is derived from occupied grid-cell centres, not raw historical scans.\n'
            'latest_scan_points.csv, when present, contains only the most recent transformed scan.\n'
            'No cells outside the grid are assumed free or occupied. No map smoothing is applied.\n'
            'A connected free region is not necessarily a room or a traversable region for this robot.\n'
            'Measurements inherit SLAM/odometry error and map resolution; this is not survey equipment.\n')
    return buffer.getvalue()
