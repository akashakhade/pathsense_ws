"""2D occupancy grid with Nav2-compatible PGM/YAML input and output.

Cell values follow nav_msgs/OccupancyGrid: 0 = free, 100 = occupied, -1 = unknown.
Row 0 of `data` is the BOTTOM row of the map (smallest y), as in ROS; the PGM image is
written top-down, as map_server expects.
"""
import math
import os

import numpy as np
import yaml

FREE, OCC, UNKNOWN = 0, 100, -1

# PGM grey values. 127 for unknown keeps (255-127)/255 = 0.50 between free_thresh 0.25
# and occupied_thresh 0.65, so map_server reads it back as unknown.
PGM_FREE, PGM_OCC, PGM_UNKNOWN = 254, 0, 127


class Grid:
    def __init__(self, data, resolution, origin):
        self.data = np.asarray(data, dtype=np.int8)
        self.res = float(resolution)
        self.origin = (float(origin[0]), float(origin[1]))   # world (x, y) of cell (0, 0) corner

    # ------------------------------------------------------------ geometry
    @property
    def shape(self):
        return self.data.shape          # (rows = ny, cols = nx)

    @property
    def extent(self):
        """(xmin, xmax, ymin, ymax) in world metres."""
        ny, nx = self.shape
        x0, y0 = self.origin
        return x0, x0 + nx * self.res, y0, y0 + ny * self.res

    def world_to_cell(self, x, y):
        """Return (row, col) as int arrays (or ints). No bounds check."""
        c = np.floor((np.asarray(x) - self.origin[0]) / self.res).astype(int)
        r = np.floor((np.asarray(y) - self.origin[1]) / self.res).astype(int)
        return r, c

    def cell_to_world(self, r, c):
        x = self.origin[0] + (np.asarray(c) + 0.5) * self.res
        y = self.origin[1] + (np.asarray(r) + 0.5) * self.res
        return x, y

    def inside(self, r, c):
        ny, nx = self.shape
        r, c = np.asarray(r), np.asarray(c)
        return (r >= 0) & (r < ny) & (c >= 0) & (c < nx)

    def value_at(self, x, y, default=UNKNOWN):
        r, c = self.world_to_cell(x, y)
        r, c = np.atleast_1d(r), np.atleast_1d(c)
        out = np.full(r.shape, default, dtype=np.int16)
        ok = self.inside(r, c)
        out[ok] = self.data[r[ok], c[ok]]
        return out

    # ------------------------------------------------------------ masks
    def occupied(self):
        return self.data == OCC

    def free(self):
        return self.data == FREE

    def unknown(self):
        return self.data == UNKNOWN

    def copy(self):
        return Grid(self.data.copy(), self.res, self.origin)

    # ------------------------------------------------------------ I/O
    def save(self, yaml_path, comment=None):
        """Write <name>.pgm + <name>.yaml (trinary mode) for nav2_map_server."""
        base = os.path.splitext(yaml_path)[0]
        pgm_path = base + '.pgm'
        img = np.full(self.shape, PGM_UNKNOWN, dtype=np.uint8)
        img[self.data == FREE] = PGM_FREE
        img[self.data == OCC] = PGM_OCC
        img = img[::-1]                  # top row of the image = largest y
        ny, nx = img.shape
        with open(pgm_path, 'wb') as f:
            f.write(f'P5\n# pathsense_core\n{nx} {ny}\n255\n'.encode())
            f.write(img.tobytes())
        meta = {
            'image': os.path.basename(pgm_path),
            'mode': 'trinary',
            'resolution': self.res,
            'origin': [round(self.origin[0], 4), round(self.origin[1], 4), 0.0],
            'negate': 0,
            'occupied_thresh': 0.65,
            'free_thresh': 0.25,
        }
        with open(yaml_path, 'w') as f:
            if comment:
                for line in comment.strip().splitlines():
                    f.write(f'# {line}\n')
            yaml.safe_dump(meta, f, default_flow_style=None, sort_keys=False)
        return yaml_path

    @classmethod
    def load(cls, yaml_path):
        meta = yaml.safe_load(open(yaml_path))
        img_path = meta['image']
        if not os.path.isabs(img_path):
            img_path = os.path.join(os.path.dirname(os.path.abspath(yaml_path)), img_path)
        img = read_pgm(img_path).astype(np.float64)
        p = img / 255.0 if meta.get('negate', 0) else (255.0 - img) / 255.0
        data = np.full(img.shape, UNKNOWN, dtype=np.int8)
        data[p > meta.get('occupied_thresh', 0.65)] = OCC
        data[p < meta.get('free_thresh', 0.25)] = FREE
        origin = meta.get('origin', [0.0, 0.0, 0.0])
        if len(origin) > 2 and abs(origin[2]) > 1e-9:
            raise ValueError(f'{yaml_path}: rotated map origins are not supported')
        return cls(data[::-1].copy(), meta['resolution'], origin[:2])

    @classmethod
    def from_msg(cls, msg):
        """Build from nav_msgs/OccupancyGrid (origin yaw must be ~0)."""
        info = msg.info
        q = info.origin.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        if abs(yaw) > 1e-6:
            raise ValueError('rotated OccupancyGrid origins are not supported')
        data = np.asarray(msg.data, dtype=np.int16).reshape(info.height, info.width)
        data = np.where(data < 0, UNKNOWN, np.where(data >= 50, OCC, FREE)).astype(np.int8)
        return cls(data, info.resolution, (info.origin.position.x, info.origin.position.y))

    def fill_msg(self, msg):
        """Fill a nav_msgs/OccupancyGrid (header must be set by the caller)."""
        ny, nx = self.shape
        msg.info.resolution = self.res
        msg.info.width, msg.info.height = nx, ny
        msg.info.origin.position.x, msg.info.origin.position.y = self.origin
        msg.info.origin.orientation.w = 1.0
        msg.data = self.data.astype(np.int8).ravel().tolist()
        return msg


def read_pgm(path):
    """Read a binary (P5) or ASCII (P2) 8-bit PGM file."""
    with open(path, 'rb') as f:
        raw = f.read()
    tokens, i = [], 0
    while len(tokens) < 4:
        while raw[i:i + 1].isspace():
            i += 1
        if raw[i:i + 1] == b'#':
            while raw[i:i + 1] not in (b'\n', b''):
                i += 1
            continue
        j = i
        while not raw[j:j + 1].isspace():
            j += 1
        tokens.append(raw[i:j])
        i = j
    magic, nx, ny, maxval = tokens[0], int(tokens[1]), int(tokens[2]), int(tokens[3])
    if maxval > 255:
        raise ValueError(f'{path}: 16-bit PGM not supported')
    if magic == b'P5':
        data = np.frombuffer(raw[i + 1:i + 1 + nx * ny], dtype=np.uint8)
    elif magic == b'P2':
        data = np.array(raw[i:].split(), dtype=np.uint8)[:nx * ny]
    else:
        raise ValueError(f'{path}: not a PGM file')
    return data.reshape(ny, nx)
