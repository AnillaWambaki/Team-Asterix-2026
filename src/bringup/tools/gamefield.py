"""
Gamefield geometry shared by the test tools.

Loads the gamefield STL in Gazebo *world* coordinates (same pose as
the original robot_2 gamefield.world: mesh link pose + 270 deg yaw; mesh vendored
in tools/data/Gamefield.stl)
and rasterizes it into occupancy grids.

Heights (world z): floor top 0.05, walls 0.53, station block 0.63,
ramps 0.08-0.10, dynamic gate arm 0.23-0.37 (+ sign to 0.70).
"""

import os
import struct

import numpy as np

# Gazebo world <- mesh: scale 0.001, link pose, then the world's include yaw
MESH_SCALE = 0.001
LINK_OFFSET = np.array([0.135886, 6.443587, 0.789877])
WORLD_YAW = 4.7124

# The dynamic gate (barrier arm + post + sign) spans the long left corridor.
# Everything between the corridor walls inside this box, above the floor.
GATE_BOX = {'x': (-1.47, -0.83), 'y': (-1.70, -1.40), 'zmin': 0.06}

# Raster used by the tools: 1 cm cells covering the whole field
GRID = {'res': 0.01, 'x0': -1.6, 'y0': -3.1, 'nx': 321, 'ny': 621}


def field_mesh_path():
    # the original gamefield mesh (from robot_2_description), vendored with the tools
    return os.path.join(os.path.dirname(os.path.abspath(__file__)), 'data', 'Gamefield.stl')


def load_stl(path):
    """Binary STL -> (n, 3, 3) float array of triangle vertices."""
    with open(path, 'rb') as f:
        d = f.read()
    n = struct.unpack('<I', d[80:84])[0]
    rec = np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')])
    return np.frombuffer(d[84:84 + n * 50], dtype=rec)['v'].reshape(-1, 3, 3).astype(float)


def write_stl(path, tris):
    tris = np.asarray(tris, dtype=np.float32)
    rec = np.zeros(len(tris), dtype=np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')]))
    nrm = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    nrm /= np.linalg.norm(nrm, axis=1, keepdims=True) + 1e-12
    rec['n'] = nrm
    rec['v'] = tris.reshape(-1, 9)
    with open(path, 'wb') as f:
        f.write(b'asterixbot tools'.ljust(80, b'\0'))
        f.write(struct.pack('<I', len(tris)))
        f.write(rec.tobytes())


def world_yaw_matrix():
    c, s = np.cos(WORLD_YAW), np.sin(WORLD_YAW)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def mesh_to_world(tris_mesh):
    return (tris_mesh * MESH_SCALE + LINK_OFFSET) @ world_yaw_matrix().T


def load_field_world():
    """All field triangles in world coordinates."""
    return mesh_to_world(load_stl(field_mesh_path()))


def gate_mask(w):
    lo, hi = w.min(1), w.max(1)
    return ((lo[:, 0] > GATE_BOX['x'][0]) & (hi[:, 0] < GATE_BOX['x'][1]) &
            (hi[:, 1] > GATE_BOX['y'][0]) & (lo[:, 1] < GATE_BOX['y'][1]) &
            (hi[:, 2] > GATE_BOX['zmin']))


def _cells(p):
    i = np.round((p[..., 1] - GRID['y0']) / GRID['res']).astype(int)
    j = np.round((p[..., 0] - GRID['x0']) / GRID['res']).astype(int)
    return i, j


def rasterize(w, min_height=0.2, include_gate=True, ramp_edges=False):
    """
    Boolean (ny, nx) grid of cells covered by triangles taller than
    min_height (world z). ramp_edges=True instead marks only the vertical
    3-5 cm drops at the sides of the ramps (what blocks the wheels).
    """
    from matplotlib.path import Path
    res, nx, ny = GRID['res'], GRID['nx'], GRID['ny']
    occ = np.zeros((ny, nx), bool)
    if not include_gate:
        w = w[~gate_mask(w)]
    gx, gy = np.meshgrid(GRID['x0'] + np.arange(nx) * res, GRID['y0'] + np.arange(ny) * res)
    pts = np.c_[gx.ravel(), gy.ravel()]
    for t in w:
        zt = t[:, 2]
        if ramp_edges:
            if zt.max() > 0.2 or zt.max() - zt.min() < 0.025:
                continue
        elif zt.max() < min_height:
            continue
        tri = t[:, :2]
        vertical = abs(np.cross(tri[1] - tri[0], tri[2] - tri[0])) < 1e-8
        if vertical:
            for a, b in ((0, 1), (1, 2), (0, 2)):
                s = np.linspace(0, 1, 200)[:, None]
                i, j = _cells(tri[a] + (tri[b] - tri[a]) * s)
                ok = (i >= 0) & (i < ny) & (j >= 0) & (j < nx)
                occ[i[ok], j[ok]] = True
        elif not ramp_edges:
            lo, hi = tri.min(0), tri.max(0)
            m = ((pts[:, 0] >= lo[0] - res) & (pts[:, 0] <= hi[0] + res) &
                 (pts[:, 1] >= lo[1] - res) & (pts[:, 1] <= hi[1] + res))
            if m.any():
                idx = np.where(m)[0][Path(tri).contains_points(pts[m], radius=res)]
                occ.ravel()[idx] = True
    return occ


def cell_of(x, y):
    i, j = _cells(np.array([x, y]))
    return int(i), int(j)


def world_of(i, j):
    return GRID['x0'] + j * GRID['res'], GRID['y0'] + i * GRID['res']
