#!/usr/bin/env python3
"""level_map: rotate a map PCD so its floor is level (map z = gravity up).

A map whose floor and ceiling tilt together by the same angle is not warped: its frame was
started with a slightly wrong "up" (FAST-LIO takes gravity from the first IMU samples). One
rotation undoes that exactly. This fits the floor plane, rotates every point about the origin
(the mapping start, i.e. the takeoff spot, so heights there stay as they were) by the smallest
rotation that makes the floor normal vertical (no turn about z), and writes a new PCD with every
field kept. The input file is not touched.

Floor fit: the lowest surface of each 0.5 m cell, a plane fitted with shrinking outlier bands
(furniture tops and stray points through glass drop out), then refined on the floor points
themselves. The band follows the plane, so a floor that climbs 0.5 m across the map is found
everywhere -- a fixed height band would miss its high end.

usage: level_map.py <in.pcd> [<out.pcd>]      (default out: <in>_level.pcd)
"""
import os
import sys

import numpy as np

PCD_TYPES = {('F', 4): '<f4', ('F', 8): '<f8', ('U', 1): 'u1', ('U', 2): '<u2', ('U', 4): '<u4',
             ('I', 1): 'i1', ('I', 2): '<i2', ('I', 4): '<i4'}
CELL = 0.5          # m, floor/ceiling sampling grid
FIT_SAMPLE = 4000000


def read_pcd(path):
    """Header lines (bytes) and the points as a writable structured array (binary PCD)."""
    with open(path, 'rb') as f:
        header, hdr = [], {}
        while True:
            line = f.readline()
            header.append(line)
            s = line.decode('ascii', 'replace').strip()
            if not s or s.startswith('#'):
                continue
            k, *v = s.split()
            hdr[k.upper()] = v
            if k.upper() == 'DATA':
                break
        if hdr['DATA'][0] != 'binary':
            sys.exit('only binary PCDs are supported (this one is %s)' % hdr['DATA'][0])
        names, n = hdr['FIELDS'], int(hdr['POINTS'][0])
        counts = [int(c) for c in hdr.get('COUNT', ['1'] * len(names))]
        dt = np.dtype([(nm, PCD_TYPES[(t, int(sz))], (c,)) if c > 1 else (nm, PCD_TYPES[(t, int(sz))])
                       for nm, t, sz, c in zip(names, hdr['TYPE'], hdr['SIZE'], counts)])
        arr = np.frombuffer(f.read(n * dt.itemsize), dtype=dt, count=n).copy()
    return header, arr


def cell_percentile(x, y, z, q, min_n=20):
    """Per CELL x CELL cell: centre x, y and the q-th percentile of z."""
    ix = np.floor(x / CELL).astype(np.int64)
    iy = np.floor(y / CELL).astype(np.int64)
    key = (ix - ix.min()) * (iy.max() - iy.min() + 1) + (iy - iy.min())
    order = np.lexsort((z, key))
    k, zs = key[order], z[order]
    starts = np.r_[0, np.nonzero(np.diff(k))[0] + 1]
    ends = np.r_[starts[1:], len(k)]
    cnt = ends - starts
    ok = cnt >= min_n
    pick = starts[ok] + np.minimum(cnt[ok] - 1, (q / 100.0 * (cnt[ok] - 1)).astype(np.int64))
    first = order[starts[ok]]
    return (ix[first] + 0.5) * CELL, (iy[first] + 0.5) * CELL, zs[pick]


def robust_plane(x, y, z, bands=(0.5, 0.3, 0.15, 0.08)):
    """z = a x + b y + c, refitted while the inlier band shrinks."""
    keep = np.ones(len(z), bool)
    for band in bands:
        A = np.c_[x[keep], y[keep], np.ones(keep.sum())]
        coef, *_ = np.linalg.lstsq(A, z[keep], rcond=None)
        r = z - (coef[0] * x + coef[1] * y + coef[2])
        keep = np.abs(r - np.median(r[keep])) < band
    return coef, keep


def tilt_of(coef):
    return np.degrees(np.arctan(np.hypot(coef[0], coef[1]))), np.degrees(np.arctan2(coef[1], coef[0]))


def fit_floor_ceiling(P):
    rng = np.random.default_rng(0)
    S = P[rng.choice(len(P), min(len(P), FIT_SAMPLE), replace=False)] if len(P) > FIT_SAMPLE else P
    x, y, z = S[:, 0], S[:, 1], S[:, 2]
    # floor: lowest surface per cell, robust plane, then refine on the floor points themselves
    fx, fy, fz = cell_percentile(x, y, z, 2)
    coef, keep = robust_plane(fx, fy, fz)
    near = np.abs(z - (coef[0] * x + coef[1] * y + coef[2])) < 0.06
    fcoef, *_ = np.linalg.lstsq(np.c_[x[near], y[near], np.ones(near.sum())], z[near], rcond=None)
    # ceiling: highest surface per cell, only to confirm the frame (not the floor) is tilted
    up = z < (fcoef[0] * x + fcoef[1] * y + fcoef[2]) + 3.5
    cx, cy, cz = cell_percentile(x[up], y[up], z[up], 98)
    ccoef, ckeep = robust_plane(cx, cy, cz)
    return fcoef, keep.sum(), len(fz), ccoef, ckeep.sum(), len(cz)


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    src = sys.argv[1]
    dst = sys.argv[2] if len(sys.argv) > 2 else os.path.splitext(src)[0] + '_level.pcd'
    if os.path.abspath(dst) == os.path.abspath(src):
        sys.exit('refusing to overwrite the input')

    header, arr = read_pcd(src)
    P = np.stack([arr['x'], arr['y'], arr['z']], 1).astype(np.float64)
    ok = np.isfinite(P).all(1)
    print('[level] %s: %d points' % (src, len(P)))

    fcoef, fin, fcells, ccoef, cin, ccells = fit_floor_ceiling(P[ok])
    ft, fdir = tilt_of(fcoef)
    ct, cdir = tilt_of(ccoef)
    print('[level] floor   plane: tilt %.3f deg toward %.0f deg, %d of %d cells fit' % (ft, fdir, fin, fcells))
    print('[level] ceiling plane: tilt %.3f deg toward %.0f deg, %d of %d cells fit' % (ct, cdir, cin, ccells))
    if abs(ct - ft) > 0.25 * ft + 0.1 or abs((cdir - fdir + 180) % 360 - 180) > 25:
        print('[level] WARNING: floor and ceiling do not tilt together -- the floor may really slope or '
              'the map may be warped; a rotation will not fix that')

    # smallest rotation taking the floor normal to +z (Rodrigues), about the origin
    n = np.array([-fcoef[0], -fcoef[1], 1.0])
    n /= np.linalg.norm(n)
    v = np.cross(n, [0.0, 0.0, 1.0])
    s, c = np.linalg.norm(v), n[2]
    V = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    R = np.eye(3) + V + V @ V * ((1 - c) / s ** 2) if s > 1e-12 else np.eye(3)
    print('[level] rotation %.3f deg about axis (%.3f, %.3f, %.3f)' % (np.degrees(np.arcsin(s)), *(v / max(s, 1e-12))))

    Q = P @ R.T
    d = Q - P
    print('[level] point moves: height up to %.3f m, horizontal up to %.4f m'
          % (np.nanmax(np.abs(d[:, 2])), np.nanmax(np.hypot(d[:, 0], d[:, 1]))))
    arr['x'], arr['y'], arr['z'] = Q[:, 0], Q[:, 1], Q[:, 2]
    names = arr.dtype.names
    if all(k in names for k in ('normal_x', 'normal_y', 'normal_z')):
        N = np.stack([arr['normal_x'], arr['normal_y'], arr['normal_z']], 1).astype(np.float64) @ R.T
        arr['normal_x'], arr['normal_y'], arr['normal_z'] = N[:, 0], N[:, 1], N[:, 2]

    # check: the floor of the result should be level
    f2 = fit_floor_ceiling(Q[ok])[0]
    print('[level] after: floor tilt %.3f deg, floor at %.3f m (plane height at the origin)'
          % (tilt_of(f2)[0], f2[2]))

    with open(dst, 'wb') as f:
        for line in header:
            f.write(line)
        f.write(arr.tobytes())
    print('[level] wrote %s (%.0f MB)' % (dst, os.path.getsize(dst) / 1e6))


if __name__ == '__main__':
    main()
