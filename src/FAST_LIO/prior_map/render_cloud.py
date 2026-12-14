#!/usr/bin/env python3
"""render_cloud: render a map PCD as point-cloud pictures, headless (open them in VS Code).

A small software renderer: z-buffered points, depth-aware pull-push hole filling (the gaps
between points close up smoothly, only as far as the surface's distance justifies, and far
points never show through a near wall), and eye-dome lighting -- the depth-edge shading
CloudCompare/Potree use -- so a bare point cloud reads as 3D on a flat image.

Views, written to prior_map/render/ (placed from the map's own extent):
  1_top.png         top-down, ceiling removed, colored by height; double resolution, zoom in
                    on it for wall-level detail
  2_bird_sw.png     bird's-eye from the south-west, ceiling removed
  3_bird_ne.png     bird's-eye from the north-east, ceiling removed
  0_overview.png    all views on one sheet
Extra views:  --view NAME:EX,EY,EZ:TX,TY,TZ[:FOV]   (eye, target, degrees; same look as the
bird's-eye views). Keep the eye above the walls: from inside, the hole filling around
nearby points smears.

usage: render_cloud.py [scans.pcd] [--out DIR] [--view ...]
"""
import argparse
import os
import time

import numpy as np
import matplotlib
matplotlib.use('Agg')
from matplotlib import cm
from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
VOXEL = 0.02          # render density (m)
SPACING = 0.03        # assumed surface point spacing (m), sizes the hole filling
SAME_SURFACE = 0.08   # depths within this fraction of the nearest one are the same surface
W, H = 1600, 1000
BG = np.array([0.07, 0.07, 0.09])
FONT = '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf'
PCD_TYPES = {('F', 4): '<f4', ('F', 8): '<f8', ('U', 1): 'u1', ('U', 2): '<u2', ('U', 4): '<u4',
             ('I', 1): 'i1', ('I', 2): '<i2', ('I', 4): '<i4'}


def read_pcd(path):
    """x, y, z (+ intensity when present) of an uncompressed binary or ascii PCD."""
    hdr = {}
    with open(path, 'rb') as f:
        while True:
            line = f.readline().decode('ascii', 'replace').strip()
            if not line or line.startswith('#'):
                continue
            k, *v = line.split()
            hdr[k.upper()] = v
            if k.upper() == 'DATA':
                break
        names, n = hdr['FIELDS'], int(hdr['POINTS'][0])
        counts = [int(c) for c in hdr.get('COUNT', ['1'] * len(names))]
        dt = np.dtype([(nm, PCD_TYPES[(t, int(s))], (c,)) if c > 1 else (nm, PCD_TYPES[(t, int(s))])
                       for nm, t, s, c in zip(names, hdr['TYPE'], hdr['SIZE'], counts)])
        if hdr['DATA'][0] == 'binary':
            a = np.frombuffer(f.read(n * dt.itemsize), dtype=dt, count=n)
        elif hdr['DATA'][0] == 'ascii':
            a = np.loadtxt(f, dtype=dt)
        else:   # binary_compressed: let open3d decode it (no intensity)
            import open3d as o3d
            return np.asarray(o3d.io.read_point_cloud(path).points, np.float32), None
    xyz = np.stack([a['x'], a['y'], a['z']], 1).astype(np.float32)
    inten = a['intensity'].astype(np.float32) if 'intensity' in names else None
    ok = np.isfinite(xyz).all(1)
    return xyz[ok], (inten[ok] if inten is not None else None)


def voxel_keep_one(P, I, voxel):
    k = np.floor((P - P.min(0)) / voxel).astype(np.int64)
    key = k[:, 0] + (k[:, 1] << 21) + (k[:, 2] << 42)
    _, idx = np.unique(key, return_index=True)
    return P[idx], (I[idx] if I is not None else None)


def floor_ceiling(z):
    h, e = np.histogram(z, bins=np.arange(z.min(), z.max() + 0.02, 0.02))
    c = e[:-1] + 0.01
    low = c < z.min() + 1.0
    floor = c[low][np.argmax(h[low])]
    up = c > floor + 1.8
    ceil = c[up][np.argmax(h[up])] if up.any() and h[up].max() > 0.2 * h[low].max() else None
    return floor, ceil


def project(P, cam, w, h):
    if cam['type'] == 'ortho':
        x0, y1, s, top = cam['x0'], cam['y1'], cam['scale'], cam['top']
        u = (P[:, 0] - x0) / s
        v = (y1 - P[:, 1]) / s
        return u, v, top - P[:, 2] + 1.0, None
    e, t = np.asarray(cam['eye'], float), np.asarray(cam['target'], float)
    fwd = (t - e) / np.linalg.norm(t - e)
    right = np.cross(fwd, [0, 0, 1.0]); right /= np.linalg.norm(right)
    up = np.cross(right, fwd)
    d = P - e
    xc, yc, zc = d @ right, d @ up, d @ fwd
    f = 0.5 * w / np.tan(np.radians(cam['fov']) / 2)
    with np.errstate(divide='ignore', invalid='ignore'):
        u = w / 2 + f * xc / zc
        v = h / 2 - f * yc / zc
    return u, v, np.where(zc > 0.1, zc, np.inf), f


def zbuffer(u, v, d, w, h):
    ui, vi = np.floor(u).astype(np.int64), np.floor(v).astype(np.int64)
    ok = (ui >= 0) & (ui < w) & (vi >= 0) & (vi < h) & np.isfinite(d)
    pix, dd, idx = vi[ok] * w + ui[ok], d[ok], np.nonzero(ok)[0]
    order = np.lexsort((dd, pix))
    ps = pix[order]
    first = np.ones(len(ps), bool)
    first[1:] = ps[1:] != ps[:-1]
    sel = order[first]
    Z = np.full(w * h, np.inf)
    Z[pix[sel]] = dd[sel]
    Ix = np.full(w * h, -1, np.int64)
    Ix[pix[sel]] = idx[sel]
    return Z.reshape(h, w), Ix.reshape(h, w)


def upsample(zc, cc, shape):
    """Depth-aware bilinear 2x upsampling: of the four coarse pixels around a fine one only
    those on the nearest surface contribute. Depth inf = no value."""
    h, w = shape
    zp = np.pad(zc, 1, constant_values=np.inf)
    cp = np.pad(cc, ((1, 1), (1, 1), (0, 0)))
    y, x = np.arange(h), np.arange(w)
    r0, c0 = y // 2 + y % 2, x // 2 + x % 2          # padded index of the upper / left tap
    wy = np.where(y % 2 == 0, 0.25, 0.75)[:, None]
    wx = np.where(x % 2 == 0, 0.25, 0.75)[None, :]
    taps = [(zp[np.ix_(r, c)], cp[np.ix_(r, c)], a * b)
            for r, a in ((r0, wy), (r0 + 1, 1 - wy)) for c, b in ((c0, wx), (c0 + 1, 1 - wx))]
    zmin = np.minimum.reduce([t[0] for t in taps])
    num_z, num_c, den = np.zeros(shape), np.zeros(shape + (3,)), np.zeros(shape)
    for tz, tc, tw in taps:
        m = np.isfinite(tz) & (tz <= zmin * (1 + SAME_SURFACE))
        a = np.where(m, tw, 0.0)
        num_z += a * np.where(m, tz, 0.0)
        num_c += a[..., None] * tc
        den += a
    with np.errstate(invalid='ignore', divide='ignore'):
        return np.where(den > 0, num_z / den, np.inf), num_c / np.maximum(den, 1e-12)[..., None]


def pull_push(Z, C, gap_px, levels=7, occlude=True):
    """Fill the gaps between points from coarser levels of a depth-aware image pyramid.

    Pull: a coarse pixel averages the children on its nearest surface. Push: a fine pixel
    that is empty -- or, with occlude, shows something well behind the surface around it --
    takes the upsampled coarse value, so fills are smooth instead of blocky. A coarse value
    only fills where its surface is near enough for its points to really be that far apart
    on screen (gap_px), which keeps silhouettes and real openings sharp. Without the
    occlusion part, far points leak through a near wall's gaps and, in perspective, pile up
    along the horizon as a dark band."""
    pyr = [(Z, C, np.isfinite(Z))]
    for _ in range(levels):
        z, c, _ = pyr[-1]
        h, w = z.shape
        h2, w2 = (h + 1) // 2, (w + 1) // 2
        zp = np.full((2 * h2, 2 * w2), np.inf); zp[:h, :w] = z
        cp = np.zeros((2 * h2, 2 * w2, 3)); cp[:h, :w] = c
        bz = zp.reshape(h2, 2, w2, 2).transpose(0, 2, 1, 3).reshape(h2, w2, 4)
        bc = cp.reshape(h2, 2, w2, 2, 3).transpose(0, 2, 1, 3, 4).reshape(h2, w2, 4, 3)
        near = np.isfinite(bz) & (bz <= bz.min(2, keepdims=True) * (1 + SAME_SURFACE))
        n = near.sum(2)
        with np.errstate(invalid='ignore', divide='ignore'):
            zc = np.where(n > 0, np.where(near, bz, 0.0).sum(2) / n, np.inf)
        cc = np.where(near[..., None], bc, 0.0).sum(2) / np.maximum(n, 1)[..., None]
        pyr.append((zc, cc, n > 0))
    for k in range(levels - 1, -1, -1):
        z, c, w = pyr[k]
        zc, cc, _ = pyr[k + 1]
        valid = np.isfinite(zc) & (2.0 * gap_px(zc) >= 2 ** k)
        uz, uc = upsample(np.where(valid, zc, np.inf), cc, z.shape)
        take = np.isfinite(uz) & (~w | (occlude & (z > uz * (1 + SAME_SURFACE))))
        pyr[k] = (np.where(take, uz, z), np.where(take[..., None], uc, c), w | take)
    return pyr[0]


def edl(Z, strength, eps=0.02):
    """Darken pixels that have nearer neighbors. Depth steps under eps (log2 units, ~1.4%)
    are ignored: those are the same surface, and shading them turns hole-filled
    surfaces into speckle."""
    H, W = Z.shape
    logz = np.where(np.isfinite(Z), np.log2(np.maximum(Z, 1e-6)), np.nan)
    acc = np.zeros_like(logz)
    for r in (1, 2):
        for dy, dx in ((r, 0), (-r, 0), (0, r), (0, -r), (r, r), (-r, -r), (r, -r), (-r, r)):
            nb = np.full_like(logz, np.nan)
            ys = slice(max(dy, 0), H + min(dy, 0)); yd = slice(max(-dy, 0), H + min(-dy, 0))
            xs = slice(max(dx, 0), W + min(dx, 0)); xd = slice(max(-dx, 0), W + min(-dx, 0))
            nb[yd, xd] = logz[ys, xs]
            acc += np.nan_to_num(np.maximum(0.0, logz - nb - eps)) / r
    return np.exp(-strength * acc)


def render(P, C, cam, edl_strength, size=(W, H)):
    w, h = size
    u, v, d, f = project(P, cam, w, h)
    Z, Ix = zbuffer(u, v, d, w, h)
    if f is None:
        gap = lambda z: np.full_like(z, SPACING / cam['scale'])
    else:
        gap = lambda z: f * SPACING / np.maximum(z, 1e-3)
    C0 = np.zeros((h, w, 3))
    C0[Ix >= 0] = C[Ix[Ix >= 0]]
    # top-down there is nothing to see through: only close the 1-px gaps
    Z, Cf, has = pull_push(Z, C0, gap, occlude=f is not None)
    img = np.tile(BG, (h, w, 1))
    img[has] = Cf[has] * edl(Z, edl_strength)[has, None]
    return Image.fromarray((np.clip(img, 0, 1) * 255).astype(np.uint8))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('pcd', nargs='?', default=os.path.join(HERE, 'scans.pcd'))
    ap.add_argument('--out', default=os.path.join(HERE, 'render'))
    ap.add_argument('--view', action='append', default=[], help='NAME:EX,EY,EZ:TX,TY,TZ[:FOV]')
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)
    t0 = time.time()
    try:
        font = ImageFont.truetype(FONT, 18)
    except OSError:
        font = ImageFont.load_default()

    P_raw, _ = read_pcd(args.pcd)
    n_raw = len(P_raw)
    P, _ = voxel_keep_one(P_raw, None, VOXEL)
    del P_raw
    floor, ceil = floor_ceiling(P[:, 2])
    zc_hi = ceil - 0.25 if ceil is not None else P[:, 2].max()
    # Start the color scale below the floor so the floor lands on a clear blue instead of
    # turbo's near-black end, which vanishes on the dark background.
    hmin, hmax = floor - 0.6, (ceil if ceil is not None else P[:, 2].max()) + 0.1
    C_height = cm.turbo(np.clip((P[:, 2] - hmin) / (hmax - hmin), 0, 1))[:, :3]
    nocl = P[:, 2] < zc_hi
    print('[render] %d points -> %d at %.0f cm; floor %.2f m, ceiling %s'
          % (n_raw, len(P), VOXEL * 100, floor, '%.2f m' % ceil if ceil is not None else 'none'))

    lo, hi = P.min(0), P.max(0)
    ctr = (lo + hi) / 2
    dx, dy = hi[0] - lo[0], hi[1] - lo[1]
    views = []
    # top-down: fit the map into a double-size frame
    s = max(dx / (2 * W - 80), dy / (2 * H - 80))
    views.append(('1_top', 'top-down, ceiling removed (height colors)', P[nocl], C_height[nocl],
                  dict(type='ortho', x0=ctr[0] - W * s, y1=ctr[1] + H * s, scale=s, top=hi[2]), 25.0))
    span = max(dx, dy)
    tgt = [ctr[0], ctr[1], floor]
    views.append(('2_bird_sw', "bird's-eye from the south-west, ceiling removed", P[nocl], C_height[nocl],
                  dict(type='persp', eye=[ctr[0] - 0.45 * span, ctr[1] - 0.75 * span, floor + 0.55 * span],
                       target=tgt, fov=50), 6.0))
    views.append(('3_bird_ne', "bird's-eye from the north-east, ceiling removed", P[nocl], C_height[nocl],
                  dict(type='persp', eye=[ctr[0] + 0.45 * span, ctr[1] + 0.75 * span, floor + 0.55 * span],
                       target=tgt, fov=50), 6.0))
    for spec in args.view:
        parts = spec.split(':')
        e, t = [float(x) for x in parts[1].split(',')], [float(x) for x in parts[2].split(',')]
        fov = float(parts[3]) if len(parts) > 3 else 60.0
        views.append((parts[0], parts[0].replace('_', ' '), P[nocl], C_height[nocl],
                      dict(type='persp', eye=e, target=t, fov=fov), 6.0))

    thumbs = []
    for name, title, PP, CC, cam, k in views:
        t1 = time.time()
        img = render(PP, CC, cam, k, (2 * W, 2 * H) if name == '1_top' else (W, H))
        img.save(os.path.join(args.out, name + '.png'))
        thumbs.append((title, img))
        print('[render] %-14s %3.0f s  %s' % (name, time.time() - t1, title))

    # contact sheet: the top view across the full width, the rest two per row below it
    tw, th = W // 2, H // 2
    rows = len(thumbs) // 2                  # = ceil((len - 1) / 2)
    sheet = Image.new('RGB', (W, H + 28 + rows * (th + 28)), (18, 18, 23))
    dr = ImageDraw.Draw(sheet)
    for k, (title, img) in enumerate(thumbs):
        if k == 0:
            x, y, size = 0, 0, (W, H)
        else:
            x, y, size = ((k - 1) % 2) * tw, H + 28 + ((k - 1) // 2) * (th + 28), (tw, th)
        sheet.paste(img.resize(size, Image.LANCZOS), (x, y + 28))
        dr.text((x + 8, y + 4), title, fill=(230, 230, 230), font=font)
    sheet.save(os.path.join(args.out, '0_overview.png'))
    print('[render] PNGs in %s  (%.0f s total)' % (args.out, time.time() - t0))


if __name__ == '__main__':
    main()
