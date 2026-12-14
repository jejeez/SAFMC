#!/usr/bin/env python3
"""map_quality: how good is a FAST-LIO map PCD, and where is it not.

Headless: writes PNGs to prior_map/quality/ (open them in VS Code) and prints a summary.

  walls crisp?  Local surface thickness: on planar patches, the spread of points across
                the surface. Sensor noise alone gives ~1-2 cm; a wall scanned twice with
                drift in between comes out thick or doubled ("ghosting").
  floor flat?   Floor height per cell plus a fitted plane: tilt = the map is not gravity-
                aligned (the relocalizer's height band then slices it unevenly); a slope or
                bowl left after removing the tilt = height drift during mapping.
  coverage      Top-down density, a thin wall slice (what the BBS relocalizer matches
                against), side elevations.

usage: map_quality.py [scans.pcd] [--out DIR]
"""
import argparse
import os
import time

import numpy as np
import open3d as o3d
import matplotlib
matplotlib.use('Agg')  # headless
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))
VOXEL = 0.04              # analysis resolution, m
RADIUS = 0.15             # neighbourhood of the local surface fit, m
CELL = 0.25               # heat-map cell, m
GOOD, BAD = 0.02, 0.035   # surface thickness: below GOOD is crisp, above BAD is blurred/doubled


def grid_median(x, y, v, x0, y0, nx, ny, cell, min_n=3):
    """Median of v per (x, y) cell; NaN where fewer than min_n samples."""
    ix = np.floor((x - x0) / cell).astype(np.int64)
    iy = np.floor((y - y0) / cell).astype(np.int64)
    ok = (ix >= 0) & (ix < nx) & (iy >= 0) & (iy < ny)
    key, val = iy[ok] * nx + ix[ok], v[ok]
    order = np.lexsort((val, key))
    key, val = key[order], val[order]
    uniq, start, cnt = np.unique(key, return_index=True, return_counts=True)
    out = np.full(nx * ny, np.nan)
    keep = cnt >= min_n
    out[uniq[keep]] = val[(start + cnt // 2)[keep]]
    return out.reshape(ny, nx)


def density(a, b, a0, a1, b0, b1, cell):
    na, nb = max(1, int((a1 - a0) / cell)), max(1, int((b1 - b0) / cell))
    H, _, _ = np.histogram2d(b, a, bins=[nb, na], range=[[b0, b1], [a0, a1]])
    return np.ma.masked_equal(np.log1p(H), 0)


def dark_axes(ax, title):
    ax.set_facecolor('black')
    ax.set_title(title, color='white', fontsize=11)
    ax.tick_params(colors='white')
    for s in ax.spines.values():
        s.set_color('gray')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('pcd', nargs='?', default=os.path.join(HERE, 'scans.pcd'))
    ap.add_argument('--out', default=os.path.join(HERE, 'quality'))
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)
    t_start = time.time()

    cloud = o3d.io.read_point_cloud(args.pcd)
    raw = np.asarray(cloud.points)
    n_raw = len(raw)
    ds = cloud.voxel_down_sample(VOXEL)
    ds.estimate_covariances(o3d.geometry.KDTreeSearchParamHybrid(radius=RADIUS, max_nn=30))
    P = np.asarray(ds.points)
    lam, vec = np.linalg.eigh(np.asarray(ds.covariances))   # ascending eigenvalues
    lam = np.clip(lam, 0.0, None)
    thick = np.sqrt(lam[:, 0])                              # spread across the surface
    planarity = (lam[:, 1] - lam[:, 0]) / np.maximum(lam[:, 2], 1e-12)
    nz = np.abs(vec[:, 2, 0])                               # |normal . z|
    planar = (planarity > 0.5) & (np.sqrt(lam[:, 1]) > 0.02)
    print('[quality] %d raw points -> %d at %.0f cm voxels, surfaces fitted in %.0f s'
          % (n_raw, len(P), VOXEL * 100, time.time() - t_start))

    lo, hi = P.min(axis=0), P.max(axis=0)
    x0, y0, x1, y1 = lo[0] - 0.5, lo[1] - 0.5, hi[0] + 0.5, hi[1] + 0.5

    # Floor / ceiling: dominant horizontal planes. The map origin is the first FCU pose
    # on the ground, so the floor sits just below z = 0.
    horiz = planar & (nz > 0.95)
    bins = np.arange(lo[2], hi[2] + 0.02, 0.02)
    h, _ = np.histogram(P[horiz, 2], bins=bins)
    centers = bins[:-1] + 0.01
    low = (centers > -1.5) & (centers < 0.5)
    floor_z = centers[low][np.argmax(h[low])] if low.any() and h[low].max() > 0 else np.nan
    up = centers > floor_z + 1.8
    ceil_z = centers[up][np.argmax(h[up])] if up.any() and h[up].max() > 200 else np.nan

    # Floor height map and its best-fit plane.
    fl = horiz & (np.abs(P[:, 2] - floor_z) < 0.25)
    nx, ny = int(np.ceil((x1 - x0) / CELL)), int(np.ceil((y1 - y0) / CELL))
    Fz = grid_median(P[fl, 0], P[fl, 1], P[fl, 2], x0, y0, nx, ny, CELL)
    Fth = grid_median(P[fl, 0], P[fl, 1], thick[fl], x0, y0, nx, ny, CELL)
    gy, gx = np.mgrid[0:ny, 0:nx]
    cx, cy = x0 + (gx + 0.5) * CELL, y0 + (gy + 0.5) * CELL
    m = np.isfinite(Fz)
    A = np.c_[cx[m], cy[m], np.ones(m.sum())]
    coef, *_ = np.linalg.lstsq(A, Fz[m], rcond=None)
    tilt_deg = np.degrees(np.arctan(np.hypot(coef[0], coef[1])))
    # The ceiling tells a tilted MAP FRAME (floor and ceiling tilt together; buildings are
    # level) from a floor that really slopes (ceiling stays level).
    ceil_tilt, ceil_angle = np.nan, np.nan
    if np.isfinite(ceil_z):
        ce = horiz & (np.abs(P[:, 2] - ceil_z) < 0.25)
        Cz = grid_median(P[ce, 0], P[ce, 1], P[ce, 2], x0, y0, nx, ny, CELL)
        mc = np.isfinite(Cz)
        if mc.sum() > 20:
            cc, *_ = np.linalg.lstsq(np.c_[cx[mc], cy[mc], np.ones(mc.sum())], Cz[mc], rcond=None)
            ceil_tilt = np.degrees(np.arctan(np.hypot(cc[0], cc[1])))
            ceil_angle = np.degrees(np.arccos(np.clip(np.dot(coef[:2], cc[:2]) /
                                                      max(1e-12, np.hypot(*coef[:2]) * np.hypot(*cc[:2])), -1, 1)))
    resid = np.full_like(Fz, np.nan)
    resid[m] = Fz[m] - A @ coef
    r_lo, r_hi = np.nanpercentile(resid, [5, 95])

    # Wall thickness map from vertical surfaces in a band clear of floor and ceiling.
    z_wall_lo = floor_z + 0.3
    z_wall_hi = (ceil_z - 0.3) if np.isfinite(ceil_z) else floor_z + 2.0
    wl = planar & (nz < 0.3) & (P[:, 2] > z_wall_lo) & (P[:, 2] < z_wall_hi)
    Wth = grid_median(P[wl, 0], P[wl, 1], thick[wl], x0, y0, nx, ny, CELL, min_n=8)

    ext = [x0, x1, y0, y1]
    # ---- 1: overview ----
    fig, axs = plt.subplots(1, 2, figsize=(18, 8.5), facecolor='black')
    dark_axes(axs[0], 'all points, top-down (log density)')
    axs[0].imshow(density(raw[:, 0], raw[:, 1], x0, x1, y0, y1, 0.05), origin='lower', extent=ext, cmap='magma')
    sl = (raw[:, 2] > floor_z + 0.5) & (raw[:, 2] < floor_z + 1.5)
    dark_axes(axs[1], 'wall slice %.1f-%.1f m above floor (what relocalization matches)' % (0.5, 1.5))
    # Occupancy, not density: per-cell counts in a thin slice are small, and a density
    # colormap renders them near-black on the black background.
    occ = density(raw[sl, 0], raw[sl, 1], x0, x1, y0, y1, 0.05)
    axs[1].imshow(np.ma.masked_where(np.ma.getmaskarray(occ), np.ones(occ.shape)), origin='lower',
                  extent=ext, cmap='gray', vmin=0, vmax=1, interpolation='nearest')
    for ax in axs:
        ax.plot(0, 0, '*', color='yellow', ms=14, mec='red')
        ax.set_aspect('equal')
    fig.tight_layout()
    fig.savefig(os.path.join(args.out, '1_overview.png'), dpi=90, facecolor='black')
    plt.close(fig)

    # ---- 2: side elevations ----
    fig, axs = plt.subplots(2, 1, figsize=(18, 8), facecolor='black')
    for ax, (a, name, a0, a1) in zip(axs, [(0, 'x', x0, x1), (1, 'y', y0, y1)]):
        dark_axes(ax, 'side view along %s (floor %.2f m, ceiling %s)' % (
            'y' if a == 0 else 'x', floor_z, '%.2f m' % ceil_z if np.isfinite(ceil_z) else 'n/a'))
        ax.imshow(density(raw[:, a], raw[:, 2], a0, a1, lo[2] - 0.2, hi[2] + 0.2, 0.03), origin='lower',
                  extent=[a0, a1, lo[2] - 0.2, hi[2] + 0.2], cmap='magma', aspect='equal')
        ax.set_xlabel('%s [m]' % name, color='white')
        ax.set_ylabel('z [m]', color='white')
    fig.tight_layout()
    fig.savefig(os.path.join(args.out, '2_side.png'), dpi=90, facecolor='black')
    plt.close(fig)

    # ---- 3: floor ----
    fig, axs = plt.subplots(1, 2, figsize=(18, 8))
    v = np.nanmax(np.abs(Fz - floor_z)) if np.isfinite(Fz).any() else 0.1
    im = axs[0].imshow(Fz, origin='lower', extent=ext, cmap='coolwarm', vmin=floor_z - v, vmax=floor_z + v)
    axs[0].set_title('floor height [m]  (fitted tilt %.2f deg)' % tilt_deg)
    plt.colorbar(im, ax=axs[0], fraction=0.035)
    rv = max(0.03, np.nanpercentile(np.abs(resid), 98)) if np.isfinite(resid).any() else 0.05
    im = axs[1].imshow(resid, origin='lower', extent=ext, cmap='coolwarm', vmin=-rv, vmax=rv)
    axs[1].set_title('floor height after removing the tilt [m]  (5-95%%: %.3f..%.3f)' % (r_lo, r_hi))
    plt.colorbar(im, ax=axs[1], fraction=0.035)
    for ax in axs:
        ax.set_aspect('equal')
        ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(args.out, '3_floor.png'), dpi=90)
    plt.close(fig)

    # ---- 4: surface thickness ----
    fig = plt.figure(figsize=(18, 11))
    gs = fig.add_gridspec(2, 2, height_ratios=[3, 1.2])
    for k, (M, vals, name) in enumerate([(Wth, thick[wl], 'walls'), (Fth, thick[fl], 'floor')]):
        ax = fig.add_subplot(gs[0, k])
        im = ax.imshow(M * 100, origin='lower', extent=ext, cmap='RdYlGn_r', vmin=0, vmax=BAD * 100 * 1.5)
        ax.set_title('%s thickness [cm] per %.2f m cell (green crisp, red blurred/doubled)' % (name, CELL))
        ax.set_aspect('equal')
        ax.grid(alpha=0.3)
        plt.colorbar(im, ax=ax, fraction=0.035)
        hx = fig.add_subplot(gs[1, k])
        hx.hist(vals * 100, bins=np.linspace(0, 8, 81), color='gray')
        for th, c in ((GOOD, 'green'), (BAD, 'red')):
            hx.axvline(th * 100, color=c, ls='--')
        hx.set_xlabel('%s point thickness [cm]' % name)
    fig.tight_layout()
    fig.savefig(os.path.join(args.out, '4_thickness.png'), dpi=80)
    plt.close(fig)

    # ---- 5: zoom on the thickest wall area, full-resolution points ----
    cnt = np.where(np.isfinite(Wth), Wth, -1)
    wy, wx = np.unravel_index(np.argmax(cnt), cnt.shape)
    wcx, wcy = x0 + (wx + 0.5) * CELL, y0 + (wy + 0.5) * CELL
    box = ((raw[:, 0] > wcx - 2) & (raw[:, 0] < wcx + 2) & (raw[:, 1] > wcy - 2) & (raw[:, 1] < wcy + 2)
           & (raw[:, 2] > z_wall_lo) & (raw[:, 2] < z_wall_hi))
    fig, ax = plt.subplots(figsize=(9, 9))
    ax.scatter(raw[box, 0], raw[box, 1], s=0.2, c='k', linewidths=0)
    ax.plot(wcx, wcy, 's', mfc='none', mec='red', ms=16)
    ax.set_title('thickest wall area (%.1f, %.1f), median %.1f cm: full-resolution points\n'
                 'one crisp line = fine; parallel lines = the same wall seen twice (drift)'
                 % (wcx, wcy, Wth[wy, wx] * 100))
    ax.set_aspect('equal')
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(args.out, '5_thickest_zoom.png'), dpi=90)
    plt.close(fig)

    # ---- summary ----
    wv, fv = thick[wl], thick[fl]
    wall_cells = np.isfinite(Wth)
    print('[quality] extent x %.1f..%.1f  y %.1f..%.1f  z %.1f..%.1f m' % (lo[0], hi[0], lo[1], hi[1], lo[2], hi[2]))
    print('[quality] floor z %.2f m, ceiling %s, floor tilt %.2f deg, floor height spread after tilt (5-95%%) %.1f cm'
          % (floor_z, '%.2f m' % ceil_z if np.isfinite(ceil_z) else 'n/a', tilt_deg, (r_hi - r_lo) * 100))
    if np.isfinite(ceil_tilt):
        frame = (abs(ceil_tilt - tilt_deg) < 0.25 * max(tilt_deg, 0.1) + 0.1) and ceil_angle < 20
        print('[quality] ceiling tilt %.2f deg, %.0f deg from the floor tilt direction -> %s'
              % (ceil_tilt, ceil_angle, 'floor and ceiling tilt together: the MAP FRAME is not gravity-aligned'
                 if frame and tilt_deg > 0.3 else ('map level' if tilt_deg <= 0.3
                                                  else 'not parallel: the floor itself slopes or the map is warped')))
    print('[quality] wall thickness median %.1f cm, 90%% %.1f cm; wall cells over %.1f cm: %.1f%%'
          % (np.median(wv) * 100, np.percentile(wv, 90) * 100, BAD * 100,
             100.0 * np.mean(Wth[wall_cells] > BAD) if wall_cells.any() else 0.0))
    print('[quality] floor thickness median %.1f cm, 90%% %.1f cm'
          % (np.median(fv) * 100, np.percentile(fv, 90) * 100))
    print('[quality] thickest wall cell at (%.1f, %.1f): %.1f cm   -> 5_thickest_zoom.png' % (wcx, wcy, Wth[wy, wx] * 100))
    print('[quality] PNGs in %s  (%.0f s total)' % (args.out, time.time() - t_start))


if __name__ == '__main__':
    main()
