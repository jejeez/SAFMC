#!/usr/bin/env python3
"""Render a prior-map PCD into inspection PNGs (headless-friendly).

Usage:  python3 render_views.py [scans.pcd] [z_min] [z_max]
Output: ./view/1_topdown_full.png      top-down, colored by height
        ./view/2_topdown_zband.png     z-band slice only = what the BBS grid sees
        ./view/3_topdown_floor_ceiling.png  content EXCLUDED by the z-band
        ./view/4_side_xz.png           side elevation with the z-band marked
"""
import sys, os
import open3d as o3d
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

pcd_path = sys.argv[1] if len(sys.argv) > 1 else 'scans.pcd'
z_min = float(sys.argv[2]) if len(sys.argv) > 2 else 0.3
z_max = float(sys.argv[3]) if len(sys.argv) > 3 else 2.5

pts = np.asarray(o3d.io.read_point_cloud(pcd_path).points)
print('total points:', len(pts))
idx = np.random.default_rng(0).choice(len(pts), size=min(1500000, len(pts)), replace=False)
P = pts[idx]
os.makedirs('view', exist_ok=True)


def topdown(Q, fname, title, c=None, clabel=''):
    fig, ax = plt.subplots(figsize=(14, 11), facecolor='black')
    ax.set_facecolor('black')
    sc = ax.scatter(Q[:, 0], Q[:, 1], s=0.05, c=c, cmap='turbo', linewidths=0, rasterized=True)
    ax.plot(0, 0, marker='*', color='white', markersize=18, mec='red', mew=1.5)
    ax.annotate('origin (0,0) = mapping start', (0, 0), color='white', fontsize=11,
                xytext=(1.5, 1.5), textcoords='offset fontsize')
    ax.set_aspect('equal')
    ax.grid(alpha=0.2, color='gray')
    ax.set_xlabel('x (m)', color='white')
    ax.set_ylabel('y (m)', color='white')
    ax.tick_params(colors='white')
    ax.set_title(title, color='white', fontsize=13)
    if c is not None:
        cb = fig.colorbar(sc, ax=ax, shrink=0.7)
        cb.set_label(clabel, color='white')
        cb.ax.tick_params(colors='white')
    fig.savefig(fname, dpi=140, facecolor='black', bbox_inches='tight')
    plt.close(fig)
    print('saved', fname)


topdown(P, 'view/1_topdown_full.png',
        '%s full map - top-down, colored by height z' % pcd_path, c=P[:, 2], clabel='z (m)')
B = P[(P[:, 2] >= z_min) & (P[:, 2] <= z_max)]
topdown(B, 'view/2_topdown_zband.png',
        'z-band [%.1f, %.1f] only - the wall outline the BBS grid is built from' % (z_min, z_max),
        c=B[:, 2], clabel='z (m)')
F = P[(P[:, 2] < z_min) | (P[:, 2] > z_max)]
topdown(F, 'view/3_topdown_floor_ceiling.png',
        'EXCLUDED by z-band: floor (<%.1f) + ceiling (>%.1f)' % (z_min, z_max),
        c=F[:, 2], clabel='z (m)')

fig, ax = plt.subplots(figsize=(16, 5), facecolor='black')
ax.set_facecolor('black')
ax.scatter(P[:, 0], P[:, 2], s=0.05, c=P[:, 2], cmap='turbo', linewidths=0, rasterized=True)
ax.axhline(z_min, color='cyan', lw=1, ls='--')
ax.axhline(z_max, color='cyan', lw=1, ls='--')
ax.text(P[:, 0].min(), z_min + 0.05, 'bbs_z_min=%.1f' % z_min, color='cyan')
ax.text(P[:, 0].min(), z_max + 0.05, 'bbs_z_max=%.1f' % z_max, color='cyan')
ax.set_aspect('equal')
ax.grid(alpha=0.2, color='gray')
ax.set_xlabel('x (m)', color='white')
ax.set_ylabel('z (m)', color='white')
ax.tick_params(colors='white')
ax.set_title('side elevation (x-z): floor / walls / ceiling, z-band marked', color='white', fontsize=13)
fig.savefig('view/4_side_xz.png', dpi=140, facecolor='black', bbox_inches='tight')
plt.close(fig)
print('saved view/4_side_xz.png')
