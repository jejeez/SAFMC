#!/usr/bin/env python3
"""Bench vibration analysis for the pi2 lidar mount. numpy only, so it runs on pi2 or on the PC.
  bench_an.py tap rec1.npz [rec2.npz ...]   tap test: natural frequency and damping of the mount, per axis
  bench_an.py run rec1.npz [rec2.npz ...]   motor test: lidar vibration per marker segment (1 s blocks if no markers)
Input: npz from bench_rec.py (L = rx, stamp, ax ay az [g], gx gy gz [rad/s]; M = mavros imu; K/N = markers).

Tap test method: each tap is found as a jump in the >3 Hz lidar accel. For every axis the ring-down after the tap gives
  f    the peak of its spectrum (lidar IMU samples at 200 Hz, so f above ~80 Hz cannot be measured: shown as ">80"),
  zeta damping ratio, from a least-squares fit of a decaying sine to the ring-down (shown as "-" when the fit
       explains less than 60 % of the signal, e.g. on the axes that were not tapped).
Targets from analysis/pi2_lidar_mount/redesign_prompt.md: translational mode 20-28 Hz, away from +-15 % of
15.75 / 31.5 / 47.3 Hz (the lidar's own internal line and its harmonics), zeta 0.05-0.15."""
import sys
import numpy as np

FS = 200.0
CLIP_T = np.zeros(0)
KEEP_OUT = [15.75, 31.5, 47.25]


def load(fn):
    d = np.load(fn, allow_pickle=False)
    L = d["L"]
    if L.ndim != 2 or len(L) < 200:
        sys.exit(f"{fn}: less than 1 s of lidar IMU data, nothing to analyse")
    st = L[:, 1]
    dt = np.diff(st)
    use_stamp = len(st) > 10 and np.all(dt > 0) and abs(np.median(dt) - 1 / FS) < 0.3 / FS and (st[-1] - st[0]) < 2 * (L[-1, 0] - L[0, 0]) + 1
    t = (st if use_stamp else L[:, 0]) - (st[0] if use_stamp else L[0, 0])   # relative: arange at 1.8e9 s loses precision
    T = np.arange(0, t[-1], 1 / FS)
    X = np.column_stack([np.interp(T, t, L[:, c]) for c in range(2, 8)])   # ax ay az [g], gx gy gz [rad/s]
    X[:, 3:] = np.degrees(X[:, 3:])
    rx = np.interp(T, t, L[:, 0])                                          # rx time on the same grid (for markers)
    global CLIP_T
    CLIP_T = t[(np.abs(L[:, 2:5]) >= 3.95).any(axis=1)]                     # raw samples at the +-4 g limit
    M = d["M"] if "M" in d.files and d["M"].ndim == 2 and len(d["M"]) > 10 else None
    K = d["K"] if "K" in d.files else np.zeros(0)
    N = d["N"] if "N" in d.files else np.zeros(0, dtype=str)
    return T, X, rx, M, K, N, use_stamp


def fband(x, lo, hi, fs=FS):
    """zero-phase brick-wall band-pass via FFT (whole record)."""
    f = np.fft.rfftfreq(len(x), 1 / fs)
    Xf = np.fft.rfft(x - x.mean(), axis=0)
    Xf[(f < lo) | (f > hi)] = 0
    return np.fft.irfft(Xf, len(x), axis=0)


def peak_freq(seg, fmin=4.0, fmax=95.0, pad=4096):
    S = np.abs(np.fft.rfft(seg - seg.mean(), pad))
    f = np.fft.rfftfreq(pad, 1 / FS)
    m = (f >= fmin) & (f <= fmax)
    i = np.flatnonzero(m)[np.argmax(S[m])]
    if 0 < i < len(S) - 1:                                   # parabolic refinement
        a, b, c = S[i - 1], S[i], S[i + 1]
        p = 0.5 * (a - c) / (a - 2 * b + c) if (a - 2 * b + c) != 0 else 0
        return f[i] + p * (f[1] - f[0]), S[i]
    return f[i], S[i]


def fit_mode(seg, fp):
    """Least-squares fit of a decaying sine, x = exp(-zeta*wn*t) (a cos wd t + b sin wd t) + c, over a grid of
    damped frequency f (around the spectral peak fp) and zeta. Returns f, zeta, R^2 of the best fit."""
    n = len(seg)
    t = np.arange(n) / FS
    def grid(fv, zv):
        F, Z = np.meshgrid(fv, zv, indexing="ij")
        F, Z = F.ravel(), Z.ravel()
        wd = 2 * np.pi * F
        sig = Z * wd / np.sqrt(1 - Z * Z)
        e = np.exp(-sig[:, None] * t[None, :])
        A = np.stack([e * np.cos(wd[:, None] * t), e * np.sin(wd[:, None] * t), np.ones((len(F), n))], axis=2)
        AtA = np.einsum("kni,knj->kij", A, A) + 1e-12 * np.eye(3)
        Aty = np.einsum("kni,n->ki", A, seg)
        c = np.linalg.solve(AtA, Aty[..., None])[..., 0]
        r = ((seg[None, :] - np.einsum("kni,ki->kn", A, c)) ** 2).sum(axis=1)
        i = int(np.argmin(r))
        return F[i], Z[i], r[i]
    f1, z1, _ = grid(np.arange(max(3.0, 0.75 * fp), min(99.0, 1.25 * fp), 0.25), np.geomspace(0.01, 0.6, 40))
    f2, z2, r2 = grid(np.arange(f1 - 0.3, f1 + 0.31, 0.05), z1 * np.geomspace(0.85, 1.18, 15))
    tot = ((seg - seg.mean()) ** 2).sum()
    return f2, z2, (1 - r2 / tot) if tot > 0 else 0.0


def find_taps(X, thr):
    acc = fband(X[:, :3], 3.0, 99.0)
    e = np.abs(acc).max(axis=1)
    noise = np.median(e) * 1.4826
    thr = max(thr, 6 * noise)
    taps, last = [], -10 ** 9
    for i in np.flatnonzero(e > thr):
        if i - last < int(0.8 * FS):
            continue
        j = i + int(np.argmax(e[i:i + 6]))
        last = i
        if j + int(0.5 * FS) < len(e) and j > int(0.5 * FS):
            taps.append(j)
    return taps, acc, noise


def flag(f, z):
    out = []
    if np.isfinite(f):
        if f > 80:
            out.append("too stiff to measure")
        elif f < 20:
            out.append("below 20 Hz")
        elif f > 28:
            out.append("above 28 Hz")
        for k in KEEP_OUT:
            if abs(f - k) <= 0.15 * k:
                out.append(f"near {k:g} Hz line")
    if np.isfinite(z) and not (np.isfinite(f) and f > 80):
        if z < 0.05:
            out.append("under-damped")
        elif z > 0.15:
            out.append("over-damped")
    return ", ".join(out) if out else "in range"


def fmt_f(f):
    return "  >80" if f > 80 else f"{f:5.1f}"


def local_peaks(F, E, lo=4.0, hi=80.0, n=4, rel=0.1):
    m = np.flatnonzero((F >= lo) & (F <= hi))
    i = m[(E[m] > E[m - 1]) & (E[m] >= E[m + 1])]
    i = i[E[i] > rel * E[m].max()] if len(i) else i
    return sorted(i[np.argsort(E[i])[::-1][:n]], key=lambda k: -E[k])


def modes(X, taps, T):
    """Modes from all taps together: averaged ring-down spectrum (1.2 s after each tap) minus the quiet background.
    Rocking = gyro; its pivot distance r = |accel| / (omega |gyro|) says where the lidar tilts about:
    a few cm below the IMU = on its dampers; ~10+ cm = a tall mount or the whole drone moving."""
    hp = fband(X, 2.0, 99.0)
    hp[:, 3:] = np.radians(hp[:, 3:])                       # gyro rad/s
    hp[:, :3] *= 9.81                                       # accel m/s^2
    n, nfft = int(1.2 * FS), 1024
    w = np.hanning(n)[:, None]
    ok = [j for j in taps if j + 4 + n < len(X) and not ((CLIP_T > T[j] - 0.05) & (CLIP_T < T[j] + 0.3)).any()]
    if len(ok) < 3:
        return None
    F = np.fft.rfftfreq(nfft, 1 / FS)
    S = np.array([np.fft.rfft(hp[j + 4:j + 4 + n] * w, nfft, axis=0) for j in ok])
    busy = np.zeros(len(X), bool)
    for j in taps:
        busy[max(0, j - 20):j + int(2.0 * FS)] = True
    qs = [i for i in range(0, len(X) - n, n) if not busy[i:i + n].any()]
    B = np.mean([np.abs(np.fft.rfft(hp[i:i + n] * w, nfft, axis=0)) ** 2 for i in qs], axis=0) if qs else 0
    E = np.clip((np.abs(S) ** 2).mean(0) - B, 0, None)
    Eg, Ea = E[:, 3:].sum(1), E[:, :3].sum(1)
    pg, pa = local_peaks(F, Eg), local_peaks(F, Ea)
    if not pg:
        return None
    fr = F[pg[0]]
    k = slice(pg[0] - 1, pg[0] + 2)
    rs = []
    for ai, gi in [(0, 4), (1, 3)]:
        A, G = S[:, k, ai], S[:, k, gi]
        H = np.abs((np.conj(G) * A).sum() / (np.abs(G) ** 2).sum())
        rs.append(H / (2 * np.pi * fr))
    zs = []
    for j in ok:
        g = hp[j + 4:j + 4 + n, 3:]
        c = int(np.argmax(np.abs(np.fft.rfft(g, nfft, axis=0))[pg[0]]))
        f, z, r2 = fit_mode(g[:int(0.6 * FS), c], fr)
        if r2 > 0.6 and abs(f - fr) < 0.2 * fr:
            zs.append(z)
    return dict(n=len(ok), nq=len(qs), fr=fr, zeta=np.median(zs) if zs else np.nan, nz=len(zs), r=rs,
                rock=[F[i] for i in pg], acc=[F[i] for i in pa])


def tap(files, thr=0.2):
    summary = []
    for fn in files:
        T, X, rx, M, K, N, us = load(fn)
        taps, acc, noise = find_taps(X, thr)
        print(f"== {fn}\n   {T[-1]:.0f} s, timing from {'lidar stamps' if us else 'receive time'}, accel noise {noise*1000:.0f} mg, {len(taps)} taps found")
        if noise > 0.05:
            print(f"   background vibration {noise:.2f} g: motors running? The tap test needs the motors off (use 'run' for motor tests)")
            continue
        if not taps:
            print("   no taps found: tap harder (aim for 0.5-2 g) or check that the recording has the taps")
            continue
        rows = []
        gy = fband(X[:, 3:], 3.0, 99.0)
        print("   tap  axis  peak g | accel x: f Hz  zeta | accel y: f Hz  zeta | accel z: f Hz  zeta | gyro (rocking) x/y/z f Hz")
        for n, j in enumerate(taps, 1):
            ax = int(np.argmax(np.abs(acc[j])))
            res = []
            for c in range(3):
                seg = acc[j + 2:j + 2 + int(0.6 * FS), c]
                mx = np.maximum.accumulate(np.abs(seg)[::-1])[::-1]          # largest |x| from here to the end
                quiet = np.flatnonzero(mx < 0.1 * mx[0])
                n_eff = int(np.clip(quiet[0] if len(quiet) else len(seg), 0.15 * FS, len(seg)))
                fp, _ = peak_freq(seg[:n_eff])
                if fp > 80:
                    res.append((fp, np.nan, 0.0))
                    continue
                f, z, r2 = fit_mode(seg[:max(n_eff, int(0.25 * FS))], fp)
                res.append((f, z if r2 > 0.6 else np.nan, r2))
            gf = [peak_freq(gy[j + 2:j + 2 + int(0.6 * FS), c])[0] for c in range(3)]
            cl = bool(((CLIP_T > T[j] - 0.05) & (CLIP_T < T[j] + 0.3)).any())
            rows.append((ax, res, gf, cl))
            zs = lambda z: f"{z:5.3f}" if np.isfinite(z) else "  -  "
            print(f"   {n:3d}   {'xyz'[ax]}   {np.abs(acc[j]).max():5.2f} | " + " | ".join(f"      {fmt_f(r[0])}  {zs(r[1])}" for r in res)
                  + f" | {'/'.join(fmt_f(g).strip() for g in gf)}" + ("   CLIPPED" if cl else ""))
        print("   per axis, from taps in that direction (median; clipped taps left out):")
        for c in range(3):
            sel = [r for r in rows if r[0] == c and not r[3]]
            src = f"{len(sel)} taps in {'xyz'[c]}"
            if not sel:
                n_clip = sum(1 for r in rows if r[0] == c)
                print(f"     {'xyz'[c]}: " + (f"all {n_clip} taps in {'xyz'[c]} clipped, tap softer" if n_clip else f"no taps in {'xyz'[c]}, tap along {'xyz'[c]}"))
                continue
            f = np.median([r[1][c][0] for r in sel])
            zz = [r[1][c][1] for r in sel if np.isfinite(r[1][c][1])]
            z = np.median(zz) if zz else np.nan
            spread = np.ptp([r[1][c][0] for r in sel]) if len(sel) > 1 else 0
            print(f"     {'xyz'[c]}: f {fmt_f(f).strip()} Hz (spread {spread:.1f})  zeta {z:.3f}  ({src})  -> {flag(f, z)}"
                  if np.isfinite(z) else f"     {'xyz'[c]}: f {fmt_f(f).strip()} Hz (spread {spread:.1f})  zeta -  ({src})  -> {flag(f, z)}")
            summary.append((fn, c, f, z))
        md = modes(X, taps, T)
        if md:
            rflag = "in range" if 20 <= md["fr"] <= 40 else ("too soft" if md["fr"] < 20 else "stiff")
            print(f"   modes from all {md['n']} taps together (averaged ring-down spectrum, {md['nq']} quiet stretches removed):")
            print(f"     rocking (gyro) peaks: {', '.join(f'{v:.1f}' for v in md['rock'])} Hz.  Main {md['fr']:.1f} Hz, zeta "
                  + (f"{md['zeta']:.3f} ({md['nz']} fits)" if np.isfinite(md['zeta']) else "-")
                  + f", pivot {100*np.mean(md['r']):.1f} cm below the lidar IMU (ax/gy {100*md['r'][0]:.1f}, ay/gx {100*md['r'][1]:.1f})  -> {rflag} (target 20-40 Hz)")
            print(f"     accel peaks: {', '.join(f'{v:.1f}' for v in md['acc'])} Hz")
            summary.append((fn, 3, md["fr"], md["zeta"]))
    if len(files) > 1 and summary:
        print("\n== comparison: f Hz / zeta per axis")
        for fn in files:
            s = [x for x in summary if x[0] == fn]
            if s:
                print(f"   {fn.split('/')[-1].split(chr(92))[-1]:40s} " + "   ".join(f"{['x', 'y', 'z', 'rocking'][c]} {fmt_f(f).strip()}/" + (f"{z:.3f}" if np.isfinite(z) else "-") for _, c, f, z in s))
        print("   target: 20-28 Hz (rocking 20-40 Hz), zeta 0.05-0.15, away from 15.75 / 31.5 / 47.3 Hz (+-15 %)")


def run(files):
    for fn in files:
        T, X, rx, M, K, N, us = load(fn)
        hp = fband(X, 3.0, 99.0)
        print(f"== {fn}\n   {T[-1]:.0f} s, {len(K)} markers")
        if len(K):
            edges = [(K[i] + 0.5, (K[i + 1] if i + 1 < len(K) else rx[-1]) - 0.5, str(N[i])) for i in range(len(K))]
        else:
            edges = [(rx[0] + s, rx[0] + s + 1, f"{s:.0f}-{s+1:.0f} s") for s in np.arange(0, T[-1] - 1, 1.0)]
        print("   segment               s  lidar accel >3 Hz x/y/z g   max g  clip %  gyro >3 Hz x/y/z dps   main peaks Hz (lidar, as seen at 200 Hz)")
        for a, b, nm in edges:
            k = (rx >= a) & (rx < b)
            if k.sum() < 40:
                continue
            A = hp[k]
            pk = []
            for c in range(3):
                S = np.abs(np.fft.rfft(A[:, c] * np.hanning(k.sum()), 2048))
                f = np.fft.rfftfreq(2048, 1 / FS)
                m = f > 4
                pk.append(f[m][np.argmax(S[m])])
            raw = X[k, :3]
            print(f"   {nm[:20]:20s} {(b-a):4.0f}  {A[:,0].std():.3f}/{A[:,1].std():.3f}/{A[:,2].std():.3f}            {np.abs(raw).max():4.2f}  {100*(np.abs(raw)>=3.95).mean():5.2f}"
                  f"   {A[:,3].std():5.1f}/{A[:,4].std():5.1f}/{A[:,5].std():5.1f}         {'/'.join(f'{p:.0f}' for p in pk)}")
        if M is not None:
            print("   (FCU imu via mavros is PX4-filtered at 30 Hz, so it is not used here; for the frame side use a ulog with raw IMU logging)")


if __name__ == "__main__":
    if len(sys.argv) < 3 or sys.argv[1] not in ("tap", "run"):
        print(__doc__)
        sys.exit(1)
    (tap if sys.argv[1] == "tap" else run)(sys.argv[2:])
