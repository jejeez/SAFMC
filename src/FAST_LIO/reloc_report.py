#!/usr/bin/env python3
"""reloc_report: summarize a relocalization log (Log/reloc_*.jsonl, see reloc_log.h).

Prints the timeline (windows, attempts, re-levels, lock), the pending-phase and
post-lock statistics, and flags what looks wrong.

usage: reloc_report.py [log.jsonl]        (default: Log/reloc_latest.jsonl)
"""
import json
import os
import statistics as st
import sys

HERE = os.path.dirname(os.path.abspath(__file__))


def load(path):
    recs, bad = [], 0
    for line in open(path):
        line = line.strip()
        if not line:
            continue
        try:
            recs.append(json.loads(line))
        except ValueError:
            bad += 1          # a crash can cut the last line short
    return recs, bad


def fmt_attempt(a):
    s = "#%-3d win %-2d %-13s %6.0f ms  queued %-4d src %5d/%-5d seeds %d(%s)" % (
        a['n'], a['window'], a['result'], a['ms'], a['queued'], a['src_coarse'], a['src_fine'],
        a['seeds'], a['seeds_from'])
    b = a.get('bbs') or {}
    if b.get('modes'):
        s += "  BBS best %.3f margin %.3f" % (b['best'], b['margin'] if b.get('margin') is not None else float('nan'))
    elif 'best_leaf_score' in b:
        s += "  BBS none (best leaf %.3f)" % b['best_leaf_score']
    elif b.get('fail'):
        s += "  BBS %s" % b['fail']
    k = a.get('km') or {}
    if k:
        s += "  KM " + ("err:" + k['error'] if 'error' in k else
                        ("ok %d inl" % k.get('inliers', 0) if k.get('accepted') else
                         ("cached" if k.get('cached') else "rejected %d inl" % k.get('inliers', 0))))
        if k.get('won'):
            s += "(won)"
    if a.get('fine'):
        s += "  fine %.4f" % a['fine'][0]['fit']
        if len(a['fine']) > 1:
            s += " / 2nd %.4f" % a['fine'][1]['fit']
    if a.get('veto'):
        v = a['veto']
        s += "  VETO rival %.4f (dxy %.1f, dyaw %.0f)" % (v['rival_fit'], v['dxy'], v['dyaw_deg'])
    return s


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, 'Log', 'reloc_latest.jsonl')
    recs, bad = load(path)
    print("log: %s  (%d records%s)" % (os.path.realpath(path), len(recs), ", %d unreadable" % bad if bad else ""))
    by = {}
    for r in recs:
        by.setdefault(r['ev'], []).append(r)
    flags = []

    start = (by.get('start') or [{}])[0]
    if start:
        print("config: bbs=%s z[%.2f,%.2f] min_score %.2f | icp fit<%.2f min_pts %d | km %s(compiled %s) | "
              "still_relevel %s | align_max_hz %.1f" % (
                  start['use_bbs'], start['bbs_z_min'], start['bbs_z_max'], start['bbs_min_score'],
                  start['icp_fitness_thresh'], start['icp_min_points'], start['km_fallback_enable'],
                  start['km_compiled'], start['still_relevel_enable'], start['align_max_hz']))
    for m in by.get('map_loaded', []):
        print("map: ok=%s load %.1f s, coarse %d / fine %d pts, bbs_ready %s" % (
            m['ok'], m['load_s'], m['coarse_points'], m['fine_points'], m['bbs_ready']))
        if not m['ok']:
            flags.append("prior map failed to load")
        if start.get('use_bbs') and not m['bbs_ready']:
            flags.append("BBS requested but the grid was not built (local seed grid only)")

    t_imu = by['imu_ready'][0]['t'] if by.get('imu_ready') else None
    rel = (lambda t: t - t_imu) if t_imu is not None else (lambda t: t)

    print("\n== timeline (lidar s since IMU ready) ==")
    keep = ('window_start', 'window_frozen', 'window_extend', 'window_restart', 'attempt', 'relevel',
            'lock', 'track_anomaly', 'hf_hold', 'end')
    for r in recs:
        ev = r['ev']
        if ev not in keep:
            continue
        t = "%8.2f" % rel(r['t']) if r['t'] >= 0 else "     -  "
        if ev == 'attempt':
            print(t, "  attempt", fmt_attempt(r))
        elif ev == 'window_start':
            print(t, "  window %d start" % r['window'])
        elif ev == 'window_frozen':
            print(t, "  window %d frozen: %d pts over %.2f s" % (r['window'], r['points'], r['span_s']))
        elif ev == 'window_extend':
            print(t, "  window %d extending: %d < %d pts" % (r['window'], r['points'], r['needed']))
        elif ev == 'window_restart':
            print(t, "  window %d restart (%s), fails %d, %d pts" % (r['window'], r['reason'], r['fails'], r['points']))
        elif ev == 'relevel':
            print(t, "  RE-LEVEL %.2f deg, removed %.2f m/s -> window dropped" % (r['tilt_deg'], r['removed_vel']))
        elif ev == 'lock':
            print(t, "  LOCK x %.2f y %.2f z %.2f yaw %.1f roll %.2f pitch %.2f | %.1f s after IMU ready, %d attempts, "
                  "%d windows, vel %.3f, queued %d" % (r['x'], r['y'], r['z'], r['yaw_deg'], r['roll_deg'],
                                                        r['pitch_deg'], r['since_imu_ready'], r['attempts'],
                                                        r['windows'], r['vel'], r['queued']))
        elif ev == 'track_anomaly':
            print(t, "  TRACK ANOMALY step %.2f m, vel %.2f, effective %d, res %.4f" % (
                r['step'], r['vel'], r['effective'], r['res_mean']))
        elif ev == 'hf_hold':
            print(t, "  hf_hold dt %.2f s (dr_age %.2f)" % (r['dt'], r['dr_age']))
        elif ev == 'end':
            print(t, "  end: locked %s, %d attempts, %d windows, %d re-levels" % (
                r['locked'], r['attempts'], r['windows'], r['relevels']))

    pend = by.get('pending', [])
    if pend:
        print("\n== pending phase (%d s) ==" % len(pend))
        # samples where the still detector judged too few frames say nothing
        sr = [p['still_ratio'] for p in pend if p.get('frames', 0) >= 10] or [float('nan')]
        print("still ratio: median %.2f, min %.2f | ESEKF |v| max %.3f m/s | max tilt corrected %.3f deg | "
              "max queued %d" % (st.median(sr), min(sr), max(p['vel'] for p in pend),
                                 max(p['max_tilt_deg'] for p in pend), max(p['queued'] for p in pend)))
        if max(p['vel'] for p in pend) > 0.5:
            flags.append("ESEKF velocity reached %.2f m/s while pending (drone not still?)" % max(p['vel'] for p in pend))
        if min(sr) < 0.5:   # nan compares False
            flags.append("drone was often NOT still while pending (min still ratio %.2f)" % min(sr))

    attempts = by.get('attempt', [])
    locks = by.get('lock', [])
    if attempts:
        res = {}
        for a in attempts:
            res[a['result']] = res.get(a['result'], 0) + 1
        print("\n== attempts: %d ==  %s" % (len(attempts), ", ".join("%s %d" % kv for kv in sorted(res.items()))))
        print("duration: median %.0f ms, max %.0f ms" % (st.median(a['ms'] for a in attempts),
                                                       max(a['ms'] for a in attempts)))
        if max(a['queued'] for a in attempts) > 50:
            flags.append("an attempt started with %d scans queued (node behind real time)"
                         % max(a['queued'] for a in attempts))
    if not locks:
        flags.append("NEVER LOCKED")
    else:
        L = locks[0]
        ok = [a for a in attempts if a['result'] == 'ok']
        if ok and ok[0].get('fine'):
            f = ok[0]['fine']
            thr = start.get('icp_fitness_thresh', float('nan'))
            print("lock fit %.4f (threshold %.2f)" % (f[0]['fit'], thr) +
                  ("; best distinct rival %.4f" % f[1]['fit'] if len(f) > 1 else ""))
            if thr == thr and f[0]['fit'] > 0.5 * thr:
                flags.append("lock fitness %.4f is over half the threshold %.2f" % (f[0]['fit'], thr))
            b = ok[0].get('bbs') or {}
            if b.get('modes', 0) > 1 and b.get('margin') is not None and b['margin'] < start.get('bbs_score_margin', 0.1):
                flags.append("BBS was 2D-ambiguous at the lock (margin %.3f); 3D ICP decided" % b['margin'])
        if abs(L['roll_deg']) > 2 or abs(L['pitch_deg']) > 2:
            flags.append("lock has roll %.1f / pitch %.1f deg: map or scan not gravity-aligned"
                         % (L['roll_deg'], L['pitch_deg']))
        if L['since_imu_ready'] > 30:
            flags.append("lock took %.0f s" % L['since_imu_ready'])
        if L['vel'] > 0.2:
            flags.append("ESEKF |v| = %.2f m/s at lock (handover not from rest)" % L['vel'])

    track = by.get('track', [])
    if track:
        early = [r for r in track if 0 <= r['since_lock'] < 10]
        print("\n== after lock (%d samples) ==" % len(track))
        for name, rs in (("first 10 s", early), ("all", track)):
            if rs:
                ratio = [r['effective'] / max(1, r['feats']) for r in rs]
                print("%-10s matched ratio median %.2f min %.2f (pts/scan %d-%d) | res_mean median %.4f max %.4f"
                      " | |v| max %.2f" % (
                          name, st.median(ratio), min(ratio), min(r['feats'] for r in rs),
                          max(r['feats'] for r in rs), st.median(r['res_mean'] for r in rs),
                          max(r['res_mean'] for r in rs), max(r['vel'] for r in rs)))
        # Judge the share of scan points that found a map plane, not the raw count:
        # at lio_hz=100 a scan is only 10 ms of points, so 100-400 per scan is normal.
        if early and min(r['effective'] / max(1, r['feats']) for r in early) < 0.5:
            flags.append("under half of the scan matches the map right after the lock (min %.2f): possible wrong lock"
                         % min(r['effective'] / max(1, r['feats']) for r in early))
        if early and max(r['res_mean'] for r in early) > 0.1:
            flags.append("large residuals right after the lock (max %.3f m): possible wrong lock"
                         % max(r['res_mean'] for r in early))
    if by.get('track_anomaly'):
        flags.append("%d tracking anomalies (jumps / implausible speed)" % len(by['track_anomaly']))
    if by.get('hf_suppress'):
        flags.append("/Odometry_hf suppressed %d times (scan updates stopped > hf_max_dr_s)" % len(by['hf_suppress']))

    print("\n== flags ==")
    for f in flags or ["none"]:
        print(" -", f)


if __name__ == '__main__':
    main()
