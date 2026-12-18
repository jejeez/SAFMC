"""Where to point the camera while flying: a short look-ahead along the route.

The route is fixed; only the heading is chosen, a few steps ahead, to cover as many new cells as
possible. A beam search keeps the best few heading sequences and counts each cell once.
"""
import numpy as np


def wrap(a):
    return (np.asarray(a) + np.pi) % (2 * np.pi) - np.pi


def route_nodes(route, step, steps, smoothing):
    """Poses along the route: (distance, x, y, direction of travel) every `step` metres."""
    pts = np.asarray(route, float)
    seg = np.hypot(*np.diff(pts, axis=0).T)
    keep = np.concatenate(([True], seg > 1e-6))
    pts = pts[keep]
    along = np.concatenate(([0.0], np.cumsum(seg[seg > 1e-6])))
    length = along[-1]
    if length < 1e-6:
        return []

    def at(s):
        return np.array((np.interp(s, along, pts[:, 0]), np.interp(s, along, pts[:, 1])))

    nodes = []
    for k in range(1, min(steps, int(np.ceil(length / step - 1e-9))) + 1):
        s = min(k * step, length)
        start = max(min(s, length - smoothing), 0.0)
        d = at(min(start + smoothing, length)) - at(start)
        x, y = at(s)
        nodes.append((s, x, y, float(np.arctan2(d[1], d[0]))))
    return nodes


def plan_headings(templates, occupied_p, wanted_p, route, yaw, c, target_yaw=None):
    """route: polyline from the drone onwards. yaw: the nose now. target_yaw: heading wanted at the
    end of the route, if the target is that close.

    Returns [(distance along the route, heading), ...], empty if there is no route.
    """
    grid = templates.grid
    nodes = route_nodes(route, c['lookahead_step'], c['lookahead_steps'], c['heading_smoothing'])
    if not nodes:
        return []
    limit = np.radians(c['max_yaw_from_travel'])
    offsets = np.radians(np.arange(-c['max_yaw_from_travel'], c['max_yaw_from_travel'] + 1e-9, c['heading_step']))
    max_turn = np.radians(c['max_turn_per_step']) + 1e-6
    if target_yaw is not None and abs(wrap(target_yaw - nodes[-1][3])) > limit:
        target_yaw = None                       # it needs a stop and a turn anyway

    views = []
    for _, x, y, travel in nodes:
        ix, iy = (int(v) for v in grid.cell(x, y))
        ix, iy = min(max(ix, 0), grid.width - 1), min(max(iy, 0), grid.height - 1)
        views.append(templates.view_at(occupied_p, wanted_p, ix, iy, travel + offsets))
    cells = np.unique(np.concatenate([v[0] for v in views]))

    # (score, new cells, heading, cells already counted, headings so far)
    beams = [(0.0, 0, float(yaw), np.zeros(len(cells), bool), ())]
    for k, ((_, _, _, travel), (seen_cells, masks)) in enumerate(zip(nodes, views)):
        index = np.searchsorted(cells, seen_cells)
        headings = wrap(travel + offsets)
        grown = []
        for total, new, previous, claimed, sequence in beams:
            turn = np.abs(wrap(headings - previous))
            allowed = np.nonzero(turn <= max_turn)[0]
            if len(allowed) == 0:               # e.g. just after a full turn: head back into range
                allowed = np.array([int(np.argmin(turn))])
            if target_yaw is not None:          # stay able to end on the target's heading
                slack = (len(nodes) - 1 - k) * max_turn + np.radians(c['heading_step']) / 2
                reachable = allowed[np.abs(wrap(headings[allowed] - target_yaw)) <= slack]
                if len(reachable):
                    allowed = reachable
            for i in allowed:
                fresh = index[masks[i]]
                fresh = fresh[~claimed[fresh]]
                now = claimed.copy()
                now[fresh] = True
                value = (total + len(fresh) - c['turn_cost'] * np.degrees(turn[i])
                         - c['away_cost'] * np.degrees(abs(offsets[i])))
                grown.append((float(value), new + len(fresh), float(headings[i]), now, sequence + (float(headings[i]),)))
        # Best first; equal scores go to the heading nearer forward.
        grown.sort(key=lambda b: (-b[0], abs(float(wrap(b[2] - travel)))))
        beams = grown[:c['beam_width']]

    _, new, _, _, sequence = beams[0]
    if new == 0 and target_yaw is None:         # nothing to see anywhere: face forward
        sequence = tuple(node[3] for node in nodes)
    return [(node[0], heading) for node, heading in zip(nodes, sequence)]
