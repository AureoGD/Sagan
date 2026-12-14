#!/usr/bin/env python3
"""Plans the Trekking route on a saved map: which optional passages to take,
in which leg and direction, to get the best score (time x multipliers).

  ros2 run swerve_navigation plan_route.py --map ~/maps/arena.yaml \\
      --field ~/maps/arena_field.yaml --out ~/maps/arena_route.yaml

Inputs: the occupancy grid from save_map.py and the field from
record_field.py (markers, passages and clear zones in the map frame).
First the map is cleaned: occupied specks smaller than --min-blob cells and
everything inside the clear zones (where a moving obstacle ran during
mapping) are made free. The cleaned map is written as <map>_clean.yaml;
navigation.launch.py mode:=localization gives it to Nav2.
Outputs: the route (waypoints per leg, for trekking_mission.py) and a picture
of it (<out>.png). It prints the best options it compared.

How: cells whose distance to the nearest occupied cell is at least
--clearance are drivable (unknown cells are drivable but cost more); path
costs grow near obstacles. Shortest paths (Dijkstra, 8-connected) are found
between every pair of key points: the markers and both sides of every
passage line: 0.7 m from it, or further out until the robot has room to
turn (--open-clearance), so a long channel or tunnel gets its entry and
exit beyond its ends, not inside it. Every assignment of passages to legs (or
none), order and direction is then tried. Estimated time = length / --speed
+ --passage-time per passage (x2 if narrower than 0.8 m); score = time x
product of the multipliers (rules 3.8, 3.9).
"""
import argparse
import itertools
import math
import os
import sys

import numpy as np
import yaml
from PIL import Image, ImageDraw
from scipy import ndimage
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra


# ------------------------------------------------------------------ map --

class GridMap:
    def __init__(self, path):
        with open(path) as f:
            meta = yaml.safe_load(f)
        img_path = meta["image"]
        if not os.path.isabs(img_path):
            img_path = os.path.join(os.path.dirname(os.path.abspath(path)), img_path)
        img = np.asarray(Image.open(img_path).convert("L"), dtype=float)
        occ = img / 255.0 if meta.get("negate", 0) else (255.0 - img) / 255.0
        # Row 0 of the image is the top (largest y): flip so row = y index.
        occ = occ[::-1]
        self.res = float(meta["resolution"])
        self.ox, self.oy = float(meta["origin"][0]), float(meta["origin"][1])
        self.occupied = occ > float(meta.get("occupied_thresh", 0.65))
        self.free = occ < float(meta.get("free_thresh", 0.25))
        self.unknown = ~self.occupied & ~self.free
        self.h, self.w = occ.shape

    def clean(self, zones, min_blob):
        """Free the occupied cells inside the clear zones (where a moving
        obstacle ran while mapping) and occupied blobs smaller than min_blob
        cells (noise, e.g. a stray return in a doorway). Returns counts."""
        n_zone = 0
        for x0, y0, x1, y1 in zones:
            i0, j0 = self.cell(min(x0, x1), min(y0, y1))
            i1, j1 = self.cell(max(x0, x1), max(y0, y1))
            i0, j0 = max(i0, 0), max(j0, 0)
            sub = self.occupied[i0:i1 + 1, j0:j1 + 1]
            n_zone += int(sub.sum())
            self.free[i0:i1 + 1, j0:j1 + 1] |= sub
            sub[:] = False
        lab, n = ndimage.label(self.occupied, structure=np.ones((3, 3)))
        sizes = np.bincount(lab.ravel())
        small = (sizes < min_blob)
        small[0] = False
        specks = small[lab]
        self.occupied &= ~specks
        self.free |= specks
        self.unknown = ~self.occupied & ~self.free
        return n_zone, int(specks.sum())

    def save(self, prefix):
        """Write as a map_server map (trinary pgm + yaml)."""
        img = np.full((self.h, self.w), 128, np.uint8)   # unknown (0.5)
        img[self.free] = 254
        img[self.occupied] = 0
        Image.fromarray(img[::-1]).save(prefix + ".pgm")
        with open(prefix + ".yaml", "w") as f:
            yaml.safe_dump({"image": os.path.basename(prefix) + ".pgm", "mode": "trinary",
                            "resolution": self.res, "origin": [self.ox, self.oy, 0.0],
                            "negate": 0, "occupied_thresh": 0.65, "free_thresh": 0.25}, f)

    def cell(self, x, y):
        return int(round((y - self.oy) / self.res - 0.5)), int(round((x - self.ox) / self.res - 0.5))

    def xy(self, i, j):
        return self.ox + (j + 0.5) * self.res, self.oy + (i + 0.5) * self.res


def build_graph(m, clearance, comfort, unknown_factor, zone_mask=None, zone_factor=1.0):
    """Sparse 8-connected graph of the drivable cells."""
    dist = ndimage.distance_transform_edt(~m.occupied) * m.res
    ok = dist >= clearance
    # Cost per metre: 1 far from obstacles, up to 3 at the clearance limit.
    w = 1.0 + 2.0 * np.clip((comfort - dist) / max(1e-6, comfort - clearance), 0, 1)
    w = np.where(m.unknown, w * unknown_factor, w)
    if zone_mask is not None:
        w = np.where(zone_mask, w * zone_factor, w)
    idx = np.full(ok.shape, -1, dtype=np.int64)
    idx[ok] = np.arange(int(ok.sum()))
    rows, cols, vals = [], [], []
    h, w_ = ok.shape

    def shifted(arr, di, dj):
        """(cell, neighbour at +di, +dj) slices of arr."""
        a = arr[0:h - di, max(0, -dj):w_ - max(0, dj)]
        b = arr[di:h, max(0, dj):w_ - max(0, -dj)]
        return a, b

    for di, dj in ((0, 1), (1, 0), (1, 1), (1, -1)):
        step = math.hypot(di, dj) * m.res
        oa, ob = shifted(ok, di, dj)
        ia, ib = shifted(idx, di, dj)
        wa, wb = shifted(w, di, dj)
        both = oa & ob
        rows.append(ia[both]); cols.append(ib[both]); vals.append(step * 0.5 * (wa[both] + wb[both]))
    r = np.concatenate(rows); c = np.concatenate(cols); v = np.concatenate(vals)
    n = int(ok.sum())
    graph = coo_matrix((np.concatenate([v, v]), (np.concatenate([r, c]), np.concatenate([c, r]))),
                       shape=(n, n)).tocsr()
    return graph, idx, ok, dist


def snap(m, ok, x, y, radius):
    """Nearest drivable cell to (x, y) within radius, or None."""
    i0, j0 = m.cell(x, y)
    r = int(math.ceil(radius / m.res))
    best = None
    for i in range(max(0, i0 - r), min(m.h, i0 + r + 1)):
        for j in range(max(0, j0 - r), min(m.w, j0 + r + 1)):
            if ok[i, j]:
                d = math.hypot(i - i0, j - j0)
                if d * m.res <= radius and (best is None or d < best[0]):
                    best = (d, i, j)
    return None if best is None else (best[1], best[2])


# ---------------------------------------------------------------- route --

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--map", required=True, help="occupancy grid .yaml (save_map.py)")
    ap.add_argument("--field", required=True, help="markers and passages (record_field.py)")
    ap.add_argument("--out", required=True, help="route .yaml to write (+ .png)")
    # The saved grid makes walls up to a cell thicker, and distances are to
    # cell centres: a 0.60 m opening reads 0.50-0.55 m. 0.21 m (robot half
    # width 0.23 less that error) keeps such openings; Nav2 then checks the
    # real footprint while driving.
    ap.add_argument("--clearance", type=float, default=0.21,
                    help="min distance robot centre - occupied cell centre (m)")
    ap.add_argument("--comfort", type=float, default=0.6, help="distance with no extra cost (m)")
    # Entry/exit of a passage: the robot lines up there (the mission adds a
    # point 0.5 m further out) and must be able to turn: 0.45 m is the half
    # diagonal of the 0.50 m square plus 10 cm. Inside the 2 m trek1 channel
    # and trek3 tunnel a fixed 0.7 m put the entry 0.3 m inside: the robot
    # turned into line at the mouth and clipped the wall end.
    ap.add_argument("--open-clearance", type=float, default=0.45,
                    help="clearance needed at a passage's entry and exit (m)")
    ap.add_argument("--lead-clearance", type=float, default=0.40,
                    help="clearance needed at the lead-in point before a passage entry (m)")
    ap.add_argument("--unknown-factor", type=float, default=1.5, help="cost factor of unknown cells")
    ap.add_argument("--speed", type=float, default=0.6,
                    help="average speed for the time estimate (trek1 in simulation: 0.6 m/s)")
    ap.add_argument("--passage-time", type=float, default=3.0, help="extra s per passage")
    ap.add_argument("--no-passages", action="store_true", help="markers only")
    ap.add_argument("--require", default="", help="passages that must be taken, e.g. P1,P3")
    ap.add_argument("--exclude", default="", help="passages never taken, e.g. P2")
    ap.add_argument("--zone-factor", type=float, default=10.0,
                    help="cost factor of cells in the clear zones (moving obstacles)")
    ap.add_argument("--zone-passages", action="store_true",
                    help="also consider passages inside a moving-obstacle zone")
    ap.add_argument("--min-blob", type=int, default=0,
                    help="remove occupied blobs with fewer cells (0 = off; careful: thin posts map as 1-4 cell fragments)")
    args = ap.parse_args([a for a in sys.argv[1:] if not a.startswith("--ros-args")])

    m = GridMap(os.path.expanduser(args.map))
    with open(os.path.expanduser(args.field)) as f:
        field = yaml.safe_load(f)
    markers = {mk["id"]: mk for mk in field["markers"]}
    passages = [] if args.no_passages else [p for p in field.get("passages", [])
                                            if p["name"] not in args.exclude.split(",")]
    zones = field.get("clear_zones", [])
    n_zone, n_speck = m.clean(zones, args.min_blob)
    map_prefix = os.path.splitext(os.path.expanduser(args.map))[0]
    m.save(map_prefix + "_clean")
    print(f"cleaned map: {n_speck} speck cells, {n_zone} cells in {len(zones)} clear zones "
          f"-> {map_prefix}_clean.yaml (Nav2 plans on it in mode:=localization)")
    # Moving-obstacle zones: a collision ends the attempt (rule 4.15) and the
    # forward-looking lidar sees a mover coming from the side late. Paths
    # through them cost --zone-factor, and passages inside them are left out
    # unless --zone-passages.
    zone_mask = np.zeros((m.h, m.w), bool)
    for x0, y0, x1, y1 in zones:
        i0, j0 = m.cell(min(x0, x1), min(y0, y1))
        i1, j1 = m.cell(max(x0, x1), max(y0, y1))
        zone_mask[max(i0, 0):i1 + 1, max(j0, 0):j1 + 1] = True

    def in_zone(pt):
        return any(min(z[0], z[2]) <= pt[0] <= max(z[0], z[2]) and
                   min(z[1], z[3]) <= pt[1] <= max(z[1], z[3]) for z in zones)
    if not args.zone_passages:
        for p in [p for p in passages if in_zone(np.mean([p["p1"], p["p2"]], axis=0))]:
            print(f"passage {p['name']}: in a moving-obstacle zone, left out (--zone-passages to allow)")
            passages.remove(p)
    graph, idx, ok, dist = build_graph(m, args.clearance, args.comfort, args.unknown_factor,
                                       zone_mask, args.zone_factor)
    print(f"map {m.w} x {m.h} cells ({m.w * m.res:.1f} x {m.h * m.res:.1f} m), "
          f"{int(ok.sum())} drivable")

    # Key points: markers, then both sides of every passage.
    keys, names = [], []
    for k in (1, 2, 3, 4):
        mk = markers[k]
        # A cone (or noise) may occupy the centre: any drivable cell on the plate.
        c = snap(m, ok, mk["x"], mk["y"], 0.75)
        if c is None:
            sys.exit(f"marker {k}: no drivable cell on or next to the plate")
        keys.append(c); names.append(f"M{k}")
    pinfo = []
    for p in passages:
        a, b = np.array(p["p1"], float), np.array(p["p2"], float)
        mid = (a + b) / 2
        t = (b - a) / np.linalg.norm(b - a)
        n = np.array([t[1], -t[0]])
        sides, offs = [], []
        for s in (-1, 1):
            # From 0.7 m out to 3 m: the first point with room to turn.
            off = 0.7
            for o in np.arange(0.7, 3.0 + 1e-9, 0.05):
                i, j = m.cell(*(mid + s * o * n))
                if 0 <= i < m.h and 0 <= j < m.w and dist[i, j] >= args.open_clearance:
                    off = float(o)
                    break
            c = snap(m, ok, *(mid + s * off * n), 0.3)
            sides.append(c); offs.append(off)
        if None in sides:
            print(f"passage {p['name']}: a side is not drivable on the map: skipped")
            continue
        if max(offs) > 0.7:
            print(f"passage {p['name']}: entry/exit {offs[0]:.2f} / {offs[1]:.2f} m from the line "
                  f"(room to turn)")
        info = dict(p=p, mid=mid, n=n, width=float(np.linalg.norm(b - a)), key=len(keys),
                    span=sum(offs))
        keys += sides; names += [p["name"] + "-", p["name"] + "+"]
        pinfo.append(info)
    src = np.array([idx[c] for c in keys])
    D, pred = dijkstra(graph, indices=src, return_predecessors=True)
    K = D[:, src]

    # A passage is usable only if its two sides connect near the line.
    usable = []
    for pi in pinfo:
        k = pi["key"]
        through = K[k, k + 1]
        # through is a cost, up to 3x the length next to walls (build_graph):
        # a narrow channel driven straight costs up to 3 x its span.
        if not np.isfinite(through) or through > 3.0 * pi["span"] + 1.0:
            print(f"passage {pi['p']['name']}: cannot be driven through on the map "
                  f"(cost between its sides {through:.1f}): skipped")
            continue
        usable.append(pi)
    for a, b in ((0, 1), (1, 2), (2, 3)):
        if not np.isfinite(K[a, b]):
            sys.exit(f"no path from marker {a + 1} to marker {b + 1} on the map")

    required = set(x for x in args.require.split(",") if x)

    def passage_time(pi):
        return args.passage_time * (2.0 if pi["width"] < 0.8 else 1.0)

    options = []
    P = len(usable)
    for assign in itertools.product((0, 1, 2, 3), repeat=P):   # 0: skip, else leg index
        taken = {usable[i]["p"]["name"] for i in range(P) if assign[i]}
        if not required <= taken:
            continue
        legs = {1: [], 2: [], 3: []}
        for i, a in enumerate(assign):
            if a:
                legs[a].append(i)
        best_legs, total_len, total_t = {}, 0.0, 0.0
        for leg, members in legs.items():
            s, e = leg - 1, leg
            best = None
            for order in itertools.permutations(members):
                for dirs in itertools.product((0, 1), repeat=len(order)):
                    seq = [s]
                    for i, d in zip(order, dirs):
                        k = usable[i]["key"]
                        seq += [k + d, k + 1 - d]
                    seq.append(e)
                    length = sum(K[seq[q], seq[q + 1]] for q in range(len(seq) - 1))
                    if best is None or length < best[0]:
                        best = (length, seq, order)
            length, seq, order = best
            best_legs[leg] = (seq, order)
            total_len += length
            total_t += length / args.speed + sum(passage_time(usable[i]) for i in order)
        mult = math.prod(usable[i]["p"]["multiplier"] for i in range(P) if assign[i])
        options.append(dict(score=float(total_t * mult), time=float(total_t),
                            length=float(total_len), mult=float(mult),
                            taken=sorted(taken), legs=best_legs))
    options.sort(key=lambda o: o["score"])
    seen, unique = set(), []
    for o in options:          # best way of taking each set of passages
        if tuple(o["taken"]) not in seen:
            seen.add(tuple(o["taken"])); unique.append(o)
    options = unique
    plain = min((o for o in options if not o["taken"]), key=lambda o: o["score"], default=None)
    print("\nbest options (estimated):")
    print("  passages            length    time   mult   score")
    for o in options[:8]:
        print(f"  {','.join(o['taken']) or '-':18s} {o['length']:6.1f} m {o['time']:6.1f} s "
              f"{o['mult']:6.3f} {o['score']:6.1f} s")
    if plain is not None and plain not in options[:8]:
        print(f"  {'(markers only)':18s} {plain['length']:6.1f} m {plain['time']:6.1f} s "
              f"{plain['mult']:6.3f} {plain['score']:6.1f} s")
    best = options[0]

    # Waypoints and the dense path of every leg.
    def path_between(a, b):
        cells = []
        node = idx[keys[b]]
        while node >= 0 and node != idx[keys[a]]:
            cells.append(node)
            node = pred[a, node]
        cells.append(idx[keys[a]])
        return [m.xy(*lut[c]) for c in reversed(cells)]

    lut = np.argwhere(ok)   # node number -> (row, col): idx was assigned in this order

    route_legs, drawn = [], []
    for leg in (1, 2, 3):
        seq, order = best["legs"][leg]
        wps, leads = [], []
        for q in range(1, len(seq) - 1, 2):
            pi = usable[order[(q - 1) // 2]]
            entry, exit_ = seq[q], seq[q + 1]
            n = pi["n"] if exit_ > entry else -pi["n"]
            yaw = math.atan2(n[1], n[0])
            for kk in (entry, exit_):
                x, y = m.xy(*keys[kk])
                wps.append([round(float(x), 3), round(float(y), 3), round(float(yaw), 3)])
            # Lead-in point for the mission's line-up: up to 0.5 m before the
            # entry, only as far as the robot has room (--lead-clearance);
            # a fixed 0.5 m put trek5's 0.3 m from the border.
            ex_, ey_ = m.xy(*keys[entry])
            lead = [ex_, ey_]
            for o in np.arange(0.05, 0.5 + 1e-9, 0.05):
                lx, ly = ex_ - n[0] * o, ey_ - n[1] * o
                i, j = m.cell(lx, ly)
                if not (0 <= i < m.h and 0 <= j < m.w) or dist[i, j] < args.lead_clearance:
                    break
                lead = [lx, ly]
            leads.append([round(float(lead[0]), 3), round(float(lead[1]), 3), round(float(yaw), 3)])
        pts = []
        for q in range(len(seq) - 1):
            seg = path_between(seq[q], seq[q + 1])
            pts += seg if not pts else seg[1:]
        drawn.append(pts)
        mk = markers[leg + 1]
        # Final goal: the plate centre, or 0.45 m short of it with a cone.
        (px, py) = pts[-min(len(pts), 8)]
        yaw = math.atan2(mk["y"] - py, mk["x"] - px)
        tx, ty = mk["x"], mk["y"]
        if mk.get("cone"):
            tx -= 0.45 * math.cos(yaw); ty -= 0.45 * math.sin(yaw)
        wps.append([round(float(tx), 3), round(float(ty), 3), round(float(yaw), 3)])
        step = max(1, int(0.25 / m.res))
        route_legs.append({"to": leg + 1,
                           "passages": [usable[i]["p"]["name"] for i in order],
                           "waypoints": wps,
                           "leads": leads,
                           "path": [[round(float(x), 2), round(float(y), 2)] for x, y in pts[::step] + [pts[-1]]]})

    out = os.path.expanduser(args.out)
    os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
    route = {"map": os.path.abspath(os.path.expanduser(args.map)),
             "field": os.path.abspath(os.path.expanduser(args.field)),
             "estimate": {"length_m": round(best["length"], 1), "time_s": round(best["time"], 1),
                          "multiplier": round(best["mult"], 4), "score_s": round(best["score"], 1),
                          "speed": args.speed},
             "markers": [{"id": k, "x": float(markers[k]["x"]), "y": float(markers[k]["y"]),
                          "cone": bool(markers[k].get("cone", False))} for k in (1, 2, 3, 4)],
             "passages": [pi["p"] for pi in usable],
             "legs": route_legs}
    with open(out, "w") as f:
        f.write("# Trekking route (plan_route.py): input of trekking_mission.py\n")
        yaml.safe_dump(route, f, sort_keys=False, default_flow_style=None)
    print(f"\nchosen: {','.join(best['taken']) or 'markers only'}: "
          f"{best['length']:.1f} m, ~{best['time']:.0f} s x {best['mult']:.3f} = {best['score']:.0f} s")
    print(f"wrote {out}")
    draw(m, ok, markers, usable, drawn, os.path.splitext(out)[0] + ".png")
    return 0


def draw(m, ok, markers, usable, legs, path):
    s = 4 if m.res >= 0.05 else 2   # pixels per cell
    img = np.full((m.h, m.w, 3), 160, np.uint8)
    img[m.free] = (235, 235, 235)
    img[m.free & ~ok] = (215, 190, 190)          # free but too close for the robot centre
    img[m.occupied] = (30, 30, 30)
    im = Image.fromarray(img[::-1]).resize((m.w * s, m.h * s), Image.NEAREST)
    d = ImageDraw.Draw(im)

    def px(x, y):
        return ((x - m.ox) / m.res * s, (m.h - (y - m.oy) / m.res) * s)

    for k, mk in markers.items():
        x0, y0 = px(mk["x"] - 0.5, mk["y"] + 0.5); x1, y1 = px(mk["x"] + 0.5, mk["y"] - 0.5)
        d.rectangle([x0, y0, x1, y1], outline=(200, 160, 0), width=3)
        d.text(px(mk["x"] - 0.1, mk["y"] + 0.2), str(k), fill=(120, 80, 0))
    for pi in usable:
        d.line([px(*pi["p"]["p1"]), px(*pi["p"]["p2"])], fill=(40, 90, 255), width=4)
        d.text(px(*pi["mid"]), f"{pi['p']['name']} x{pi['p']['multiplier']}", fill=(20, 40, 160))
    colors = [(220, 40, 40), (30, 160, 60), (150, 50, 200)]
    for pts, col in zip(legs, colors):
        d.line([px(x, y) for x, y in pts], fill=col, width=3)
    im.save(path)
    print(f"wrote {path}")


if __name__ == "__main__":
    sys.exit(main())
