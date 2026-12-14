#!/usr/bin/env python3
"""Generates five Trekking test courses (Copa Pinhao "Robo Trekking" rules,
revision 08/05/2026) for the simulator, and checks them against the rules.

For each course trek<N> it writes
  models/scene_trek<N>.xml   MuJoCo world      (ros2 launch ... world:=trek<N>)
  models/trek/trek<N>.yaml   markers, obstacles, passages, moving obstacles:
                             read by swerve_navigation's trekking_referee.py

Rules modelled (section numbers of the rule book):
  3.4  four yellow 1000 x 1000 x 2 mm metal plates (markers)
  3.5  optional 50 cm orange/white cones on the marker centres (pushable)
  3.1  uneven floor, ramps, bumps, stones, dirt, sand        (--rough: trek2, trek3)
  3.3  wet floor and puddles (low friction)                  (trek2, trek5)
  3.6  painted lines on the floor                            (trek5)
  3.7  obstacles at least 1 m from every marker centre       (checked)
  3.8  optional passages with a time multiplier, a line of at least 600 mm
       crossed normal to it (3.12)                           (checked)
  3.13-3.15 moving obstacle: at least 60 cm tall, at most 1 m/s, random,
       always leaving a 60 cm opening                        (trek4)
  4.2  robot starts on marker 1 (the origin, facing +x)
  A.2  convex arena, preferably a parallelogram
  A.3  no straight line of sight from marker 3 to marker 4   (checked)
  A.4-A.6 passages: small detour 0.8-0.9, big detour 0.5-0.7,
       navigation/perception challenge 0.1-0.2

Checks: every marker reachable in order by a 0.50 m robot (grid search with
0.27 m clearance, which needs openings of at least 0.55 m), every passage
reachable from both sides.

  python3 scripts/make_trekking.py           flat ground everywhere (default)
  python3 scripts/make_trekking.py --rough   uneven ground: trek2 grass, dirt
      with ruts and gravel (heightfields), trek3 speed bumps and a ramped deck
  (from swerve_description; then colcon build)

The default is flat ground, for first tests of navigation: with the 65 mm
wheels the robot stalls in the trek2 ruts and on the trek3 bumps.
"""
import math
import os

import numpy as np
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
MODELS = os.path.join(HERE, "..", "models")
WALL_H = 0.5          # arena border height (m)
CLEARANCE = 0.27      # robot half width used by the reachability check
GRID = 0.05
ROUGH = False         # --rough: uneven ground in trek2 and trek3


# ---------------------------------------------------------------- course --

class Course:
    def __init__(self, name, title, description, arena):
        self.name, self.title, self.description = name, title, description
        self.arena = arena            # convex polygon, counter-clockwise
        self.markers = []             # (x, y, cone)
        self.obstacles = []           # dicts: box / cylinder (static, solid)
        self.passages = []            # dicts: name, p1, p2, multiplier, kind
        self.movers = []              # dicts: name, radius, height, region, speed
        self.xml = []                 # extra worldbody XML (not obstacles)
        self.assets, self.defaults, self.custom = [], [], []
        self.drivable = []            # notes: ramps, bumps, tunnel roofs...

    # --- elements ---
    def marker(self, x, y, cone=False):
        self.markers.append((x, y, cone))

    def box(self, name, x, y, hx, hy, h=0.5, yaw=0.0, rgba="0.72 0.70 0.66 1", z0=0.0):
        self.obstacles.append(dict(kind="box", name=name, x=x, y=y, hx=hx, hy=hy,
                                   yaw=yaw, height=h))
        self.xml.append(
            f'    <geom name="{name}" type="box" pos="{x:.3f} {y:.3f} {z0 + h / 2:.3f}" '
            f'size="{hx:.3f} {hy:.3f} {h / 2:.3f}" euler="0 0 {yaw:.4f}" rgba="{rgba}"/>')

    def cylinder(self, name, x, y, r, h=0.5, rgba="0.85 0.45 0.2 1", z0=0.0, material=None):
        self.obstacles.append(dict(kind="cylinder", name=name, x=x, y=y, r=r, height=h))
        mat = f' material="{material}"' if material else ""
        self.xml.append(
            f'    <geom name="{name}" type="cylinder" pos="{x:.3f} {y:.3f} {z0 + h / 2:.3f}" '
            f'size="{r:.3f} {h / 2:.3f}" rgba="{rgba}"{mat}/>')

    def gate(self, name, x, y, normal_deg, width, multiplier, kind, leg, post_r=0.08,
             posts=True, note=""):
        """Optional passage: line of length `width` through (x, y), crossed
        along normal_deg; with posts, two round posts just outside its ends.
        leg: the marker the robot is heading to when it takes the passage
        (used by the referee's --bonus route)."""
        a = math.radians(normal_deg)
        tx, ty = -math.sin(a), math.cos(a)          # along the line
        h = width / 2
        p1 = (x - tx * h, y - ty * h)
        p2 = (x + tx * h, y + ty * h)
        self.passages.append(dict(name=name, p1=[round(p1[0], 3), round(p1[1], 3)],
                                  p2=[round(p2[0], 3), round(p2[1], 3)],
                                  multiplier=multiplier, kind=kind, leg=leg, note=note))
        if posts:
            for i, s in enumerate((-1, 1)):
                d = h + post_r
                self.cylinder(f"{name}_post{i}", x + s * tx * d, y + s * ty * d, post_r,
                              h=0.6, rgba="0.95 0.95 0.95 1")
        # Painted line on the floor (visual only).
        self.xml.append(
            f'    <geom name="{name}_line" type="box" pos="{x:.3f} {y:.3f} 0.001" '
            f'size="0.025 {h:.3f} 0.001" euler="0 0 {a:.4f}" contype="0" conaffinity="0" '
            f'rgba="0.2 0.5 1 1"/>')

    def mover(self, name, x0, y0, region, radius=0.25, height=0.8, speed=1.0):
        self.movers.append(dict(name=name, radius=radius, height=height,
                                region=[round(v, 3) for v in region], max_speed=speed))
        self.xml.append(
            f'    <!-- Moving obstacle (rule 3.13): wanders in x {region[0]}..{region[2]}, '
            f'y {region[1]}..{region[3]} -->\n'
            f'    <body name="{name}" mocap="true" pos="{x0} {y0} 0">\n'
            f'      <geom name="{name}_geom" type="cylinder" pos="0 0 {height / 2}" '
            f'size="{radius} {height / 2}" rgba="0.8 0.1 0.6 1"/>\n'
            f'      <geom name="{name}_stripe" type="cylinder" pos="0 0 {height - 0.1}" '
            f'size="{radius + 0.005} 0.04" rgba="1 1 1 1" contype="0" conaffinity="0"/>\n'
            f'    </body>')
        self.custom.append(
            f'    <numeric name="{name}" data="{" ".join(f"{v:.3f}" for v in region)} {speed}"/>')

    def patch(self, name, x, y, hx, hy, friction, rgba, yaw=0.0, solref="0.02 1", note=""):
        """Low, drivable floor patch (wet floor, puddle, sand) with its own
        friction: a 3 mm plate with contact priority."""
        self.xml.append(
            f'    <!-- {note} friction {friction.split()[0]} -->\n'
            f'    <geom name="{name}" type="box" pos="{x:.3f} {y:.3f} 0.0015" '
            f'size="{hx:.3f} {hy:.3f} 0.0015" euler="0 0 {yaw:.4f}" priority="1" '
            f'friction="{friction}" solref="{solref}" rgba="{rgba}"/>')
        self.drivable.append(f"{name}: {note}, friction {friction.split()[0]}")

    def paint_line(self, name, x1, y1, x2, y2, width=0.05, rgba="1 1 1 1"):
        cx, cy = (x1 + x2) / 2, (y1 + y2) / 2
        length = math.hypot(x2 - x1, y2 - y1)
        yaw = math.atan2(y2 - y1, x2 - x1)
        self.xml.append(
            f'    <geom name="{name}" type="box" pos="{cx:.3f} {cy:.3f} 0.0008" '
            f'size="{length / 2:.3f} {width / 2:.3f} 0.0008" euler="0 0 {yaw:.4f}" '
            f'contype="0" conaffinity="0" rgba="{rgba}"/>')

    def ramp_deck(self, name, x0, x1, y, width, height, slope_deg=10.0):
        """Raised deck from x0 to x1 (flat top) with a ramp at each end."""
        run = height / math.tan(math.radians(slope_deg))
        length = math.hypot(run, height)
        a = math.radians(slope_deg)
        t = 0.02  # ramp plate half thickness
        # Ramp plates: top surface from ground to deck height.
        for i, (xs, sign) in enumerate(((x0 - run, 1), (x1 + run, -1))):
            cx = xs + sign * run / 2 + sign * math.sin(a) * t
            cz = height / 2 - math.cos(a) * t
            self.xml.append(
                f'    <geom name="{name}_ramp{i}" type="box" pos="{cx:.4f} {y:.3f} {cz:.4f}" '
                f'size="{length / 2:.4f} {width / 2:.3f} {t}" euler="0 {-sign * a:.4f} 0" '
                f'rgba="0.55 0.45 0.35 1"/>')
        self.xml.append(
            f'    <geom name="{name}_deck" type="box" pos="{(x0 + x1) / 2:.3f} {y:.3f} {height / 2:.3f}" '
            f'size="{(x1 - x0) / 2:.3f} {width / 2:.3f} {height / 2:.3f}" rgba="0.60 0.50 0.40 1"/>')
        self.drivable.append(f"{name}: deck {height * 100:.0f} cm high, ramps {slope_deg:.0f} deg")

    def bump(self, name, x, y0, y1, height=0.045, radius=0.09):
        """Speed bump (lombada) across y0..y1 at x: part of a buried capsule."""
        self.xml.append(
            f'    <geom name="{name}" type="capsule" fromto="{x:.3f} {y0:.3f} {height - radius:.3f} '
            f'{x:.3f} {y1:.3f} {height - radius:.3f}" size="{radius}" rgba="0.95 0.8 0.1 1"/>')
        self.drivable.append(f"{name}: speed bump {height * 100:.1f} cm")

    # --- output ---
    def arena_walls(self):
        out = []
        n = len(self.arena)
        for i in range(n):
            (x1, y1), (x2, y2) = self.arena[i], self.arena[(i + 1) % n]
            length = math.hypot(x2 - x1, y2 - y1)
            yaw = math.atan2(y2 - y1, x2 - x1)
            # Outward normal of a counter-clockwise polygon: (dy, -dx).
            nx, ny = (y2 - y1) / length, -(x2 - x1) / length
            cx, cy = (x1 + x2) / 2 + nx * 0.05, (y1 + y2) / 2 + ny * 0.05
            out.append(
                f'    <geom name="border_{i}" type="box" pos="{cx:.3f} {cy:.3f} {WALL_H / 2}" '
                f'size="{length / 2 + 0.1:.3f} 0.05 {WALL_H / 2}" euler="0 0 {yaw:.4f}" '
                f'rgba="0.35 0.35 0.40 1"/>')
        return out

    def marker_xml(self):
        out = []
        for i, (x, y, cone) in enumerate(self.markers, 1):
            out.append(
                f'    <geom name="marker_{i}" type="box" pos="{x} {y} 0.001" size="0.5 0.5 0.001" '
                f'priority="1" friction="0.6 0.01 0.001" rgba="1 0.85 0 1"/>')
            out.append(
                f'    <geom name="marker_{i}_label" type="box" pos="{x} {y + 0.35} 0.0021" '
                f'size="{0.05 * i:.2f} 0.05 0.0001" contype="0" conaffinity="0" rgba="0.1 0.1 0.1 1"/>')
            if cone:
                # Traffic cone (rule 3.5): 50 cm, about 0.6 kg, may be pushed off.
                out.append(
                    f'    <body name="cone_{i}" pos="{x} {y} 0.003">\n'
                    f'      <freejoint/>\n'
                    f'      <geom type="box" pos="0 0 0.01" size="0.15 0.15 0.01" mass="0.3" rgba="0.9 0.35 0.05 1"/>\n'
                    f'      <geom type="cylinder" pos="0 0 0.10" size="0.11 0.08" mass="0.15" rgba="0.9 0.35 0.05 1"/>\n'
                    f'      <geom type="cylinder" pos="0 0 0.24" size="0.08 0.06" mass="0.08" rgba="1 1 1 1"/>\n'
                    f'      <geom type="cylinder" pos="0 0 0.38" size="0.05 0.08" mass="0.05" rgba="0.9 0.35 0.05 1"/>\n'
                    f'      <geom type="cylinder" pos="0 0 0.47" size="0.025 0.03" mass="0.02" rgba="0.9 0.35 0.05 1"/>\n'
                    f'    </body>')
        return out

    def write(self):
        header = "\n".join("     " + ln for ln in self.description.strip().splitlines())
        custom = ("  <custom>\n" + "\n".join(self.custom) + "\n  </custom>\n") if self.custom else ""
        assets = ("  <asset>\n" + "\n".join(self.assets) + "\n  </asset>\n") if self.assets else ""
        defaults = ("  <default>\n" + "\n".join(self.defaults) + "\n  </default>\n") if self.defaults else ""
        xml = (f'<!-- {self.title} (generated by scripts/make_trekking.py: edit that, not this file).\n'
               f'{header}\n'
               f'     Markers, obstacles and passages: trek/{self.name}.yaml. -->\n'
               f'<mujoco model="swerve_scene_{self.name}">\n'
               f'  <include file="scene.xml"/>\n\n'
               f'{assets}{defaults}{custom}'
               f'  <worldbody>\n'
               + "\n".join(self.arena_walls() + self.marker_xml() + self.xml) +
               '\n  </worldbody>\n</mujoco>\n')
        with open(os.path.join(MODELS, f"scene_{self.name}.xml"), "w") as f:
            f.write(xml)
        with open(os.path.join(MODELS, "trek", f"{self.name}.yaml"), "w") as f:
            f.write(self.yaml())

    def yaml(self):
        def pts(p):
            return "[" + ", ".join(f"[{x}, {y}]" for x, y in p) + "]"
        lines = [f"# {self.title} (generated by make_trekking.py)",
                 f"name: {self.name}", f"title: \"{self.title}\"",
                 "description: >"] + ["  " + ln for ln in self.description.strip().splitlines()] + [
                 "time_limit: 600.0          # s, rule 4.17",
                 "robot_size: 0.50           # m, square, rule 2.4",
                 f"arena: {pts(self.arena)}",
                 "markers:                   # 1 x 1 m plates, rule 3.4; robot starts on 1"]
        for i, (x, y, cone) in enumerate(self.markers, 1):
            lines.append(f"  - {{id: {i}, x: {x}, y: {y}, cone: {str(cone).lower()}}}")
        lines.append("obstacles:                 # must not be touched, rule 3.7 / 4.15")
        for o in self.obstacles:
            if o["kind"] == "box":
                lines.append(f"  - {{name: {o['name']}, kind: box, x: {o['x']:.3f}, y: {o['y']:.3f}, "
                             f"hx: {o['hx']:.3f}, hy: {o['hy']:.3f}, yaw: {o['yaw']:.4f}}}")
            else:
                lines.append(f"  - {{name: {o['name']}, kind: cylinder, x: {o['x']:.3f}, "
                             f"y: {o['y']:.3f}, r: {o['r']:.3f}}}")
        lines.append("movers:                    # moving obstacles, rule 3.13 (/swerve/movers)")
        if not self.movers:
            lines[-1] = "movers: []                 # moving obstacles, rule 3.13"
        for m in self.movers:
            lines.append(f"  - {{name: {m['name']}, radius: {m['radius']}, height: {m['height']}, "
                         f"region: {m['region']}, max_speed: {m['max_speed']}}}")
        lines.append("passages:                  # optional, rule 3.8-3.12")
        if not self.passages:
            lines[-1] = "passages: []"
        for p in self.passages:
            lines.append(f"  - {{name: {p['name']}, p1: {p['p1']}, p2: {p['p2']}, "
                         f"multiplier: {p['multiplier']}, leg: {p['leg']}, kind: \"{p['kind']}\"}}")
        lines.append("drivable:                  # terrain features the robot must drive over")
        if not self.drivable:
            lines[-1] = "drivable: []"
        for d in self.drivable:
            lines.append(f"  - \"{d}\"")
        return "\n".join(lines) + "\n"


# --------------------------------------------------------------- checks --

def dist_to_obstacle(o, px, py):
    if o["kind"] == "cylinder":
        return np.hypot(px - o["x"], py - o["y"]) - o["r"]
    c, s = math.cos(o["yaw"]), math.sin(o["yaw"])
    lx = c * (px - o["x"]) + s * (py - o["y"])
    ly = -s * (px - o["x"]) + c * (py - o["y"])
    dx = np.maximum(np.abs(lx) - o["hx"], 0)
    dy = np.maximum(np.abs(ly) - o["hy"], 0)
    inside = (np.abs(lx) <= o["hx"]) & (np.abs(ly) <= o["hy"])
    return np.where(inside, -1.0, np.hypot(dx, dy))


def inside_polygon_dist(poly, px, py):
    """Distance to the border, positive inside (convex CCW polygon)."""
    d = np.full(np.shape(px), np.inf)
    n = len(poly)
    for i in range(n):
        (x1, y1), (x2, y2) = poly[i], poly[(i + 1) % n]
        L = math.hypot(x2 - x1, y2 - y1)
        # Left of a CCW edge is inside.
        d = np.minimum(d, ((x2 - x1) * (py - y1) - (y2 - y1) * (px - x1)) / L)
    return d


def segment_hits(o, a, b):
    t = np.linspace(0, 1, 400)
    return bool(np.any(dist_to_obstacle(o, a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])) <= 0))


def check(course):
    errors = []
    mk = course.markers
    for o in course.obstacles:
        for i, (x, y, _) in enumerate(mk, 1):
            d = float(dist_to_obstacle(o, np.array(x), np.array(y)))
            if d < 1.0:
                errors.append(f"{o['name']} is {d:.2f} m from marker {i} centre (rule 3.7: >= 1 m)")
    for m in course.movers:
        x0, y0, x1, y1 = m["region"]
        for i, (x, y, _) in enumerate(mk, 1):
            dx = max(x0 - x, 0, x - x1); dy = max(y0 - y, 0, y - y1)
            if math.hypot(dx, dy) - m["radius"] < 1.0:
                errors.append(f"{m['name']} can come within 1 m of marker {i}")
    if len(mk) == 4 and not any(segment_hits(o, mk[2][:2], mk[3][:2]) for o in course.obstacles):
        errors.append("marker 3 sees marker 4 in a straight line (A.3)")
    for p in course.passages:
        w = math.dist(p["p1"], p["p2"])
        if w < 0.6 - 1e-6:
            errors.append(f"passage {p['name']} line is {w:.2f} m (rule 3.12: >= 0.60 m)")

    # Reachability on a grid: free where the robot centre keeps CLEARANCE.
    xs = [v[0] for v in course.arena]; ys = [v[1] for v in course.arena]
    gx = np.arange(min(xs), max(xs) + GRID, GRID); gy = np.arange(min(ys), max(ys) + GRID, GRID)
    X, Y = np.meshgrid(gx, gy)
    clear = inside_polygon_dist(course.arena, X, Y)
    for o in course.obstacles:
        clear = np.minimum(clear, dist_to_obstacle(o, X, Y))
    free = clear >= CLEARANCE

    def cell(x, y):
        return int(round((y - gy[0]) / GRID)), int(round((x - gx[0]) / GRID))

    def flood(seed):
        from collections import deque
        seen = np.zeros_like(free)
        q = deque([seed]); seen[seed] = True
        while q:
            i, j = q.popleft()
            for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                a, b = i + di, j + dj
                if 0 <= a < free.shape[0] and 0 <= b < free.shape[1] and free[a, b] and not seen[a, b]:
                    seen[a, b] = True; q.append((a, b))
        return seen

    start = cell(*mk[0][:2])
    if not free[start]:
        errors.append("marker 1 (start) is not free")
        return errors
    reach = flood(start)
    for i, (x, y, _) in enumerate(mk[1:], 2):
        touch = (np.abs(X - x) <= 0.5 + 0.25) & (np.abs(Y - y) <= 0.5 + 0.25)
        if not np.any(reach & touch):
            errors.append(f"marker {i} cannot be reached")
    for p in course.passages:
        if p["kind"].startswith("moving"):
            continue
        (x1, y1), (x2, y2) = p["p1"], p["p2"]
        cx, cy = (x1 + x2) / 2, (y1 + y2) / 2
        L = math.hypot(x2 - x1, y2 - y1)
        nx, ny = (y2 - y1) / L, -(x2 - x1) / L
        for s in (-1, 1):
            i, j = cell(cx + s * 0.6 * nx, cy + s * 0.6 * ny)
            if not reach[i, j] and "tunnel" not in p["kind"] and "ramp" not in p["kind"]:
                errors.append(f"passage {p['name']}: side {s:+d} not reachable")
    return errors


# ------------------------------------------------------------- courses --

def trek1():
    c = Course("trek1", "Trekking 1: indoor basics",
               """Flat indoor hall 16 x 10 m. Boxes and a column between the markers,
a wall with a 0.60 m channel between markers 3 and 4.
Passages: P1 gate 0.90 m (x0.85, small detour), P2 gate 0.80 m
(x0.6, big detour), P3 channel 0.60 m x 2 m (x0.15).""",
               [(-1.5, -5.0), (14.5, -5.0), (14.5, 5.0), (-1.5, 5.0)])
    c.marker(0.0, 0.0); c.marker(12.0, 3.0); c.marker(12.0, -3.0); c.marker(2.0, -3.0)
    c.box("box_a", 6.0, 1.8, 0.5, 1.0)
    c.cylinder("column_b", 9.5, 0.2, 0.35, h=1.5, rgba="0.6 0.6 0.65 1")
    # Wall between markers 3 and 4 (A.3) with the P3 channel (y -4.3 .. -3.7).
    c.box("wall_c_low", 7.0, -4.65, 0.1, 0.35)
    c.box("wall_c_high", 7.0, -2.35, 0.1, 1.35)
    c.box("channel_low", 7.0, -4.35, 1.0, 0.05)
    c.box("channel_high", 7.0, -3.65, 1.0, 0.05)
    c.gate("P1", 4.5, 3.3, 0, 0.9, 0.85, "small detour (A.4)", 2)
    c.gate("P2", 13.6, 0.0, 90, 0.8, 0.6, "big detour (A.5)", 3)
    c.gate("P3", 7.0, -4.0, 0, 0.6, 0.15, "narrow channel 0.60 x 2.0 m (A.6)", 4, posts=False)
    return c


def heightfield_zone(c, rng, name, cx, cy, hx, hy, amp, feature, friction, solref, material,
                     flat_spots, ruts=False):
    """Rough ground tile, flat (z = 0) within 1.1 m of flat_spots."""
    nx, ny = int(2 * hx / GRID) + 1, int(2 * hy / GRID) + 1
    k = max(1, int(round(feature / GRID)))
    def noise(kk):
        coarse = rng.standard_normal((ny // kk + 3, nx // kk + 3)).astype(np.float32)
        z = np.asarray(Image.fromarray(coarse, mode="F").resize((nx + 2 * kk, ny + 2 * kk), Image.BICUBIC))
        z = z[kk:kk + ny, kk:kk + nx]
        return z / max(1e-9, np.abs(z).max())
    z = amp * noise(k) + 0.25 * amp * noise(max(1, k // 4))
    X, Y = np.meshgrid(np.linspace(cx - hx, cx + hx, nx), np.linspace(cy - hy, cy + hy, ny))
    if ruts:
        for y0 in (-1.0, 1.2):
            centre = y0 + 0.2 * np.sin(X / 1.1)
            z -= 0.035 * np.exp(-((Y - centre) / 0.07) ** 2)
    z = z - z.min()
    fade = np.clip((hx - np.abs(X - cx)) / 0.4, 0, 1) * np.clip((hy - np.abs(Y - cy)) / 0.4, 0, 1)
    for (fx, fy, r) in flat_spots:
        fade *= np.clip((np.hypot(X - fx, Y - fy) - r) / 0.5, 0, 1)
    fade = fade * fade * (3 - 2 * fade)
    z *= fade
    top = float(z.max())
    img = np.round(z / top * 255).astype(np.uint8)
    os.makedirs(os.path.join(MODELS, "terrain"), exist_ok=True)
    Image.fromarray(img[::-1]).save(os.path.join(MODELS, "terrain", f"{c.name}_{name}.png"))
    c.assets.append(f'    <hfield name="{c.name}_{name}_hf" file="terrain/{c.name}_{name}.png" '
                    f'size="{hx} {hy} {top:.4f} 0.05"/>')
    c.defaults.append(f'    <default class="{name}">\n      <geom priority="1" friction="{friction}" '
                      f'solref="{solref}"/>\n    </default>')
    c.xml.append(f'    <!-- {name}: relief 0 .. {top * 100:.1f} cm, friction {friction.split()[0]} -->\n'
                 f'    <geom name="{name}_ground" class="{name}" type="hfield" hfield="{c.name}_{name}_hf" '
                 f'pos="{cx} {cy} 0" material="{material}"/>')
    c.drivable.append(f"{name}: relief 0-{top * 100:.1f} cm, friction {friction.split()[0]}")
    return z, (cx - hx, cy - hy)


def trek2():
    ground = ("Grass (x < 6), dirt with ruts (6-12) and gravel with boulders\n"
              "(x > 12); markers and puddles on flat ground." if ROUGH else
              "Flat ground (made with --rough: grass, dirt with ruts, gravel);\n"
              "puddles (low friction) and boulders.")
    c = Course("trek2", "Trekking 2: outdoor " + ("rough ground" if ROUGH else "field (flat)"),
               """Open field, parallelogram arena (A.2) 18 x 12 m. """ + ground + """
Trees and a hedge; the hedge hides marker 4
from marker 3. Passages: P1 between two rocks (x0.85), P2 east gate
(x0.6), P3 0.60 m gap between hedge and border (x0.15).""",
               [(-2.0, -6.0), (16.0, -6.0), (18.0, 6.0), (0.0, 6.0)])
    rng = np.random.default_rng(21)
    mk = [(0.0, 0.0), (14.0, -3.0), (15.0, 3.5), (3.0, 3.5)]
    for x, y in mk:
        c.marker(x, y)
    puddles = [(8.0, -2.3, 0.7), (6.0, 1.5, 0.6), (11.5, 3.0, 0.5)]
    flat = [(x, y, 0.9) for x, y in mk] + [(x, y, r + 0.2) for x, y, r in puddles]
    if ROUGH:
        heightfield_zone(c, rng, "grass", 2.0, 0.0, 4.0, 6.0, 0.035, 0.9, "0.55 0.010 0.001",
                         "0.03 1", "grass_mat", flat)
        heightfield_zone(c, rng, "dirt", 9.0, 0.0, 3.0, 6.0, 0.05, 0.6, "0.65 0.012 0.001",
                         "0.02 1", "dirt_mat", flat, ruts=True)
        heightfield_zone(c, rng, "gravel", 15.0, 0.0, 3.0, 6.0, 0.03, 0.4, "0.80 0.020 0.002",
                         "0.01 1", "dirt_mat", flat)
    for i, (x, y, r) in enumerate(puddles):
        c.xml.append(f'    <!-- puddle (rule 3.3), friction 0.25 -->\n'
                     f'    <geom name="puddle_{i}" type="cylinder" pos="{x} {y} 0.0015" size="{r} 0.0015" '
                     f'priority="1" friction="0.25 0.005 0.0005" rgba="0.25 0.45 0.75 0.7"/>')
        c.drivable.append(f"puddle_{i}: wet, friction 0.25")
    bark = "0.40 0.28 0.18 1"
    for i, (x, y, r) in enumerate([(4.5, -1.6, 0.20), (10.0, 0.6, 0.25), (6.5, -4.5, 0.18),
                                   (1.5, -4.0, 0.22), (12.5, -4.8, 0.2)]):
        c.cylinder(f"tree_{i}", x, y, r, h=2.5, rgba=bark)
    c.box("hedge", 9.0, 3.0, 0.4, 1.5, h=1.0, rgba="0.15 0.4 0.15 1")
    for i, (x, y, r) in enumerate([(13.0, 0.3, 0.35), (16.6, -1.2, 0.3), (12.6, 1.6, 0.25)]):
        c.cylinder(f"boulder_{i}", x, y, r, h=0.4, rgba="0.5 0.5 0.48 1")
    c.gate("P1", 7.0, -3.2, 0, 0.7, 0.85, "small detour between rocks (A.4)", 2, post_r=0.2)
    c.gate("P2", 16.6, 1.0, 90, 0.8, 0.6, "big detour (A.5)", 3)
    c.gate("P3", 9.0, 5.25, 0, 0.6, 0.15, "0.60 m gap between hedge and border (A.6)", 4, post_r=0.15)
    return c


def trek3():
    if ROUGH:
        title = "Trekking 3: ramps, bumps and a tunnel"
        desc = """Flat hall 17 x 9 m with uneven-floor features (rule 3.1): two speed
bumps (4.5 cm) across the whole hall, a raised deck (8 cm) with 10 deg
ramps, and a wall between markers 3 and 4 with a low tunnel
(0.80 m wide, roof at 0.65 m). Passages: P1 gate (x0.85), P2 over the
deck (x0.6), P3 through the tunnel (x0.15)."""
    else:
        title = "Trekking 3: tunnel (flat)"
        desc = """Flat hall 17 x 9 m (made with --rough: two speed bumps and a ramped
deck), and a wall between markers 3 and 4 with a low tunnel
(0.80 m wide, roof at 0.65 m). Passages: P1 gate (x0.85), P2 gate where
the deck was (x0.6), P3 through the tunnel (x0.15)."""
    c = Course("trek3", title, desc,
               [(-1.5, -4.5), (15.5, -4.5), (15.5, 4.5), (-1.5, 4.5)])
    c.marker(0.0, 0.0); c.marker(13.0, 2.5); c.marker(12.0, -2.5); c.marker(2.0, -2.5)
    if ROUGH:
        c.bump("bump_0", 3.3, -4.5, 4.5)
        c.bump("bump_1", 5.0, -4.5, 4.5)
        c.ramp_deck("deck", 7.5, 9.0, 3.3, 1.0, 0.08)
    c.box("box_a", 10.5, 0.8, 0.4, 0.4)
    # Wall x = 7 between markers 3 and 4 with a tunnel at y -3.9 .. -3.1.
    c.box("wall_low", 7.0, -4.25, 0.1, 0.25)
    c.box("wall_high", 7.0, -1.75, 0.1, 1.25)
    c.box("tunnel_left", 7.0, -3.05, 1.0, 0.05, h=0.65)
    c.box("tunnel_right", 7.0, -3.95, 1.0, 0.05, h=0.65)
    c.xml.append('    <!-- Tunnel roof at 0.65 m (the robot is at most 0.50 m tall). -->\n'
                 '    <geom name="tunnel_roof" type="box" pos="7.0 -3.5 0.67" size="1.0 0.5 0.02" '
                 'rgba="0.5 0.5 0.55 1"/>')
    c.drivable.append("tunnel: 0.80 m wide, roof at 0.65 m")
    c.gate("P1", 4.2, -0.6, 0, 0.9, 0.85, "small detour (A.4)", 2)
    if ROUGH:
        c.gate("P2", 8.25, 3.3, 0, 1.0, 0.6, "ramp: over the 8 cm deck (A.5)", 2, posts=False)
    else:
        c.gate("P2", 8.25, 3.3, 0, 1.0, 0.6, "big detour (A.5)", 2)
    c.gate("P3", 7.0, -3.5, 0, 0.8, 0.15, "tunnel 0.80 m, roof 0.65 m (A.6)", 4, posts=False)
    return c


def trek4():
    c = Course("trek4", "Trekking 4: moving obstacle",
               """Flat hall 18 x 10 m split by a wall at x = 6 with two openings: a
2.0 m lane where a moving obstacle (0.50 m wide, 0.80 m tall, up to
1 m/s, random) patrols, always leaving more than 0.60 m free (3.15),
and a fixed 0.70 m door far to the north. A second moving obstacle
wanders the open area between markers 2 and 3. Passages: P1 gate
(x0.85), P2 through the moving-obstacle lane (x0.5, rule 3.17).""",
               [(-1.5, -5.0), (16.5, -5.0), (16.5, 5.0), (-1.5, 5.0)])
    c.marker(0.0, 0.0); c.marker(14.0, -2.5); c.marker(14.0, 3.0); c.marker(3.0, 3.0)
    # Wall x = 6: y -5 .. -1.6 | lane -1.6 .. 0.4 | 0.4 .. 3.6 | door 3.6 .. 4.3 | 4.3 .. 5
    c.box("wall_south", 6.0, -3.3, 0.1, 1.7)
    c.box("wall_mid", 6.0, 2.0, 0.1, 1.6)
    c.box("wall_north", 6.0, 4.65, 0.1, 0.35)
    c.mover("mover_lane", 6.0, -0.6, [5.0, -1.35, 7.0, 0.15], speed=1.0)
    c.mover("mover_field", 11.5, 0.3, [10.0, -0.6, 15.5, 1.0], radius=0.3, speed=0.8)
    c.cylinder("column_a", 3.0, -1.5, 0.3, h=1.5, rgba="0.6 0.6 0.65 1")
    c.box("box_b", 9.5, -2.8, 0.5, 0.5)
    c.box("box_c", 8.5, 3.0, 0.3, 1.2)
    c.gate("P1", 9.5, -4.2, 0, 0.8, 0.85, "small detour (A.4)", 2)
    c.gate("P2", 6.0, -0.6, 0, 2.0, 0.5, "moving obstacle lane (rule 3.17)", 2, posts=False)
    return c


def trek5():
    c = Course("trek5", "Trekking 5: cluttered field, cones, wet floor",
               """Parallelogram arena (A.2) 19.5 x 12 m, leaning the other way, with
8 scattered boxes and columns, 50 cm cones on markers 2-4 (rule 3.5,
the robot may push them), a wet slippery floor (friction 0.3) on the
way from marker 1 to 2 and painted lines (rule 3.6). Passages: P1 gate
(x0.8), P2 far gate (x0.6), P3 0.60 m chicane (x0.15).""",
               [(-1.5, -6.0), (18.0, -6.0), (16.0, 6.0), (-3.5, 6.0)])
    mk = [(0.0, 0.0), (9.0, -4.0), (14.5, 1.0), (3.0, 4.0)]
    for i, (x, y) in enumerate(mk):
        c.marker(x, y, cone=i > 0)   # the robot starts on marker 1
    c.patch("wet_floor", 4.5, -2.0, 2.0, 1.2, "0.30 0.005 0.0005", "0.55 0.65 0.75 0.8",
            yaw=-0.42, note="wet floor (rule 3.3)")
    for i, (a, b) in enumerate([((-1.0, -5.5), (15.5, 5.5)), ((2.0, -5.5), (2.0, 5.5)),
                                ((-2.5, 2.0), (16.5, 2.0))]):
        c.paint_line(f"floor_line_{i}", *a, *b)
    # A.3: wall across the 3 -> 4 line.
    c.box("wall_34", 8.6, 2.8, 0.15, 1.3, yaw=-0.25)
    c.gate("P1", 6.0, 0.6, -20, 0.8, 0.8, "small detour (A.4)", 2)
    c.gate("P2", 16.2, -4.5, 90, 0.8, 0.6, "big detour (A.5)", 3)
    # P3: chicane, two staggered walls leaving a 0.60 m gap.
    c.box("chicane_a", 12.0, 4.0, 0.1, 1.05, h=0.5)
    c.box("chicane_b", 12.0, 5.9, 0.1, 0.25, h=0.5)
    c.gate("P3", 12.0, 5.35, 0, 0.6, 0.15, "0.60 m chicane gap (A.6)", 4, posts=False)
    fixed = list(c.obstacles)
    rng = np.random.default_rng(5)
    placed = 0
    while placed < 8:
        x, y = rng.uniform(-2.5, 17.0), rng.uniform(-5.5, 5.5)
        if inside_polygon_dist(c.arena, np.array(x), np.array(y)) < 0.8:
            continue
        if min(math.hypot(x - mx, y - my) for mx, my in mk) < 1.9:
            continue
        if any(math.hypot(x - (p["p1"][0] + p["p2"][0]) / 2, y - (p["p1"][1] + p["p2"][1]) / 2) < 1.5
               for p in c.passages):
            continue
        if any(float(dist_to_obstacle(o, np.array(x), np.array(y))) < 2.5 for o in c.obstacles):
            continue
        if rng.random() < 0.5:
            c.box(f"clutter_{placed}", x, y, rng.uniform(0.15, 0.45), rng.uniform(0.15, 0.45),
                  h=rng.uniform(0.3, 0.8), yaw=rng.uniform(0, math.pi), rgba="0.55 0.5 0.6 1")
        else:
            c.cylinder(f"clutter_{placed}", x, y, rng.uniform(0.1, 0.35), h=rng.uniform(0.3, 1.0),
                       rgba="0.45 0.6 0.55 1")
        placed += 1
    del fixed
    return c


def main():
    global ROUGH
    import argparse
    ap = argparse.ArgumentParser(description="Generate the Trekking test courses.")
    ap.add_argument("--rough", action="store_true",
                    help="uneven ground in trek2 (heightfields) and trek3 (bumps, ramped deck)")
    ROUGH = ap.parse_args().rough
    os.makedirs(os.path.join(MODELS, "trek"), exist_ok=True)
    ok = True
    for make in (trek1, trek2, trek3, trek4, trek5):
        course = make()
        errors = check(course)
        course.write()
        status = "ok" if not errors else "PROBLEMS"
        print(f"{course.name}: {len(course.obstacles)} obstacles, {len(course.passages)} passages, "
              f"{len(course.movers)} movers -> {status}")
        for e in errors:
            print("   ", e)
        ok = ok and not errors
    raise SystemExit(0 if ok else 1)


if __name__ == "__main__":
    main()
