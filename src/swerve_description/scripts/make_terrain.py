#!/usr/bin/env python3
"""Generates the rough-terrain world: models/scene_terrain.xml, its height
maps (models/terrain/*.png) and a rock texture (models/textures/rock.png).

Three 5 x 6 m zones one after another along +x, after a flat start pad:

  zone    x (m)      relief                      friction   contact
  grass   1 .. 6     gentle bumps, 0-5 cm         0.55      soft (solref 0.03)
  dirt    6 .. 11    ruts and bumps, 0-10 cm      0.65      medium (0.02)
  rock   11 .. 16    bumps 0-5 cm, small stones   0.90      hard (0.008)
                     (2-4 cm, drivable) and
                     boulders (20-35 cm, obstacles)

Friction is the tyre-ground friction of the pair: the terrain geoms have
contact priority, so their values are used instead of the tyre's (MuJoCo
otherwise takes the larger of the two). Edit ZONES and run again:

  python3 scripts/make_terrain.py   (from swerve_description)
"""
import os

import numpy as np
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
MODELS = os.path.join(HERE, "..", "models")
CELL = 0.05  # m per height-map sample

ZONES = [
    # name, center x, friction (slide, torsion, rolling), solref, relief (m),
    # feature size (m), extra: ruts
    dict(name="grass", cx=3.5, friction="0.55 0.010 0.0010", solref="0.03 1",
         amplitude=0.03, feature=0.8, ruts=False, material="grass_mat"),
    dict(name="dirt", cx=8.5, friction="0.65 0.012 0.0010", solref="0.02 1",
         amplitude=0.05, feature=0.6, ruts=True, material="dirt_mat"),
    dict(name="rock", cx=13.5, friction="0.90 0.020 0.0020", solref="0.008 1",
         amplitude=0.03, feature=0.4, ruts=False, material="rock_mat"),
]
HALF_X, HALF_Y = 2.5, 3.0   # each zone: 5 m long, 6 m wide
EDGE = 0.4                  # m, relief fades to flat at the zone border


def smooth_noise(rng, nx, ny, feature):
    """Random smooth surface in [-1, 1] with bumps about `feature` m wide."""
    k = max(1, int(round(feature / CELL)))
    coarse = rng.standard_normal((ny // k + 3, nx // k + 3))
    img = Image.fromarray(coarse.astype(np.float32), mode="F")
    img = img.resize((nx + 2 * k, ny + 2 * k), Image.BICUBIC)
    z = np.asarray(img)[k:k + ny, k:k + nx]
    return z / max(1e-9, np.abs(z).max())


def zone_heights(rng, zone):
    nx = int(2 * HALF_X / CELL) + 1
    ny = int(2 * HALF_Y / CELL) + 1
    z = zone["amplitude"] * smooth_noise(rng, nx, ny, zone["feature"])
    z += 0.2 * zone["amplitude"] * smooth_noise(rng, nx, ny, zone["feature"] / 4)
    if zone["ruts"]:
        # Two tyre ruts along x, 8 cm wide, 3 cm deep, wandering a little.
        x = np.linspace(-HALF_X, HALF_X, nx)
        y = np.linspace(-HALF_Y, HALF_Y, ny)[:, None]
        for y0 in (-0.8, 0.9):
            centre = y0 + 0.15 * np.sin(x / 0.9)
            z -= 0.03 * np.exp(-((y - centre) / 0.06) ** 2)
    # The flat floor plane (z = 0) is under every zone and collides too, so
    # the relief must not go below it: lift the lowest point to z = 0 and
    # fade to zero at the borders so zones and floor meet level.
    x = np.abs(np.linspace(-HALF_X, HALF_X, nx))
    y = np.abs(np.linspace(-HALF_Y, HALF_Y, ny))[:, None]
    fade = np.clip((HALF_X - x) / EDGE, 0, 1) * np.clip((HALF_Y - y) / EDGE, 0, 1)
    fade = fade * fade * (3 - 2 * fade)   # smooth ramp
    return (z - z.min()) * fade


def save_heightfield(name, z):
    """PNG height map; MuJoCo maps 0..255 to 0..size_z above base."""
    lo, hi = 0.0, float(z.max())
    img = np.round(z / hi * 255).astype(np.uint8)
    # MuJoCo reads image rows top (y max) to bottom (y min).
    Image.fromarray(img[::-1]).save(os.path.join(MODELS, "terrain", name + ".png"))
    return lo, hi


def rock_texture(rng):
    n = 512
    base = 0.0
    for f, a in ((8, 0.5), (32, 0.3), (128, 0.2)):
        c = rng.random((f, f)).astype(np.float32)
        base = base + a * np.asarray(Image.fromarray(c, mode="F").resize((n, n), Image.BICUBIC))
    g = np.clip(90 + 90 * (base - base.min()) / (base.max() - base.min()), 0, 255)
    rgb = np.stack([g * 0.98, g * 0.96, g * 0.92], axis=-1).astype(np.uint8)
    Image.fromarray(rgb).save(os.path.join(MODELS, "textures", "rock.png"))


def height_at(z, x, y):
    """Terrain height of a zone grid at zone-local (x, y)."""
    ny, nx = z.shape
    i = int(round((y + HALF_Y) / CELL)); j = int(round((x + HALF_X) / CELL))
    return float(z[min(max(i, 0), ny - 1), min(max(j, 0), nx - 1)])


def stones(rng, cx, z):
    """Small stones (drivable) and boulders (obstacles) on the rock zone,
    resting on (half sunk into) the terrain."""
    lines = []
    for i in range(45):
        x = cx + rng.uniform(-HALF_X + 0.5, HALF_X - 0.5)
        y = rng.uniform(-HALF_Y + 0.5, HALF_Y - 0.5)
        r = rng.uniform(0.04, 0.08)
        h = rng.uniform(0.02, 0.04)
        lines.append(
            f'    <geom name="stone_{i}" class="rock" type="ellipsoid" '
            f'pos="{x:.3f} {y:.3f} {height_at(z, x - cx, y):.3f}" '
            f'size="{r:.3f} {r * rng.uniform(0.6, 1.0):.3f} {h:.3f}" '
            f'euler="0 0 {rng.uniform(0, 3.14):.2f}"/>')
    for i, (x, y) in enumerate([(-1.2, 1.5), (0.3, -1.7), (1.3, 0.6), (-0.4, 0.2), (1.8, -2.2), (-1.8, -0.9)]):
        r = rng.uniform(0.20, 0.35)
        lines.append(
            f'    <geom name="boulder_{i}" class="rock" type="ellipsoid" '
            f'pos="{cx + x:.3f} {y:.3f} {height_at(z, x, y):.3f}" '
            f'size="{r:.3f} {r * rng.uniform(0.7, 1.0):.3f} {r * rng.uniform(0.6, 0.9):.3f}" '
            f'euler="0 0 {rng.uniform(0, 3.14):.2f}"/>')
    return "\n".join(lines)


def main():
    rng = np.random.default_rng(7)
    os.makedirs(os.path.join(MODELS, "terrain"), exist_ok=True)
    rock_texture(rng)
    assets, geoms, defaults, grids = [], [], [], {}
    for zone in ZONES:
        z = zone_heights(rng, zone)
        grids[zone["name"]] = z
        lo, hi = save_heightfield(zone["name"], z)
        # size: half x, half y, height range, depth below the lowest point.
        assets.append(
            f'    <hfield name="{zone["name"]}_hf" file="terrain/{zone["name"]}.png" '
            f'size="{HALF_X} {HALF_Y} {hi - lo:.4f} 0.05"/>')
        defaults.append(
            f'    <default class="{zone["name"]}">\n'
            f'      <geom priority="1" friction="{zone["friction"]}" solref="{zone["solref"]}"/>\n'
            f'    </default>')
        geoms.append(
            f'    <!-- {zone["name"]}: relief 0 .. {hi * 100:.1f} cm above the floor, '
            f'friction {zone["friction"].split()[0]} -->\n'
            f'    <geom name="{zone["name"]}_ground" class="{zone["name"]}" type="hfield" '
            f'hfield="{zone["name"]}_hf" pos="{zone["cx"]} 0 0" material="{zone["material"]}"/>')
    rock_cx = [zn["cx"] for zn in ZONES if zn["name"] == "rock"][0]
    xml = f'''<!-- Rough-terrain world (generated by scripts/make_terrain.py: edit that,
     not this file). Flat start pad at the origin, then grass (x 1-6 m),
     dirt (x 6-11 m) and rock (x 11-16 m), each 6 m wide, with different
     relief, friction and contact softness. -->
<mujoco model="swerve_scene_terrain">
  <include file="scene.xml"/>

  <asset>
    <texture name="rock_tex" type="2d" file="textures/rock.png"/>
    <material name="rock_mat" texture="rock_tex" texrepeat="0.5 0.5" texuniform="true"
              reflectance="0" rgba="1 1 1 1"/>
    <material name="stone_mat" texture="rock_tex" texrepeat="4 4" rgba="0.85 0.83 0.80 1"/>
{chr(10).join(assets)}
  </asset>

  <default>
{chr(10).join(defaults)}
  </default>

  <worldbody>
{chr(10).join(geoms)}
{stones(rng, rock_cx, grids['rock']).replace('class="rock" type="ellipsoid"', 'class="rock" type="ellipsoid" material="stone_mat"')}
  </worldbody>
</mujoco>
'''
    with open(os.path.join(MODELS, "scene_terrain.xml"), "w") as f:
        f.write(xml)
    print("wrote scene_terrain.xml, terrain/*.png, textures/rock.png")


if __name__ == "__main__":
    main()
