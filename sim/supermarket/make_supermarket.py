"""Dress REACH's cell as a supermarket aisle, without changing anything REACH uses.

Run from the repo root:

    python3 sim/supermarket/make_supermarket.py

It reads machine-configs/mujoco.json (REACH's config) and writes
sim/supermarket/supermarket.json: the same config with only sim-world's
attributes changed. Everything added is a *fixed* prop (it never moves, and
`reset`, `set_prop_pose` and `park_props` leave it alone) or lighting, so the
3D SCENE tab shows it and no local scene file is needed.

Not changed (the script checks this and stops if it isn't so):
- shelf-low / shelf-mid / shelf-top boards (tops at 150 / 760 / 1520 mm,
  x 400..700 mm, y -400..400 mm), shelf-back, handover-table, every other
  component and service;
- the three target props (hot_sauce, spice_jar, protein_bar_box), their spawn
  poses, sizes, masses and colours;
- the floor (floor_texture).

Added to sim-world:
- decor products on REACH's three boards, only where |y| >= 200 mm (the items
  are shuffled within |y| <= 80 mm);
- two side bays (|y| 420..1200 mm) with boards at the same heights, a back
  panel, uprights and products;
- a header sign above the shelves, a back wall and a side wall;
- lighting: overhead store lights and a pale sky.

Decor colours stay clear of the items' hues (red, orange, purple), so
colour-based detection (src/models/vision.py) still works.
"""

import copy
import json
import random
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SRC = ROOT / "machine-configs" / "mujoco.json"
OUT = Path(__file__).with_name("supermarket.json")

rng = random.Random(11)

TOPS = [0.150, 0.760, 1.520]           # REACH's board tops (m)
BOARD_T = 0.02
FRONT_X, BACK_X = 0.40, 0.70           # REACH's board depth
CLEAR_Y = 0.200                        # no decor inside |y| < 200 mm
CENTRE_HALF_W = 0.40                   # REACH's boards span y -0.4..0.4
BAY_Y = (0.42, 1.20)                   # side bays
SHELF_COLOR = [0.55, 0.4, 0.28]        # REACH's board colour
FRAME_COLOR = [0.34, 0.33, 0.32]       # bay back panels and uprights: neutral grey.
# (REACH's brown [0.45, 0.32, 0.22] seen side-on falls inside the spice jar's orange
# hue band, and vision picked an upright instead of the jar.)

# Greens, teals, blues, pale yellow, white and cream: far from red (hot_sauce),
# orange (spice_jar) and purple (protein_bar_box).
SAFE = [
    [0.20, 0.62, 0.30], [0.35, 0.75, 0.35], [0.10, 0.45, 0.25],
    [0.10, 0.60, 0.62], [0.20, 0.72, 0.70],
    [0.15, 0.40, 0.80], [0.25, 0.55, 0.90], [0.10, 0.25, 0.60],
    [0.95, 0.90, 0.25], [0.98, 0.92, 0.45],
    [0.95, 0.95, 0.95], [0.92, 0.88, 0.78], [0.85, 0.90, 0.92],
]

props = []


def cube(name, centre, dims, color):
    props.append({"name": name, "type": "cube", "fixed": True, "size": 1,
                  "scale": [round(d, 4) for d in dims],
                  "position": [round(c, 4) for c in centre],
                  "color": color, "mass": 0.1})


def cylinder(name, centre, diameter, height, color):
    props.append({"name": name, "type": "cylinder", "fixed": True, "size": round(diameter, 4),
                  "scale": [1, 1, round(height / diameter, 4)],
                  "position": [round(c, 4) for c in centre],
                  "color": color, "mass": 0.1})


def stock(tag, y_from, y_to, shelf):
    """Fill one board between y_from and y_to (y_from < y_to) with products."""
    top = TOPS[shelf]
    room = (TOPS[shelf + 1] - BOARD_T - top - 0.06) if shelf + 1 < len(TOPS) else 0.28
    y, n = y_from + 0.005, 0
    while True:
        if rng.random() < 0.55:                       # a box, front to back
            wy = rng.uniform(0.06, 0.11)
            if y + wy > y_to - 0.005:
                break
            h = min(rng.uniform(0.14, 0.32), room)
            dx = rng.uniform(0.18, 0.26)
            cube(f"decor_{tag}_{n}", (FRONT_X + 0.02 + dx / 2, y + wy / 2, top + h / 2 + 0.0005),
                 (dx, wy, h), rng.choice(SAFE))
            y += wy + 0.008
        else:                                         # a row of two bottles/cans
            d = rng.uniform(0.05, 0.08)
            if y + d > y_to - 0.005:
                break
            h = min(rng.uniform(0.10, 0.26), room)
            col = rng.choice(SAFE)
            for row in range(2):
                cylinder(f"decor_{tag}_{n}_{row}", (FRONT_X + 0.02 + d / 2 + row * (d + 0.01), y + d / 2,
                                                    top + h / 2 + 0.0005), d, h, col)
            y += d + 0.008
        n += 1


# Products on REACH's own boards, outside |y| < 200 mm.
for shelf in range(3):
    stock(f"s{shelf}_L", CLEAR_Y, CENTRE_HALF_W, shelf)
    stock(f"s{shelf}_R", -CENTRE_HALF_W, -CLEAR_Y, shelf)

# Side bays: same board heights and depth, their own back panel and uprights.
for side, sign in (("L", 1), ("R", -1)):
    y0, y1 = BAY_Y
    yc, wy = sign * (y0 + y1) / 2, y1 - y0
    for shelf, top in enumerate(TOPS):
        cube(f"bay{side}_board{shelf}", (0.55, yc, top - BOARD_T / 2), (0.30, wy, BOARD_T), SHELF_COLOR)
        lo, hi = sorted((sign * y0, sign * y1))
        stock(f"bay{side}{shelf}", lo, hi, shelf)
    cube(f"bay{side}_back", (0.71, yc, 0.80), (0.02, wy, 1.60), FRAME_COLOR)
    for k, yy in enumerate((y0 - 0.01, y1 + 0.01)):
        cube(f"bay{side}_upright{k}", (0.55, sign * yy, 0.80), (0.31, 0.02, 1.60), FRAME_COLOR)
    cube(f"bay{side}_plinth", (0.55, yc, (TOPS[0] - BOARD_T) / 2), (0.30, wy, TOPS[0] - BOARD_T), [0.30, 0.32, 0.36])

# Header sign above the whole gondola, store walls.
cube("decor_header", (0.715, 0, 1.78), (0.025, 2.44, 0.18), [0.12, 0.50, 0.32])
cube("decor_wall_back", (1.30, 0, 1.50), (0.10, 6.0, 3.0), [0.97, 0.96, 0.93])
cube("decor_wall_back_band", (1.245, 0, 2.20), (0.01, 6.0, 0.20), [0.12, 0.50, 0.32])
cube("decor_wall_side", (-1.0, -2.6, 1.50), (4.6, 0.10, 3.0), [0.97, 0.96, 0.93])

LIGHTING = {
    "lights": [
        {"type": "directional", "position": [0.2, 0, 3.0], "direction": [0.25, 0.1, -1],
         "color": [0.75, 0.75, 0.72], "shadows": True},
        {"type": "spot", "position": [-0.3, -1.0, 2.8], "direction": [0.4, 0.3, -1],
         "color": [0.45, 0.45, 0.43], "cutoff_deg": 80, "shadows": False},
        {"type": "spot", "position": [-0.3, 1.0, 2.8], "direction": [0.4, -0.3, -1],
         "color": [0.45, 0.45, 0.43], "cutoff_deg": 80, "shadows": False},
    ],
    "headlight": 0.7,
    "skybox": [[0.93, 0.95, 0.98], [0.80, 0.84, 0.90]],
}

FUNCTIONAL = ("shelf-low", "shelf-mid", "shelf-top", "shelf-back", "handover-table")
TARGETS = ("hot_sauce", "spice_jar", "protein_bar_box")


def main():
    base = json.loads(SRC.read_text())
    cfg = copy.deepcopy(base)
    world = next(c for c in cfg["components"] if c["name"] == "sim-world")
    names = {p["name"] for p in world["attributes"]["props"]}
    assert not names & {p["name"] for p in props}, "decor name clashes with a REACH prop"
    world["attributes"]["props"] = world["attributes"]["props"] + props
    world["attributes"]["lighting"] = LIGHTING

    # Checks: nothing functional changed.
    by_name = lambda c: {x["name"]: x for x in c["components"]}
    b, o = by_name(base), by_name(cfg)
    assert set(b) == set(o)
    for n in b:
        if n != "sim-world":
            assert b[n] == o[n], n
    for key in ("services", "modules", "packages", "fragments"):
        assert base.get(key) == cfg.get(key), key
    tops = {n: (b[n]["frame"]["translation"]["z"]) for n in ("shelf-low", "shelf-mid", "shelf-top")}
    assert tops == {"shelf-low": 150, "shelf-mid": 760, "shelf-top": 1520}, tops
    base_props = {p["name"]: p for p in b["sim-world"]["attributes"]["props"]}
    out_props = {p["name"]: p for p in o["sim-world"]["attributes"]["props"]}
    for t in TARGETS:
        assert base_props[t] == out_props[t], t
    assert b["sim-world"]["attributes"].get("floor_texture") == o["sim-world"]["attributes"].get("floor_texture")
    for p in props:
        assert p["fixed"] is True
        half_y = (p["scale"][1] if p["type"] == "cube" else p["size"]) / 2
        if p["name"].startswith("decor_s"):
            assert abs(p["position"][1]) - half_y >= CLEAR_Y - 1e-9, p["name"]

    OUT.write_text(json.dumps(cfg, indent=2) + "\n")
    print(f"wrote {OUT.relative_to(ROOT)}: {len(props)} fixed decor props "
          f"({sum(p['name'].startswith('decor_s') for p in props)} on REACH's boards), lighting; "
          f"checked {', '.join(FUNCTIONAL)} and {', '.join(TARGETS)} unchanged")


if __name__ == "__main__":
    main()
