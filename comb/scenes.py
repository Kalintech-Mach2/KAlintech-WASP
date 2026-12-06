"""Build scenes from JSON files: walls with doors/windows, a furniture library, and .obj models.

A scene file (scenes/*.json) looks like:

{
  "name": "My house",
  "device": [0, 0, 1.05],                     # where COMB sits (x, y, z) in metres
  "truth": {"width": 6, "length": 7, "height": 2.5},   # optional, for scoring
  "objects": [
    {"type": "box", "name": "floor", "lo": [-6,-2,-0.1], "hi": [9,12,0], "material": "wood_floor"},
    {"type": "wall", "from": [3,-0.5], "to": [-3,-0.5], "height": 2.5,   # room on your right
         "openings": [{"at": 1.0, "width": 0.9, "bottom": 0, "top": 2.05},             # door
                      {"at": 3.0, "width": 1.2, "bottom": 0.9, "top": 2.1, "glass": true}]},  # window
    {"type": "item", "item": "sofa", "at": [0, 6], "rot": 180},
    {"type": "cylinder", "center": [1, 2], "z": [0, 0.7], "radius": 0.3, "material": "wood"},
    {"type": "obj", "path": "models/chair.obj", "units": "mm", "at": [2, 3, 0], "rot": 90}
  ]
}

Items face +y when rot = 0 (their "front" points away from the back wall they'd sit against).
"""
import json
import math
import os
import numpy as np

from .geometry import Obj, Scene, box_tris, cylinder_tris, transform, load_obj

ROOT = os.path.dirname(os.path.abspath(__file__))                 # comb/ (scenes and models live here)
SCENE_DIR = os.path.join(ROOT, "scenes")


# ---------------------------------------------------------------- furniture library
# Each returns a list of (tris, material) in the item's own frame: footprint centred on
# x = 0, back edge at y = 0, front towards +y, floor at z = 0.
def _b(lo, hi, m):
    return (box_tris(lo, hi), m)


def _c(x, y, z0, z1, r, m, n=16):
    return (cylinder_tris(x, y, z0, z1, r, n), m)


def sofa(w=2.4, d=0.85, m="fabric_dark"):
    h = w / 2
    return [_b((-h, 0, 0.08), (h, d, 0.45), m), _b((-h, 0, 0.45), (h, 0.22, 0.88), m),
            _b((-h, 0.22, 0.45), (-h + 0.2, d, 0.65), m), _b((h - 0.2, 0.22, 0.45), (h, d, 0.65), m),
            _b((-h + 0.05, 0.05, 0), (-h + 0.12, 0.12, 0.08), "dark_wood"),
            _b((h - 0.12, 0.05, 0), (h - 0.05, 0.12, 0.08), "dark_wood"),
            _b((-h + 0.05, d - 0.12, 0), (-h + 0.12, d - 0.05, 0.08), "dark_wood"),
            _b((h - 0.12, d - 0.12, 0), (h - 0.05, d - 0.05, 0.08), "dark_wood")]


def armchair(w=0.85, d=0.85, m="fabric"):
    return sofa(w, d, m)


def table(w=1.2, d=0.6, h=0.42, m="wood", leg=0.025):
    x, y = w / 2 - 0.06, d - 0.06
    parts = [_b((-w / 2, 0, h - 0.04), (w / 2, d, h), m)]
    for px, py in [(-x, 0.06), (x, 0.06), (-x, y), (x, y)]:
        parts.append(_c(px, py, 0, h - 0.04, leg, m, 10))
    return parts


def chair(m="wood"):
    parts = [_b((-0.22, 0, 0.44), (0.22, 0.42, 0.47), m), _b((-0.22, 0, 0.47), (0.22, 0.03, 0.92), m)]
    for px, py in [(-0.19, 0.03), (0.19, 0.03), (-0.19, 0.39), (0.19, 0.39)]:
        parts.append(_c(px, py, 0, 0.44, 0.017, m, 8))
    return parts


def bookshelf(w=1.0, d=0.32, h=2.0, shelves=5, m="wood"):
    t = 0.02
    parts = [_b((-w / 2, 0, 0), (w / 2, t, h), m), _b((-w / 2, 0, 0), (-w / 2 + t, d, h), m),
             _b((w / 2 - t, 0, 0), (w / 2, d, h), m), _b((-w / 2, 0, h - t), (w / 2, d, h), m)]
    for i in range(shelves):
        z = i * (h - t) / shelves
        parts.append(_b((-w / 2, 0, z), (w / 2, d, z + t), m))
        # a few "books" so shelves aren't empty
        for j, bw in enumerate((0.18, 0.12, 0.22)):
            x0 = -w / 2 + 0.05 + j * 0.28
            parts.append(_b((x0, 0.04, z + t), (x0 + bw, d - 0.06, z + t + 0.22 + 0.03 * j), "fabric"))
    return parts


def tv_unit(w=2.0, d=0.42, m="dark_wood"):
    return [_b((-w / 2, 0, 0), (w / 2, d, 0.5), m),
            _b((-0.65, 0.12, 0.5), (0.65, 0.18, 1.25), "black_glass"),
            _b((-0.1, 0.1, 0.5), (0.1, 0.25, 0.55), "metal")]


def plant(m="plant"):
    return [_c(0, 0.2, 0, 0.4, 0.2, "brick", 14), _c(0, 0.2, 0.4, 1.0, 0.33, m, 12),
            _c(0.05, 0.25, 1.0, 1.35, 0.2, m, 10)]


def floor_lamp():
    return [_c(0, 0.15, 0, 0.03, 0.15, "metal", 14), _c(0, 0.15, 0.03, 1.45, 0.015, "metal", 8),
            _c(0, 0.15, 1.40, 1.68, 0.2, "fabric", 16)]


def bed(w=1.5, d=2.0):
    return [_b((-w / 2, 0, 0.1), (w / 2, d, 0.55), "fabric"), _b((-w / 2, 0, 0), (w / 2, 0.08, 1.1), "wood"),
            _b((-w / 2 + 0.1, 0.12, 0.55), (-0.08, 0.55, 0.68), "fabric"),
            _b((0.08, 0.12, 0.55), (w / 2 - 0.1, 0.55, 0.68), "fabric")]


def desk(w=1.4, d=0.7):
    return [_b((-w / 2, 0, 0.72), (w / 2, d, 0.75), "wood"), _b((-w / 2, 0, 0), (-w / 2 + 0.4, d, 0.72), "wood"),
            _b((w / 2 - 0.03, 0, 0), (w / 2, d, 0.72), "wood"),
            _b((-0.3, 0.05, 0.75), (0.3, 0.09, 1.15), "black_glass")]


def wardrobe(w=1.2, d=0.6, h=2.1):
    return [_b((-w / 2, 0, 0), (w / 2, d, h), "white_paint")]


def stairs(n=8, w=1.2, run=0.25, rise=0.2, m="wood"):
    return [_b((-w / 2, i * run, 0), (w / 2, n * run, rise * (i + 1)), m) for i in range(n)]


def tree(h=4.0):
    return [_c(0, 0, 0, h * 0.5, 0.15, "dark_wood", 10), _c(0, 0, h * 0.4, h, 1.2, "plant", 14)]


def person():
    return [_c(0, 0, 0, 1.45, 0.2, "skin_cloth", 14), _c(0, 0, 1.45, 1.75, 0.11, "skin_cloth", 12)]


ITEMS = {"sofa": sofa, "armchair": armchair, "table": table, "chair": chair, "bookshelf": bookshelf,
         "tv_unit": tv_unit, "plant": plant, "floor_lamp": floor_lamp, "bed": bed, "desk": desk,
         "wardrobe": wardrobe, "stairs": stairs, "tree": tree, "person": person}


# ---------------------------------------------------------------- walls
def wall(frm, to, height=2.5, thickness=0.1, openings=(), material="white_paint", z0=0.0):
    """A straight wall from `frm` to `to` (x, y), with doors/windows cut in it.
    Rule: walk from `frm` to `to` with the room on your RIGHT - the line is the room-side face
    and the thickness goes out to your left. Each opening: at (m from `frm`), width, bottom,
    top, glass (bool)."""
    (x0, y0), (x1, y1) = frm, to
    L = math.hypot(x1 - x0, y1 - y0)
    ang = math.degrees(math.atan2(y1 - y0, x1 - x0))
    parts = []
    cuts = sorted(openings, key=lambda o: o["at"])
    pos = 0.0
    t = thickness
    for op in cuts:
        a, b = op["at"], op["at"] + op["width"]
        if a > pos:
            parts.append(_b((pos, 0, z0), (a, t, z0 + height), material))
        if op.get("bottom", 0) > 0:
            parts.append(_b((a, 0, z0), (b, t, z0 + op["bottom"]), material))
        if op.get("top", height) < height:
            parts.append(_b((a, 0, z0 + op["top"]), (b, t, z0 + height), material))
        if op.get("glass"):
            parts.append(_b((a, t / 2 - 0.004, z0 + op.get("bottom", 0)),
                            (b, t / 2 + 0.004, z0 + op.get("top", height)), "glass"))
        pos = max(pos, b)
    if pos < L:
        parts.append(_b((pos, 0, z0), (L, t, z0 + height), material))
    # the wall's inner face runs along the line from->to; thickness goes to its left
    return [(transform(tr, (x0, y0, 0), ang), m) for tr, m in parts]


# ---------------------------------------------------------------- loader
def build_objects(spec, base_dir=ROOT):
    out = []
    for i, o in enumerate(spec["objects"]):
        kind = o["type"]
        name = o.get("name", f"{kind}_{i}")
        mat = o.get("material", "white_paint")
        if kind == "box":
            out.append(Obj(name, box_tris(o["lo"], o["hi"]), mat))
        elif kind == "cylinder":
            out.append(Obj(name, cylinder_tris(*o["center"], *o["z"], o["radius"], o.get("segments", 20)), mat))
        elif kind == "wall":
            for j, (tr, m) in enumerate(wall(o["from"], o["to"], o.get("height", 2.5), o.get("thickness", 0.1),
                                             o.get("openings", ()), mat)):
                out.append(Obj(f"{name}.{j}", tr, m))
        elif kind == "item":
            parts = ITEMS[o["item"]](**o.get("size", {}))
            at = list(o["at"]) + [0.0] * (3 - len(o["at"]))
            for j, (tr, m) in enumerate(parts):
                m = o.get("material", m) if j == 0 and "material" in o else m
                out.append(Obj(f"{name}.{o['item']}.{j}", transform(tr, at, o.get("rot", 0), o.get("scale", 1.0)), m))
        elif kind == "obj":
            units = {"mm": 0.001, "cm": 0.01, "m": 1.0}[o.get("units", "mm")]
            tr = load_obj(os.path.join(base_dir, o["path"]), units, o.get("z_up", True))
            at = list(o["at"]) + [0.0] * (3 - len(o["at"]))
            out.append(Obj(name, transform(tr, at, o.get("rot", 0), o.get("scale", 1.0)), mat))
        else:
            raise ValueError(f"unknown object type {kind}")
    return out


def list_scenes():
    return sorted(f[:-5] for f in os.listdir(SCENE_DIR) if f.endswith(".json"))


def load_scene(name="house"):
    path = name if name.endswith(".json") else os.path.join(SCENE_DIR, name + ".json")
    with open(path) as f:
        spec = json.load(f)
    sc = Scene(build_objects(spec), spec.get("device", (0, 0, 1.05)), spec.get("name", name),
               spec.get("truth"))
    sc.actors_spec = spec.get("actors", {})
    return sc
