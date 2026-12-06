"""How each surface behaves for a laser.

refl  - how much light comes back (0 = black, 1 = white). Dark things are seen at shorter range.
kind  - diffuse: normal surface
        glass:   most light passes straight through; sometimes a faint return from the pane
        mirror:  the beam bounces off; the lidar doesn't know, so it plots a point *behind*
                 the mirror at the total path length (a "phantom" room)
        black:   absorbs most light; only patchy returns
"""
MATERIALS = {
    "white_paint": {"refl": 0.85, "kind": "diffuse"},
    "ceiling":     {"refl": 0.85, "kind": "diffuse"},
    "wood_floor":  {"refl": 0.50, "kind": "diffuse"},
    "wood":        {"refl": 0.55, "kind": "diffuse"},
    "dark_wood":   {"refl": 0.30, "kind": "diffuse"},
    "fabric":      {"refl": 0.40, "kind": "diffuse"},
    "fabric_dark": {"refl": 0.22, "kind": "diffuse"},
    "kitchen":     {"refl": 0.70, "kind": "diffuse"},
    "metal":       {"refl": 0.90, "kind": "diffuse"},
    "plant":       {"refl": 0.35, "kind": "diffuse"},
    "grass":       {"refl": 0.30, "kind": "diffuse"},
    "brick":       {"refl": 0.45, "kind": "diffuse"},
    "skin_cloth":  {"refl": 0.45, "kind": "diffuse"},
    "black_glass": {"refl": 0.04, "kind": "black"},
    "glass":       {"refl": 0.10, "kind": "glass", "return_prob": 0.08},
    "mirror":      {"refl": 0.95, "kind": "mirror"},
}
