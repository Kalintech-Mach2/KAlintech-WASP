"""OCELLUS 2 head + NECK turret: parametric CAD (CadQuery). Units: mm.

Frame: z up = NECK pan axis. The head spins about a horizontal axis (x) at height ZAX, so the beam
sweeps a vertical circle, and NECK pans that circle about z (matches ocellus/geometry.py).
Rotor local frame at spin angle 0: beam +y, baseline along z (laser +z, lens -z).

Every number you may need to change after measuring the real parts is in PARAMS below.
"""
import math
import cadquery as cq

# ----------------------------------------------------------------------------- PARAMS
BASELINE = 80.0          # lens axis to laser axis (sets range accuracy, keep 80)
ROT_W, ROT_D, ROT_L = 28.0, 24.0, 100.0   # rotor: along axis (x), depth (y), length along baseline (z)
LENS_BORE = 11.7         # M12x0.5 lens self-taps into this (go 11.6 if loose, 11.8 if too tight)
LENS_TRAVEL_BACK = -4.0  # lens bore runs from here to the front face (16 mm of focus travel)
LASER_D = 6.15           # MZLASER module is 6 x 10.5 mm
LASER_DEPTH = 11.5
SENSOR_SHIFT = -3.75     # TSL1401 centre vs lens axis: puts "infinity" near pixel 5 (p_inf ~ 5)
BOARD = (14.0, 20.0)     # sensor carrier board (x, z): perfboard offcut with the TSL1401CL
BOARD_SHELF_Y = -7.0     # front face of the board sits here; chip face ends ~ -5.8 = sensor plane
SR_BORE = 12.6           # slip ring capsule (12.5 mm): snug, locked by an M3 screw from the top
SR_FLANGE = (26.0, 1.6)  # flange recess dia, depth on the left arm's outer face (measure!)
SR_COUPLER_BORE = 7.0    # rotor hub bore that grips the slip ring's spinning end (measure!)
GEAR_M, GEAR_Z, GEAR_W = 1.0, 24, 6.0     # rotor gear and N20 pinion: 1:1, 24 mm centres
N20_XSEC = (12.2, 10.2)  # N20 gearbox cross-section (y, z)
N20_LEN = 24.0
SHAFT_D = 8.0            # printed rotor shaft
BUSH_D = 8.35           # printed plain bushing in the right arm (no bearings): 8.3 snug, 8.4 free
MAGNET = (6.2, 2.6)      # AS5600 diametric magnet pocket (dia, depth)
B6806 = (42.1, 7.0)      # NECK bearing 30x42x7
PULLEY_SMALL_PD = 40 / math.pi       # GT2 20T on the NEMA 17
PULLEY_BIG_T = 60                    # printed GT2 60T on the pan hub (firmware: 20T -> 60T)
BELT_LEN = 180.0
NEMA = 42.3
CLEAR = 0.2

# derived heights
Z_PLATE_TOP = 5.0
Z_BOSS_TOP = 12.0
Z_DISC = (20.5, 24.5)
Z_YOKE = (24.5, 28.5)
ROT_SWEEP_R = math.hypot(ROT_D / 2, ROT_L / 2)            # ~51.4
ZAX = Z_YOKE[1] + ROT_SWEEP_R + 4.6                       # spin axis height (~84.5)
GEAR_CD = GEAR_M * GEAR_Z                                 # 24 mm


def belt_centre_distance(L, d1, d2):
    # L = 2C + pi(d1+d2)/2 + (d2-d1)^2/(4C)  ->  quadratic in C
    a, b, c = 2.0, -(L - math.pi * (d1 + d2) / 2), (d2 - d1) ** 2 / 4
    return (-b + math.sqrt(b * b - 4 * a * c)) / (2 * a)


PULLEY_BIG_PD = PULLEY_BIG_T * 2 / math.pi
NEMA_X = -belt_centre_distance(BELT_LEN, PULLEY_SMALL_PD, PULLEY_BIG_PD)   # ~ -48.3


# ----------------------------------------------------------------------------- helpers
def involute_gear(m, z, width, backlash=0.08):
    """Spur gear outline (20 deg) extruded along +Z from z=0, centred on the origin."""
    pa = math.radians(20)
    rp, ra, rf = m * z / 2, m * z / 2 + m, m * z / 2 - 1.25 * m
    rb = rp * math.cos(pa)
    inv = lambda a: math.tan(a) - a
    half = math.pi / (2 * z) - backlash / (2 * rp) + inv(pa)
    pts = []
    for i in range(z):
        c = 2 * math.pi * i / z
        r0 = max(rb, rf)
        flank = [r0 + (ra - r0) * k / 8 for k in range(9)]
        th = lambda r: half - inv(math.acos(min(1, rb / r)))
        left = [(r, c - th(r)) for r in flank]
        right = [(r, c + th(r)) for r in reversed(flank)]
        seq = [(rf, c - th(r0))] + left + right + [(rf, c + th(r0))]
        pts += [(r * math.cos(a), r * math.sin(a)) for r, a in seq]
    return cq.Workplane("XY").polyline(pts).close().extrude(width)


def gt2_pulley(teeth, width):
    pd = teeth * 2 / math.pi
    od = pd - 0.508
    body = cq.Workplane("XY").circle(od / 2).extrude(width)
    groove_r, groove_c = 0.6, od / 2 + 0.15
    cutter = None
    for i in range(teeth):
        a = 2 * math.pi * i / teeth
        g = cq.Workplane("XY").center(groove_c * math.cos(a), groove_c * math.sin(a)).circle(groove_r).extrude(width)
        cutter = g if cutter is None else cutter.union(g)
    return body.cut(cutter)


def cyl_x(d, x0, x1, y=0.0, z=0.0):
    return cq.Workplane("YZ").workplane(offset=x0).center(y, z).circle(d / 2).extrude(x1 - x0)


def cyl_y(d, y0, y1, x=0.0, z=0.0):
    return cq.Workplane("XZ").workplane(offset=-y0).center(x, z).circle(d / 2).extrude(-(y1 - y0))


def cyl_z(d, z0, z1, x=0.0, y=0.0):
    return cq.Workplane("XY").workplane(offset=z0).center(x, y).circle(d / 2).extrude(z1 - z0)


def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0).translate(((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2))


# ----------------------------------------------------------------------------- rotor (local, axis = x)
LENS_Z, LASER_Z = -BASELINE / 2, BASELINE / 2
SENSOR_Z = LENS_Z + SENSOR_SHIFT


def rotor_body():
    hw, hd, hl = ROT_W / 2, ROT_D / 2, ROT_L / 2
    b = cq.Workplane("XY").box(ROT_W, ROT_D, ROT_L).edges("|X").fillet(9).edges("|Z").fillet(2)
    # lens: self-tapping M12 bore, focus by screwing, M3 lock screw from the side
    b = b.cut(cyl_y(LENS_BORE, LENS_TRAVEL_BACK, hd + 1, z=LENS_Z))
    b = b.cut(cyl_x(2.6, 0, hw + 1, y=hd - 5, z=LENS_Z))
    # light chamber down to the sensor, then the chip window and the board pocket (open at the back)
    b = b.cut(box(-2.5, 2.5, BOARD_SHELF_Y, LENS_TRAVEL_BACK + 0.01, SENSOR_Z - 5.4, SENSOR_Z + 5.4))
    b = b.cut(box(-BOARD[0] / 2 - CLEAR, BOARD[0] / 2 + CLEAR, -hd - 1, BOARD_SHELF_Y,
                  SENSOR_Z - BOARD[1] / 2 - CLEAR, SENSOR_Z + BOARD[1] / 2 + CLEAR))
    # laser bore + M3 clamp screw
    b = b.cut(cyl_y(LASER_D, hd - LASER_DEPTH, hd + 1, z=LASER_Z))
    b = b.cut(cyl_x(2.6, 0, hw + 1, y=hd - 5, z=LASER_Z))
    # back lid recess and wire grooves to the axis, then a hole along -x into the hub
    b = b.cut(box(-hw + 2, hw - 2, -hd - 1, -hd + 2, -hl + 9, hl - 9))
    b = b.cut(box(-2.2, 2.2, -hd + 1.9, -hd + 4.5, 0, LASER_Z))
    b = b.cut(cyl_y(5, -hd + 2, 0))
    b = b.cut(cyl_x(5, -hw - 7, 0.01))
    for x in (-8, 8):
        for z in (-28, 28):
            b = b.cut(cyl_y(2.5, -hd + 1.9, -hd + 10, x=x, z=z))
    # counterweight pocket on the light (laser) side: fill with M3 nuts until it balances
    b = b.cut(box(-6, 6, -4, 6, 20, 30))
    # left hub (slip ring coupler)
    b = b.union(cyl_x(16, -hw - 6, -hw + 0.5)).cut(cyl_x(SR_COUPLER_BORE, -hw - 6.1, -hw + 0.4))
    b = b.cut(cyl_z(2.6, 0, 9, x=-hw - 3))          # M3 grub screw onto the slip ring tube
    # right side: spacer, 24T gear, 8 mm shaft with the AS5600 magnet in its tip
    b = b.union(cyl_x(14, hw - 0.5, hw + 0.5))
    gear = involute_gear(GEAR_M, GEAR_Z, GEAR_W).rotate((0, 0, 0), (0, 1, 0), 90).translate((hw + 0.5, 0, 0))
    b = b.union(gear)
    shaft_end = ARM_R_X[1] + 1.5
    b = b.union(cyl_x(SHAFT_D, hw + 0.5 + GEAR_W - 0.1, shaft_end))
    b = b.cut(cyl_x(MAGNET[0], shaft_end - MAGNET[1], shaft_end + 0.1))
    return b


def rotor_lid():
    hw, hd, hl = ROT_W / 2, ROT_D / 2, ROT_L / 2
    lid = box(-hw + 2 + CLEAR, hw - 2 - CLEAR, -hd, -hd + 2, -hl + 9 + CLEAR, hl - 9 - CLEAR)
    for x in (-8, 8):
        for z in (-28, 28):
            lid = lid.cut(cyl_y(3.4, -hd - 1, -hd + 3, x=x, z=z))
    return lid


def n20_pinion():
    g = involute_gear(GEAR_M, GEAR_Z, GEAR_W)
    d_bore = cq.Workplane("XY").circle(1.55).extrude(GEAR_W).cut(box(1.0, 2, -2, 2, -1, GEAR_W + 1))
    return g.cut(d_bore).union(cyl_z(9, 0, 1.0)).cut(d_bore)   # small boss, D-shaft bore (3 mm, 2.5 flat)


# ----------------------------------------------------------------------------- yoke (global coords)
ARM_L_X = (-30.0, -21.0)
ARM_R_X = (ROT_W / 2 + 0.5 + GEAR_W + 1.0, ROT_W / 2 + 0.5 + GEAR_W + 1.0 + 16.0)   # 22, 38
ARM_HALF_Y = 18.0
MOTOR_Z = ZAX - GEAR_CD


def arm_profile(x0, x1):
    a = box(x0, x1, -ARM_HALF_Y, ARM_HALF_Y, Z_YOKE[1], ZAX)
    return a.union(cyl_x(2 * ARM_HALF_Y, x0, x1, z=ZAX))


def arm_screws(a, x0, x1):
    xm = (x0 + x1) / 2
    for y in (-12, 12):
        a = a.cut(cyl_z(2.6, Z_YOKE[1] - 0.1, Z_YOKE[1] + 13, x=xm, y=y))  # M3x16 self-taps in
    return a


def arm_left():
    x0, x1 = ARM_L_X
    a = arm_profile(x0, x1)
    a = a.cut(cyl_x(SR_BORE, x0 - 1, x1 + 1, z=ZAX))
    a = a.cut(cyl_x(SR_FLANGE[0], x0 - 0.1, x0 + SR_FLANGE[1], z=ZAX))
    a = a.cut(cyl_z(2.6, ZAX, ZAX + ARM_HALF_Y + 1, x=(x0 + x1) / 2))      # M3 screw clamps the slip ring
    a = a.cut(box(x0 - 1, x0 + 2.5, -3, 3, Z_YOKE[1] - 1, ZAX - 8))     # cable channel down the outside
    return arm_screws(a, x0, x1)


def arm_right():
    x0, x1 = ARM_R_X
    a = arm_profile(x0, x1)
    a = a.cut(cyl_x(BUSH_D, x0 - 1, x1 + 1, z=ZAX))                       # 16 mm plain bushing, grease it
    a = a.cut(cyl_z(2.0, ZAX, ZAX + ARM_HALF_Y + 1, x=(x0 + x1) / 2))     # oil hole from the top
    a = a.cut(box(x0 - 1, x1 + 1, -N20_XSEC[0] / 2, N20_XSEC[0] / 2, MOTOR_Z - N20_XSEC[1] / 2, MOTOR_Z + N20_XSEC[1] / 2))
    a = a.cut(cyl_z(2.6, MOTOR_Z + N20_XSEC[1] / 2 - 0.5, MOTOR_Z + 12, x=(x0 + x1) / 2))   # M3 clamp onto the N20
    for y in (-15, 15):
        a = a.cut(cyl_x(2.6, x1 - 8, x1 + 0.1, y=y, z=ZAX))    # AS5600 holder screws
    return arm_screws(a, x0, x1)


def as5600_holder():
    x1 = ARM_R_X[1]
    plate_x = (x1 + 6.5, x1 + 8.5)
    p = box(plate_x[0], plate_x[1], -19, 19, ZAX - 13, ZAX + 13)
    for y in (-15, 15):
        p = p.union(cyl_x(6, x1, plate_x[0] + 0.1, y=y, z=ZAX)).cut(cyl_x(3.4, x1 - 1, plate_x[1] + 1, y=y, z=ZAX))
    # board (~23 mm square) is taped or screwed on the inside face, chip facing the magnet (~2 mm gap)
    p = p.cut(box(plate_x[0] - 0.1, plate_x[1] + 0.1, -4, 4, ZAX + 5, ZAX + 11))   # wire slot
    return p


def yoke_base():
    y = box(ARM_L_X[0] - 2, ARM_R_X[1] + 2, -ARM_HALF_Y, ARM_HALF_Y, *Z_YOKE).edges("|Z").fillet(4)
    y = y.cut(cyl_z(18, Z_YOKE[0] - 1, Z_YOKE[1] + 1))
    for x in ((ARM_L_X[0] + ARM_L_X[1]) / 2, (ARM_R_X[0] + ARM_R_X[1]) / 2):
        for yy in (-12, 12):
            y = y.cut(cyl_z(3.4, Z_YOKE[0] - 1, Z_YOKE[1] + 1, x=x, y=yy))
    for x in (-10, 10):
        for yy in (-10, 10):
            y = y.cut(cyl_z(3.4, Z_YOKE[0] - 1, Z_YOKE[1] + 1, x=x, y=yy))
            y = y.cut(cyl_z(6.2, Z_YOKE[1] - 2, Z_YOKE[1] + 1, x=x, y=yy))     # counterbore
    return y


# ----------------------------------------------------------------------------- NECK
def neck_base():
    p = box(NEMA_X - 27, 47, -29, 29, 0, Z_PLATE_TOP).edges("|Z").fillet(6)
    p = p.union(cyl_z(50, 0, Z_BOSS_TOP))
    p = p.cut(cyl_z(B6806[0], Z_PLATE_TOP, Z_BOSS_TOP + 0.1)).cut(cyl_z(37, -1, Z_PLATE_TOP + 0.1))
    # NEMA 17 under the plate: pilot + 4 screws, all slotted +-3 mm to tension the belt
    slot = lambda w, cx, cy: cq.Workplane("XY").center(cx, cy).slot2D(w + 6, w).extrude(Z_PLATE_TOP + 2).translate((0, 0, -1))
    p = p.cut(slot(23, NEMA_X, 0))
    for dx in (-15.5, 15.5):
        for dy in (-15.5, 15.5):
            p = p.cut(slot(3.4, NEMA_X + dx, dy))
    # drone / bench mounting
    for x in (NEMA_X - 21, 41):
        for y in (-23, 23):
            p = p.cut(cyl_z(3.4, -1, Z_PLATE_TOP + 1, x=x, y=y))
    # home switch block (KW12: 2x M2 holes 9.5 mm apart, lever towards the pan axis)
    p = p.union(box(36, 46, -11, 11, Z_PLATE_TOP, 17))
    for y in (-4.75, 4.75):   # KW12 presses onto these pegs (+ a drop of superglue)
        p = p.union(cyl_x(2.1, 33, 36.1, y=y, z=12))
    return p


def neck_platform():
    hub = cyl_z(B6806[0] - 12.15, Z_PLATE_TOP, Z_BOSS_TOP + 0.5)          # 29.95 into the 30 mm bore
    shoulder = cyl_z(34, Z_BOSS_TOP, Z_BOSS_TOP + 0.5)
    flange_lo = cyl_z(42, 12.5, 13.5)
    pulley = gt2_pulley(PULLEY_BIG_T, 6).translate((0, 0, 13.5))
    flange_hi = cyl_z(42, 19.5, Z_DISC[0])
    disc = cyl_z(70, *Z_DISC)
    tab = box(28, 34, -2, 2, 14.5, Z_DISC[0] + 0.1)
    p = hub.union(shoulder).union(flange_lo).union(pulley).union(flange_hi).union(disc).union(tab)
    p = p.cut(cyl_z(20, -1, 40))
    for a in (0, 120, 240):
        x, y = 12.5 * math.cos(math.radians(a)), 12.5 * math.sin(math.radians(a))
        p = p.cut(cyl_z(2.6, Z_PLATE_TOP - 0.1, Z_PLATE_TOP + 8, x=x, y=y))
    for x in (-10, 10):
        for y in (-10, 10):
            p = p.cut(cyl_z(2.6, 13.0, Z_DISC[1] + 0.1, x=x, y=y))           # M3x16 self-taps into the pulley body
    return p


def neck_retainer():
    r = cyl_z(34, 1.0, Z_PLATE_TOP).cut(cyl_z(20, 0, 6))
    for a in (0, 120, 240):
        x, y = 12.5 * math.cos(math.radians(a)), 12.5 * math.sin(math.radians(a))
        r = r.cut(cyl_z(3.4, 0, 6, x=x, y=y))
    return r


# ----------------------------------------------------------------------------- bought parts (for the render only)
def bought_parts(spin_deg):
    parts = {}
    parts["N20 motor"] = box(ARM_R_X[0], ARM_R_X[0] + N20_LEN, -6, 6, MOTOR_Z - 5, MOTOR_Z + 5)
    parts["AS5600 board"] = box(ARM_R_X[1] + 4.9, ARM_R_X[1] + 6.5, -11.5, 11.5, ZAX - 11.5, ZAX + 11.5)
    parts["slip ring"] = cyl_x(12.5, ARM_L_X[0] - 2, ARM_L_X[1] + 1, z=ZAX).union(cyl_x(SR_FLANGE[0], ARM_L_X[0] - 1, ARM_L_X[0] + 0.5, z=ZAX))
    parts["6806 bearing"] = cyl_z(42, Z_PLATE_TOP, Z_BOSS_TOP).cut(cyl_z(30, 0, 20))
    parts["NEMA 17"] = box(NEMA_X - 21, NEMA_X + 21, -21, 21, -40, 0).union(cyl_z(5, 0, 21, x=NEMA_X))
    parts["GT2 20T pulley"] = cyl_z(12.2, 13.5, 19.5, x=NEMA_X).union(cyl_z(16, 7, 13.5, x=NEMA_X))
    lens = cyl_y(14, ROT_D / 2, ROT_D / 2 + 16, z=LENS_Z)
    laser = cyl_y(6, ROT_D / 2 - LASER_DEPTH + 1, ROT_D / 2 + 0.5, z=LASER_Z)
    parts["lens + laser"] = lens.union(laser).rotate((0, 0, 0), (1, 0, 0), spin_deg).translate((0, 0, ZAX))
    return parts


def build(spin_deg=0.0):
    rot = lambda w: w.rotate((0, 0, 0), (1, 0, 0), spin_deg).translate((0, 0, ZAX))
    printed = {
        "rotor_body": rot(rotor_body()),
        "rotor_lid": rot(rotor_lid()),
        "n20_pinion_24T": n20_pinion().rotate((0, 0, 0), (0, 1, 0), 90).translate((ROT_W / 2 + 0.5, 0, MOTOR_Z)),
        "arm_left": arm_left(),
        "arm_right": arm_right(),
        "as5600_holder": as5600_holder(),
        "yoke_base": yoke_base(),
        "neck_platform_60T": neck_platform(),
        "neck_retainer": neck_retainer(),
        "neck_base": neck_base(),
    }
    return printed, bought_parts(spin_deg)


if __name__ == "__main__":
    print(f"spin axis height ZAX = {ZAX:.1f} mm, NEMA centre distance = {-NEMA_X:.2f} mm, rotor sweep r = {ROT_SWEEP_R:.1f}")
