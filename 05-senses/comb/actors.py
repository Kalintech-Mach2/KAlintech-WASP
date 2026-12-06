"""Animated people and animals for the lidar to see.

Each actor is a simple articulated body (cylinders between joints, spheres for heads) posed
from a few joint angles, then rotated to face its heading and moved to its position.

Behaviours:
  human: walk (patrols a loop), stand (breathing, swaying, looking around), sit (on a seat,
         breathing, head turns, foot tapping), routine (walk -> sit -> stand, repeating)
  dog:   walk (trots a loop), sit (tail wagging, panting), lie (breathing), routine
Going to a new spot is done by walking there, so a body never teleports.

Frame: local +y is the direction the actor faces, z up, feet on the floor at z = 0.
"""
import math
import numpy as np

from .geometry import Obj, Scene, segment_tris, sphere_tris, transform

TAU = 2 * math.pi


def _rot_x(v, ang):
    """Swing a direction forward (+y) by ang radians in the y-z plane, starting from 'down'."""
    return np.array([v[0], math.sin(ang), -math.cos(ang)]) if v is None else v


def down_fwd(ang, side=0.0):
    """Unit vector pointing down, swung forward by ang (radians), with an optional sideways lean."""
    return np.array([math.sin(side), math.sin(ang) * math.cos(side), -math.cos(ang) * math.cos(side)])


# ---------------------------------------------------------------- behaviour core
class Actor:
    kind = "actor"
    speed = 1.0
    stride = 0.6

    def __init__(self, name, spots, action="routine"):
        self.name = name
        self.spots = spots                     # patrol loop + named poses from the scene file
        self.pos = np.array(spots["patrol"][0], float)
        self.heading = 0.0                     # degrees, 0 = facing +y, positive = turning left
        self.dist = 0.0                        # distance walked (drives the gait)
        self.t = 0.0
        self.wp = 1
        self.set_action(action)
        self.pose = "walk"
        self.moving = False

    def set_action(self, action):
        self.action = action
        self.routine_i = 0
        self.routine_t = self.t if hasattr(self, "t") else 0.0

    def _current(self):
        if self.action != "routine":
            return self.action
        steps = self.ROUTINE
        while True:
            act, dur = steps[self.routine_i % len(steps)]
            if self.t - self.routine_t < dur:
                return act
            self.routine_t += dur
            self.routine_i += 1

    def _go(self, target, dt):
        d = np.asarray(target, float) - self.pos
        dist = float(np.hypot(*d))
        if dist < 0.03:
            return True
        step = min(dist, self.speed * dt)
        self.pos = self.pos + d / dist * step
        self.dist += step
        want = math.degrees(math.atan2(-d[0], d[1]))
        err = (want - self.heading + 180) % 360 - 180
        self.heading = (self.heading + max(-360 * dt, min(360 * dt, err)) + 180) % 360 - 180
        self.moving = True
        return False

    def _turn_to(self, rot, dt):
        err = (rot - self.heading + 180) % 360 - 180
        self.heading = (self.heading + max(-200 * dt, min(200 * dt, err)) + 180) % 360 - 180

    def update(self, t):
        dt = max(0.0, t - self.t)
        self.t = t
        if self.action == "off":
            return
        self.moving = False
        act = self._current()
        if act == "walk":
            loop = self.spots["patrol"]
            if self._go(loop[self.wp % len(loop)], dt):
                self.wp += 1
            self.pose = "walk"
            return
        spot = self.spots[act]
        if self._go(spot["at"], dt):
            self._turn_to(spot.get("rot", 0), dt)
            self.pose = act
        else:
            self.pose = "walk"

    def mesh(self):
        if self.action == "off":
            return []
        parts = self.parts(self.pose, self.t)
        return [(transform(tr, (*self.pos, 0), self.heading), m) for tr, m in parts]


# ---------------------------------------------------------------- human
class Human(Actor):
    kind = "human"
    speed = 1.15
    stride = 1.3            # one full gait cycle (two steps)
    ROUTINE = [("walk", 16), ("sit", 14), ("stand", 10)]
    THIGH, SHIN, UPPER, FORE = 0.45, 0.44, 0.30, 0.27

    def parts(self, pose, t):
        S = []
        add = lambda tr, m="skin_cloth": S.append((tr, m))
        breathe = 0.012 * math.sin(TAU * 0.25 * t)
        ph = TAU * self.dist / self.stride
        if pose == "sit":
            hip = np.array([0.0, 0.0, 0.50])
            lean = math.radians(-8)
            thigh = [math.radians(88), math.radians(88)]
            tap = 0.12 * max(0.0, math.sin(TAU * 1.6 * t)) * (math.sin(TAU * 0.05 * t) > 0.3)
            shin_abs = [math.radians(0) + tap, math.radians(-6)]
            arm = [(0.55, 0.7), (0.55, 0.7)]
            head_yaw = 0.5 * math.sin(TAU * 0.07 * t) * (math.sin(TAU * 0.031 * t) > 0)
        elif pose == "stand":
            sway = 0.012 * math.sin(TAU * 0.13 * t)
            hip = np.array([sway, 0.0, 0.96])
            lean = 0.0
            thigh = [0.02, -0.02]
            shin_abs = [0.0, -0.01]
            arm = [(0.05 + 0.04 * math.sin(TAU * 0.11 * t), 0.15), (0.02, 0.12)]
            head_yaw = 0.7 * math.sin(TAU * 0.06 * t) + 0.2 * math.sin(TAU * 0.17 * t)
        else:  # walk
            hip = np.array([0.0, 0.0, 0.955 + 0.02 * math.cos(2 * ph)])
            lean = math.radians(4)
            s = math.sin(ph)
            thigh = [0.42 * s, -0.42 * s]
            # knee bends while the leg swings forward
            knee = [0.08 + 0.75 * max(0.0, math.cos(ph)), 0.08 + 0.75 * max(0.0, -math.cos(ph))]
            shin_abs = [thigh[0] - knee[0], thigh[1] - knee[1]]
            arm = [(-0.35 * s, 0.25), (0.35 * s, 0.25)]
            head_yaw = 0.0
        # legs
        for i, sx in enumerate((-0.1, 0.1)):
            h = hip + np.array([sx, 0, 0])
            k = h + self.THIGH * down_fwd(thigh[i])
            a = k + self.SHIN * down_fwd(shin_abs[i])
            add(segment_tris(h, k, 0.075, 0.055, 9), "fabric")
            add(segment_tris(k, a, 0.05, 0.04, 9), "fabric")
            add(segment_tris(a + [0, -0.04, -0.02], a + [0, 0.17, -0.04], 0.045, 0.04, 6), "dark_wood")
        # torso, breathing chest
        up = np.array([0, -math.sin(lean) * -1, math.cos(lean)])
        up = np.array([0, math.sin(lean), math.cos(lean)])
        neck = hip + 0.55 * up
        add(segment_tris(hip, hip + 0.30 * up, 0.15, 0.16 + breathe, 12))
        add(segment_tris(hip + 0.30 * up, neck, 0.16 + breathe, 0.13, 12))
        # arms
        for i, sx in enumerate((-0.2, 0.2)):
            sh = neck + np.array([sx, 0, -0.04])
            sw, bend = arm[i]
            e = sh + self.UPPER * down_fwd(sw, side=0.08 * np.sign(sx))
            w = e + self.FORE * down_fwd(sw + bend, side=0.04 * np.sign(sx))
            add(segment_tris(sh, e, 0.05, 0.045, 8))
            add(segment_tris(e, w, 0.042, 0.035, 8))
            add(sphere_tris(w + down_fwd(sw + bend) * 0.06, 0.045, n=4))
        # neck + head (turning)
        add(segment_tris(neck, neck + [0, 0.01, 0.1], 0.055, 0.05, 8))
        hc = neck + np.array([0, 0.02, 0.2])
        head = sphere_tris((0, 0, 0), 0.1, (0.85, 1.0, 1.15), n=6)
        add(transform(head, hc, math.degrees(head_yaw)))
        add(transform(segment_tris((0, 0.08, -0.01), (0, 0.11, -0.02), 0.018, 0.012, 5), hc, math.degrees(head_yaw)))
        return S


# ---------------------------------------------------------------- dog
class Dog(Actor):
    kind = "dog"
    speed = 0.95
    stride = 0.75
    ROUTINE = [("walk", 12), ("sit", 9), ("lie", 14)]
    UP, LOW = 0.22, 0.24

    def parts(self, pose, t):
        S = []
        add = lambda tr, m="fabric": S.append((tr, m))
        ph = TAU * self.dist / self.stride
        pant = 0.01 * math.sin(TAU * (2.5 if pose == "sit" else 0.45) * t)
        wag_rate = {"sit": 3.0, "walk": 2.0, "lie": 0.6}.get(pose, 2.0)
        wag = (0.7 if pose != "lie" else 0.25) * math.sin(TAU * wag_rate * t)
        if pose == "sit":
            rump, chest = np.array([0, -0.2, 0.22]), np.array([0, 0.14, 0.5])
            head_c = np.array([0, 0.28, 0.82])
            front = [(0.0, 0.0), (0.0, 0.0)]                    # straight down
            hind = "fold_sit"
        elif pose == "lie":
            rump, chest = np.array([0, -0.32, 0.17]), np.array([0, 0.22, 0.2])
            head_c = np.array([0, 0.48, 0.3 + 0.03 * math.sin(TAU * 0.05 * t)])
            front = "forward"
            hind = "fold_lie"
        else:
            rump, chest = np.array([0, -0.3, 0.52]), np.array([0, 0.25, 0.55])
            head_c = np.array([0, 0.5, 0.75 + 0.015 * math.sin(2 * ph)])
            s = math.sin(ph)
            front = [(0.45 * s, 0.25 * max(0, math.cos(ph))), (-0.45 * s, 0.25 * max(0, -math.cos(ph)))]
            hind = [(-0.4 * s, -0.3 * max(0, -math.cos(ph))), (0.4 * s, -0.3 * max(0, math.cos(ph)))]
        # body + neck + head
        add(segment_tris(rump, chest, 0.13 + pant, 0.15 + pant, 12))
        neck_top = head_c + np.array([0, -0.07, -0.06])
        add(segment_tris(chest + [0, 0.03, 0.06], neck_top, 0.075, 0.06, 9))
        add(sphere_tris(head_c, 0.095, (0.95, 1.1, 0.9), n=6))
        snout_dir = np.array([0, 1, -0.15 if pose != "lie" else -0.05])
        snout_dir /= np.linalg.norm(snout_dir)
        add(segment_tris(head_c + snout_dir * 0.06, head_c + snout_dir * 0.2, 0.05, 0.035, 8))
        for sx in (-0.06, 0.06):                              # floppy ears
            add(segment_tris(head_c + [sx, -0.02, 0.06], head_c + [sx * 1.6, -0.03, -0.06], 0.025, 0.03, 5))
        # legs
        for i, sx in enumerate((-0.08, 0.08)):
            sh = chest + np.array([sx, -0.03, -0.08])
            hp = rump + np.array([sx, 0.04, -0.06])
            if front == "forward":
                k = sh + np.array([0, 0.16, -0.06])
                f = k + np.array([0, 0.2, -0.04])
            else:
                sw, bend = front[i]
                k = sh + self.UP * down_fwd(sw)
                f = k + self.LOW * down_fwd(sw - bend)
                f[2] = max(f[2], 0.03)
            add(segment_tris(sh, k, 0.04, 0.035, 7)); add(segment_tris(k, f, 0.032, 0.03, 7))
            add(sphere_tris(f + [0, 0.02, 0], 0.035, n=4))
            if hind == "fold_sit":
                k = hp + np.array([0, 0.17, -0.07]); f = k + np.array([0, 0.04, -0.05])
                f[2] = max(f[2], 0.035)
            elif hind == "fold_lie":
                k = hp + np.array([sx * 0.8, 0.16, -0.06]); f = k + np.array([0, -0.12, -0.05])
            else:
                sw, bend = hind[i]
                k = hp + self.UP * down_fwd(sw + 0.15)
                f = k + self.LOW * down_fwd(sw - 0.25 + bend)
                f[2] = max(f[2], 0.03)
            add(segment_tris(hp, k, 0.05, 0.035, 7)); add(segment_tris(k, f, 0.032, 0.03, 7))
            add(sphere_tris(f + [0, 0.02, 0], 0.035, n=4))
        # tail, wagging side to side
        base = rump + np.array([0, -0.12, 0.06])
        tip = base + 0.3 * np.array([math.sin(wag) * 0.8, -0.55, 0.6 if pose != "lie" else 0.05])
        add(segment_tris(base, tip, 0.03, 0.012, 6))
        return S


KINDS = {"human": Human, "dog": Dog}


STEP = 0.02


class Cast:
    """Everyone in the scene. update(t) moves them; scene() gives a ray-castable snapshot."""

    def __init__(self, spec, actions=None):
        actions = actions or {}
        self.actors = []
        for name, s in (spec or {}).items():
            cls = KINDS[s.get("kind", name)]
            self.actors.append(cls(name, s, actions.get(name, "routine")))
        self.t = 0.0
        self.k = 0                                       # steps taken on the fixed 0.02 s grid

    def set_action(self, name, action):
        for a in self.actors:
            if a.name == name:
                a.set_action(action)

    def update(self, t):
        if t < self.t - 1e-9:
            return
        # integrate on a fixed 0.02 s grid so walking paths don't depend on how often we're called
        while (self.k + 1) * STEP <= t + 1e-9:
            self.k += 1
            for a in self.actors:
                a.update(self.k * STEP)
        self.t = t

    def active(self):
        return [a for a in self.actors if a.action != "off"]

    def objects(self):
        objs = []
        for a in self.active():
            for i, (tr, m) in enumerate(a.mesh()):
                if len(tr):
                    objs.append(Obj(f"{a.name}.{i}", tr, m))
        return objs

    def scene(self):
        objs = self.objects()
        return Scene(objs, name="cast") if objs else None

    def mesh_json(self):
        objs = self.objects()
        if not objs:
            return []
        return np.round(np.concatenate([o.tris for o in objs]).reshape(-1), 3).tolist()

    def status(self):
        return [{"name": a.name, "kind": a.kind, "action": a.action, "pose": a.pose if a.action != "off" else "off",
                 "x": round(float(a.pos[0]), 2), "y": round(float(a.pos[1]), 2)} for a in self.actors]
