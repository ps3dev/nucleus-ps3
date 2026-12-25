#!/usr/bin/env python3
"""Writes the game's robot as a .glb: a skinned mesh of rigid parts on 20 joints, with animations.

    make_robot.py player|guard robot.glb

Both have the same joints and animations and differ in their colours, head and shoulders. Metres,
+Y up, the feet at y = 0, looking along +Z, as glTF wants it. The parts are coloured by vertex, so
the robot is two draws: the body and its glowing eyes (unlit). Only the standard library is needed.

Animations: Idle, Walk, Run, Fall (they loop), Jump, Land (once). Walk and Run stay in place; a game
moves the robot by WALK_SPEED or RUN_SPEED metres per second (scaled with the playing speed) and the
feet then stand still on the ground: the legs are solved from where the feet are to be. Both begin
with the left foot touching down and have the right one half a cycle later, so they can be mixed.
"""

import json
import math
import struct
import sys

WALK_SPEED, WALK_TIME = 1.3, 0.96
RUN_SPEED, RUN_TIME = 4.5, 0.64
KEYS_PER_SECOND = 30

THIGH, SHIN, ANKLE = 0.40, 0.37, 0.09	# lengths; the ankle's height over the sole
HEEL, BALL, BALL_HEIGHT = -0.07, 0.11, 0.03	# of the foot, from the ankle's foot point

# name, parent, position in the parent
JOINTS = [
	("Hips", None, (0, 0.90, 0)), ("Spine", "Hips", (0, 0.09, 0)), ("Chest", "Spine", (0, 0.15, 0)),
	("Neck", "Chest", (0, 0.28, 0)), ("Head", "Neck", (0, 0.06, 0)), ("Antenna", "Head", (0.09, 0.27, -0.03)),
	("UpperArmL", "Chest", (0.25, 0.19, 0)), ("LowerArmL", "UpperArmL", (0, -0.26, 0)), ("HandL", "LowerArmL", (0, -0.24, 0)),
	("UpperArmR", "Chest", (-0.25, 0.19, 0)), ("LowerArmR", "UpperArmR", (0, -0.26, 0)), ("HandR", "LowerArmR", (0, -0.24, 0)),
	("UpperLegL", "Hips", (0.11, -0.04, 0)), ("LowerLegL", "UpperLegL", (0, -THIGH, 0)), ("FootL", "LowerLegL", (0, -SHIN, 0)),
	("ToeL", "FootL", (0, BALL_HEIGHT - ANKLE, BALL)),
	("UpperLegR", "Hips", (-0.11, -0.04, 0)), ("LowerLegR", "UpperLegR", (0, -THIGH, 0)), ("FootR", "LowerLegR", (0, -SHIN, 0)),
	("ToeR", "FootR", (0, BALL_HEIGHT - ANKLE, BALL)),
]
INDEX = {j[0]: i for i, j in enumerate(JOINTS)}
PARENT = {j[0]: j[1] for j in JOINTS}
OFFSET = {j[0]: j[2] for j in JOINTS}


# ---- vectors and quaternions (x, y, z, w) ----

def add(a, b): return tuple(x + y for x, y in zip(a, b))
def sub(a, b): return tuple(x - y for x, y in zip(a, b))
def scaled(a, s): return tuple(x * s for x in a)
def mix(a, b, f): return a + (b - a) * f


def smooth(f):
	f = min(max(f, 0.0), 1.0)
	return f * f * (3 - 2 * f)


def normalized(a):
	n = math.sqrt(sum(x * x for x in a))
	return tuple(x / n for x in a)


def mul(a, b):
	ax, ay, az, aw = a
	bx, by, bz, bw = b
	return (aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx,
			aw * bz + ax * by - ay * bx + az * bw, aw * bw - ax * bx - ay * by - az * bz)


def conj(q): return (-q[0], -q[1], -q[2], q[3])
def turned(q, v): return mul(mul(q, (*v, 0.0)), conj(q))[:3]


def about(axis, degrees):
	h = math.radians(degrees) / 2
	q = [0.0, 0.0, 0.0, math.cos(h)]
	q["xyz".index(axis)] = math.sin(h)
	return tuple(q)


def rotation(x=0.0, y=0.0, z=0.0):
	"""About z, then x, then y, in degrees. Positive x bends an upright part forward."""
	return mul(about("y", y), mul(about("x", x), about("z", z)))


# ---- the mesh ----

class Mesh:
	def __init__(self):
		self.vertices, self.indices = [], []	# (position, normal, colour, joint)

	def grid(self, points, joint, colour):
		"""points: rows of (position, normal), counter-clockwise seen from outside, in the joint's space."""
		at, base = world_rest(joint), len(self.vertices)
		w = len(points[0])
		for row in points:
			for p, n in row:
				self.vertices.append((add(at, p), normalized(n), colour, INDEX[joint]))
		for r in range(len(points) - 1):
			for c in range(w - 1):
				a, b, d, e = (base + r * w + c, base + r * w + c + 1, base + (r + 1) * w + c, base + (r + 1) * w + c + 1)
				for t in ((a, b, e), (a, e, d)):
					if len({self.vertices[i][0] for i in t}) == 3:	# none at a lathe's poles
						self.indices += t

	def box(self, joint, centre, size, radius, colour, taper=1.0, steps=1):
		"""A box with rounded edges; taper: how wide its top is against its bottom."""
		half = scaled(size, 0.5)
		radius = min(radius, *half)
		inner = [h - radius for h in half]
		line = [(-math.tan(math.pi / 4 * (steps - i) / steps), -1) for i in range(steps + 1)]
		line += [(-t, 1) for t, _ in reversed(line)]
		for axis in range(3):
			for sign in (1, -1):
				u, v = (axis + 1) % 3, (axis + 2) % 3
				if sign < 0:
					u, v = v, u
				rows = []
				for tv, sv in line:
					row = []
					for tu, su in line:
						d, s = [0.0] * 3, [0.0] * 3
						d[axis], d[u], d[v] = sign, tu, tv
						s[axis], s[u], s[v] = sign, su, sv
						n = normalized(d)
						p = [s[i] * inner[i] + radius * n[i] for i in range(3)]
						width = mix(1.0, taper, (p[1] + half[1]) / size[1])
						p[0] *= width
						p[2] *= width
						lean = (1 - taper) * half[0] / size[1]
						row.append((add(centre, p), (n[0], n[1] + lean * (abs(n[0]) + abs(n[2])), n[2])))
					rows.append(row)
				self.grid(rows, joint, colour)

	def lathe(self, joint, centre, profile, colour, sides=12, axis="y"):
		"""profile: (radius, height) from the bottom to the top, turned about an axis through centre."""
		rows = []
		for i, (r, h) in enumerate(profile):
			r0, h0 = profile[max(i - 1, 0)]
			r1, h1 = profile[min(i + 1, len(profile) - 1)]
			row = []
			for s in range(sides + 1):
				a = -2 * math.pi * (s % sides) / sides
				p, n = (r * math.cos(a), h, r * math.sin(a)), ((h1 - h0) * math.cos(a), r0 - r1, (h1 - h0) * math.sin(a))
				if axis == "x":
					p, n = (p[1], -p[0], p[2]), (n[1], -n[0], n[2])
				elif axis == "z":
					p, n = (p[0], -p[2], p[1]), (n[0], -n[2], n[1])
				row.append((add(centre, p), n))
			rows.append(row)
		self.grid(rows, joint, colour)

	def ball(self, joint, centre, radius, colour, sides=10, rings=5):
		self.lathe(joint, centre, [(radius * math.sin(math.pi * i / rings) if 0 < i < rings else 0, -radius * math.cos(math.pi * i / rings))
								   for i in range(rings + 1)], colour, sides)

	def tube(self, joint, bottom, top, r0, r1, colour, sides=12):
		"""An upright limb with rounded ends."""
		e = 0.35
		self.lathe(joint, (0, 0, 0), [(0, bottom), (r0 * 0.75, bottom + 0.1 * r0), (r0, bottom + e * r0),
									  (r1, top - e * r1), (r1 * 0.75, top - 0.1 * r1), (0, top)], colour, sides)


def world_rest(joint):
	p = (0, 0, 0)
	while joint:
		p = add(p, OFFSET[joint])
		joint = PARENT[joint]
	return p


def build(guard):
	if guard:
		shell, trim, dark, eyes = (0.30, 0.33, 0.42), (0.75, 0.16, 0.12), (0.09, 0.09, 0.11), (1.0, 0.22, 0.12)
	else:
		shell, trim, dark, eyes = (0.86, 0.80, 0.66), (0.90, 0.44, 0.10), (0.13, 0.14, 0.17), (0.45, 0.95, 1.0)
	m, glow = Mesh(), Mesh()
	m.box("Hips", (0, 0.0, 0), (0.30, 0.16, 0.20), 0.05, dark)
	m.box("Hips", (0, 0.05, 0), (0.33, 0.06, 0.23), 0.025, trim)
	m.tube("Spine", -0.03, 0.17, 0.105, 0.115, dark)
	m.box("Chest", (0, 0.12, 0), (0.36, 0.30, 0.25), 0.075, shell, 1.12, 2)
	m.box("Chest", (0, 0.14, 0.135), (0.18, 0.13, 0.04), 0.018, trim)
	m.box("Chest", (0, 0.13, -0.15), (0.24, 0.22, 0.10), 0.035, trim if guard else dark)
	m.tube("Neck", -0.03, 0.08, 0.055, 0.05, dark, 10)
	if guard:
		m.box("Head", (0, 0.13, 0.0), (0.27, 0.27, 0.27), 0.05, shell, 0.86, 2)
		m.box("Head", (0, 0.155, 0.115), (0.23, 0.07, 0.05), 0.02, dark)
		m.box("Head", (0, 0.26, -0.01), (0.05, 0.07, 0.25), 0.02, trim)
		glow.box("Head", (0, 0.155, 0.138), (0.17, 0.022, 0.012), 0.005, eyes)
	else:
		m.box("Head", (0, 0.14, 0.0), (0.32, 0.27, 0.28), 0.085, shell, 0.95, 2)
		m.box("Head", (0, 0.14, 0.125), (0.25, 0.15, 0.04), 0.018, dark)
		for x in (-0.06, 0.06):
			glow.lathe("Head", (x, 0.145, 0.143), [(0.030, 0.0), (0.026, 0.008), (0, 0.010)], eyes, 12, "z")
		for x in (-1, 1):
			m.lathe("Head", (x * 0.165, 0.14, 0), [(0, -0.02), (0.05, -0.02), (0.05, 0.02), (0, 0.02)], trim, 12, "x")
	m.tube("Antenna", -0.02, 0.10, 0.008, 0.006, dark, 6)
	glow.ball("Antenna", (0, 0.115, 0), 0.02, eyes, 8, 4)
	for side, x in (("L", 1), ("R", -1)):
		m.ball("UpperArm" + side, (0, 0, 0), 0.075, trim)
		if guard:
			m.box("UpperArm" + side, (x * 0.03, 0.045, 0), (0.17, 0.09, 0.19), 0.035, trim)
		m.tube("UpperArm" + side, -0.24, -0.03, 0.045, 0.05, dark, 10)
		m.ball("LowerArm" + side, (0, 0, 0), 0.05, dark, 8, 4)
		m.tube("LowerArm" + side, -0.23, -0.02, 0.055, 0.048, shell, 10)
		m.box("Hand" + side, (0, -0.05, 0.0), (0.05, 0.10, 0.09), 0.02, dark)
		m.box("Hand" + side, (0, -0.04, 0.055), (0.035, 0.07, 0.035), 0.015, dark)
		m.ball("UpperLeg" + side, (0, 0, 0), 0.075, dark)
		m.tube("UpperLeg" + side, -THIGH + 0.03, 0.0, 0.058, 0.07, shell)
		m.ball("LowerLeg" + side, (0, 0, 0), 0.06, trim)
		m.tube("LowerLeg" + side, -SHIN + 0.02, -0.02, 0.068, 0.055, shell)
		m.ball("Foot" + side, (0, 0, 0), 0.05, dark, 8, 4)
		m.box("Foot" + side, (0, -0.052, 0.5 * (HEEL + BALL)), (0.115, 2 * (ANKLE - 0.052), BALL - HEEL), 0.03, trim)
		m.box("Toe" + side, (0, 0.002, 0.035), (0.112, 2 * (BALL_HEIGHT + 0.002), 0.09), 0.03, dark)
	return m, glow


# ---- the poses: joint -> rotation, "Hips" also a position ----

def solve_leg(pose, side, ankle, pitch, toe):
	"""Places the ankle at a point in the model's space, the foot's nose up by pitch degrees.

	Returns by how much the leg is too short for it, in metres.
	"""
	hips = pose["Hips"]
	joint = add(pose["at"], turned(hips, OFFSET["UpperLeg" + side]))
	x, y, z = turned(conj(hips), sub(ankle, joint))
	d = math.sqrt(x * x + y * y + z * z)
	longest = THIGH + SHIN - 0.0005
	missing, d = max(d - longest, 0.0), min(d, longest)
	knee = math.pi - math.acos((THIGH ** 2 + SHIN ** 2 - d * d) / (2 * THIGH * SHIN))
	hip = math.atan2(z, math.hypot(x, y)) + math.acos((THIGH ** 2 + d * d - SHIN ** 2) / (2 * THIGH * d))
	thigh = mul(about("z", math.degrees(math.atan2(x, -y))), about("x", -math.degrees(hip)))
	shin = about("x", math.degrees(knee))
	pose["UpperLeg" + side], pose["LowerLeg" + side] = thigh, shin
	pose["Foot" + side] = mul(conj(mul(hips, mul(thigh, shin))), about("x", -pitch))
	pose["Toe" + side] = about("x", -toe)
	return missing


def arms(pose, left, right, elbow_left, elbow_right, out=7.0):
	"""How far each arm is swung forward and its elbow bent, in degrees."""
	for side, swing, elbow, x in (("L", left, elbow_left, 1), ("R", right, elbow_right, -1)):
		pose["UpperArm" + side] = mul(about("x", -swing), about("z", x * out))
		pose["LowerArm" + side] = about("x", -elbow)
		pose["Hand" + side] = about("z", -x * 0.5 * out)


def step(phase, speed, time, ground, lift, heel_up, toe_up, ahead, follow):
	"""A foot at a phase of its cycle (0: it touches down): the ankle's (y, z), the pitch, the toe's bend."""
	length = speed * time * ground		# how far the foot goes back while it stands

	def standing(f):
		z = ahead - length * f
		if f < 0.2:		# rolls over the heel
			p = math.radians(toe_up * (1 - smooth(f / 0.2)))
			# the heel stays, the ankle turns about it
			return ANKLE * math.cos(p) - HEEL * math.sin(p), z + HEEL - HEEL * math.cos(p) - ANKLE * math.sin(p), math.degrees(p), 0.0
		p = -math.radians(heel_up * smooth((f - 0.55) / 0.45) if f > 0.55 else 0.0)
		up = ANKLE - BALL_HEIGHT	# the ball of the foot stays, the toes flat
		return (BALL_HEIGHT + up * math.cos(p) - BALL * math.sin(p), z + BALL - BALL * math.cos(p) - up * math.sin(p),
				math.degrees(p), -math.degrees(p))

	if phase < ground:
		return standing(phase / ground)
	f = (phase - ground) / (1 - ground)
	y0, z0, p0, t0 = standing(1.0)
	y1, z1, p1, _ = standing(0.0)
	back = -follow * speed * time * (1 - ground)	# it lags behind as it leaves the ground, and lands moving with it
	z = ((2 * f ** 3 - 3 * f ** 2 + 1) * z0 + (f ** 3 - 2 * f ** 2 + f) * back + (3 * f ** 2 - 2 * f ** 3) * z1 + (f ** 3 - f ** 2) * back)
	return mix(y0, y1, smooth(f)) + lift * math.sin(math.pi * f), z, mix(p0, p1, smooth(f * 1.15)), t0 * (1 - smooth(3 * f))


def base_pose(height, x=0.0, z=0.0):
	pose = {j[0]: rotation() for j in JOINTS}
	pose["at"] = (x, height, z)
	return pose


def stand(pose, pitch=0.0):
	return max(solve_leg(pose, s, (x * 0.12, ANKLE, 0.0), pitch, 0.0) for s, x in (("L", 1), ("R", -1)))


def walk(t):
	c, s = math.cos(2 * math.pi * t), math.sin(2 * math.pi * t)
	pose = base_pose(0.848 - 0.012 * math.cos(4 * math.pi * (t - 0.05)), 0.018 * s, 0.0)
	pose["Hips"] = rotation(3, -5 * c, -2 * s)
	pose["Spine"] = rotation(1, 4 * c, 1.5 * s)
	pose["Chest"] = rotation(1, 7 * c, 1.0 * s)
	pose["Head"] = rotation(-4 + 1.0 * math.cos(4 * math.pi * t), -6 * c, 0)
	pose["Antenna"] = rotation(6 * math.cos(4 * math.pi * (t - 0.12)), 0, 0)
	arms(pose, -24 * c, 24 * c, 20 - 8 * c, 20 + 8 * c)
	missing = 0.0
	for side, x, p in (("L", 1, t), ("R", -1, t + 0.5)):
		y, z, pitch, toe = step(p % 1.0, WALK_SPEED, WALK_TIME, 0.60, 0.05, 40, 16, 0.32, 0.8)
		missing = max(missing, solve_leg(pose, side, (x * 0.10, y, z), pitch, toe))
	return pose, missing


def run(t):
	c, s = math.cos(2 * math.pi * t), math.sin(2 * math.pi * t)
	pose = base_pose(0.850 - 0.032 * math.cos(4 * math.pi * (t - 0.13)), 0.01 * s, 0.0)
	pose["Hips"] = rotation(10, -9 * c, -2 * s)
	pose["Spine"] = rotation(5, 7 * c, 1.5 * s)
	pose["Chest"] = rotation(4, 14 * c, 1.0 * s)
	pose["Neck"] = rotation(-6, -4 * c, 0)
	pose["Head"] = rotation(-9, -7 * c, 0)
	pose["Antenna"] = rotation(-14 + 12 * math.cos(4 * math.pi * (t - 0.05)), 0, 0)
	arms(pose, -48 * c + 6, 48 * c + 6, 88 - 14 * c, 88 + 14 * c, 11)
	missing = 0.0
	for side, x, p in (("L", 1, t), ("R", -1, t + 0.5)):
		y, z, pitch, toe = step(p % 1.0, RUN_SPEED, RUN_TIME, 0.25, 0.27, 48, 8, 0.29, 0.35)
		missing = max(missing, solve_leg(pose, side, (x * 0.07, y, z), pitch, toe))
	return pose, missing


def idle(t):
	s, c = math.sin(2 * math.pi * t), math.cos(2 * math.pi * t)
	pose = base_pose(0.878 + 0.004 * s, 0.006 * c, 0.0)
	pose["Chest"] = rotation(1.5 * s, 0, 0)
	pose["Neck"] = rotation(-1.0 * s, 0, 0)
	pose["Head"] = rotation(0, 9 * math.sin(2 * math.pi * t + 0.6) + 3 * math.sin(4 * math.pi * t), 0)
	pose["Antenna"] = rotation(3 * math.cos(4 * math.pi * t), 0, 3 * s)
	arms(pose, 3 + 1.5 * s, 3 - 1.5 * s, 12 + 2 * s, 12 + 2 * s, 8 + s)
	return pose, stand(pose)


def crouch(depth, lean, swing):
	"""Standing with bent knees: depth in metres."""
	pose = base_pose(0.878 - depth, 0.0, -0.25 * depth)
	pose["Hips"] = rotation(lean)
	pose["Spine"] = rotation(0.4 * lean)
	pose["Head"] = rotation(-1.2 * lean)
	arms(pose, swing, swing, 25 + 90 * depth, 25 + 90 * depth, 12)
	return pose, stand(pose)


def airborne(up, wave=0.0):
	"""In the air: up 1 while it rises, 0 while it falls. The feet are placed from the hips."""
	pose = base_pose(0.90, 0.0, 0.0)
	pose["Hips"] = rotation(mix(4, 8, up))
	pose["Chest"] = rotation(mix(4, -4, up))
	pose["Head"] = rotation(mix(12, -10, up))
	pose["Antenna"] = rotation(mix(-25, 20, up) + 6 * wave)
	arms(pose, mix(35, 60, up) + 7 * wave, mix(35, -20, up) - 7 * wave, 50, mix(50, 65, up), mix(48, 16, up))
	solve_leg(pose, "L", (0.10, mix(0.24, 0.42, up), mix(0.12, 0.26, up) + 0.02 * wave), mix(-15, -10, up), 0)
	solve_leg(pose, "R", (-0.10, mix(0.17, 0.16, up), mix(-0.10, -0.22, up) - 0.02 * wave), mix(-25, -50, up), 0)
	return pose, 0.0


def between(a, b, f):
	"""From one pose to another: joint by joint."""
	pose = {"at": tuple(mix(x, y, f) for x, y in zip(a["at"], b["at"]))}
	for name in INDEX:
		p, q = a[name], b[name]
		sign = 1 if sum(x * y for x, y in zip(p, q)) >= 0 else -1
		pose[name] = normalized([mix(x, sign * y, f) for x, y in zip(p, q)])
	return pose


def jump(t):	# leaves the ground at once: the push is the first key, the game does not wait for it
	return between(crouch(0.10, 14, -35)[0], airborne(1.0)[0], smooth(t / 0.6)), 0.0


def fall(t):
	return airborne(0.0, math.sin(2 * math.pi * t))


def land(t):
	if t < 0.3:
		return crouch(mix(0.10, 0.20, smooth(t / 0.3)), mix(10, 22, smooth(t / 0.3)), mix(25, -15, smooth(t / 0.3)))
	f = smooth((t - 0.3) / 0.7)
	return crouch(mix(0.20, 0.0, f), mix(22, 0, f), mix(-15, 3, f))


ANIMATIONS = [("Idle", idle, 3.0), ("Walk", walk, WALK_TIME), ("Run", run, RUN_TIME),
			  ("Jump", jump, 0.4), ("Fall", fall, 0.8), ("Land", land, 0.4)]


# ---- the file ----

class Glb:
	def __init__(self):
		self.data, self.views, self.accessors = b"", [], []

	def accessor(self, rows, code, kind, normalized=False, bounds=False):
		types = {"f": (5126, "f"), "H": (5123, "H"), "B": (5121, "B")}
		flat = [v for r in rows for v in r] if kind != "SCALAR" else list(rows)
		raw = struct.pack("<%d%s" % (len(flat), code), *flat)
		self.views.append({"buffer": 0, "byteOffset": len(self.data), "byteLength": len(raw)})
		self.data += raw + b"\0" * (-len(raw) % 4)
		a = {"bufferView": len(self.views) - 1, "componentType": types[code][0], "count": len(rows), "type": kind}
		if normalized:
			a["normalized"] = True
		if bounds:
			stored = struct.unpack("<%df" % len(flat), raw)	# in single precision
			n = len(flat) // len(rows)
			a["min"], a["max"] = [min(stored[i::n]) for i in range(n)], [max(stored[i::n]) for i in range(n)]
		self.accessors.append(a)
		return len(self.accessors) - 1


def write(path, guard):
	g = Glb()
	primitives = []
	for material, m in enumerate(build(guard)):
		v = m.vertices
		primitives.append({"material": material, "indices": g.accessor(m.indices, "H", "SCALAR"), "attributes": {
			"POSITION": g.accessor([x[0] for x in v], "f", "VEC3", bounds=True),
			"NORMAL": g.accessor([x[1] for x in v], "f", "VEC3"),
			"COLOR_0": g.accessor([[round(255 * c) for c in x[2]] + [255] for x in v], "B", "VEC4", True),
			"JOINTS_0": g.accessor([(x[3], 0, 0, 0) for x in v], "B", "VEC4"),
			"WEIGHTS_0": g.accessor([(255, 0, 0, 0) for x in v], "B", "VEC4", True)}})
	bind = []
	for name in INDEX:
		x, y, z = world_rest(name)
		bind.append((1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, -x, -y, -z, 1))
	nodes = []
	for name, parent, offset in JOINTS:
		children = [INDEX[j[0]] for j in JOINTS if j[1] == name]
		nodes.append({"name": name, "translation": offset, **({"children": children} if children else {})})
	nodes.append({"name": "Robot", "mesh": 0, "skin": 0})
	animations = []
	for name, pose_at, duration in ANIMATIONS:
		keys = round(duration * KEYS_PER_SECOND)
		poses = []
		for k in range(keys + 1):
			pose, missing = pose_at(k / keys)
			if missing > 0.002:
				sys.exit("%s, key %d: a leg is %.0f mm too short" % (name, k, 1000 * missing))
			poses.append(pose)
		times = g.accessor([duration * k / keys for k in range(keys + 1)], "f", "SCALAR", bounds=True)
		samplers, channels = [], []

		def channel(joint, path, rows, kind):
			samplers.append({"input": times, "output": g.accessor(rows, "f", kind), "interpolation": "LINEAR"})
			channels.append({"sampler": len(samplers) - 1, "target": {"node": INDEX[joint], "path": path}})

		channel("Hips", "translation", [p["at"] for p in poses], "VEC3")
		for joint in INDEX:		# every joint, also those that rest: an animation sets the whole pose
			channel(joint, "rotation", [p[joint] for p in poses], "VEC4")
		animations.append({"name": name, "samplers": samplers, "channels": channels})
	document = {
		"asset": {"version": "2.0", "generator": "make_robot.py"}, "scene": 0,
		"scenes": [{"nodes": [INDEX["Hips"], len(nodes) - 1]}], "nodes": nodes,
		"meshes": [{"name": "Robot", "primitives": primitives}],
		"skins": [{"joints": list(range(len(JOINTS))), "skeleton": 0, "inverseBindMatrices": g.accessor(bind, "f", "MAT4")}],
		"materials": [{"name": "Body", "pbrMetallicRoughness": {"metallicFactor": 0.0, "roughnessFactor": 0.45}},
					  {"name": "Glow", "extensions": {"KHR_materials_unlit": {}}, "pbrMetallicRoughness": {"metallicFactor": 0.0}}],
		"extensionsUsed": ["KHR_materials_unlit"], "animations": animations,
		"accessors": g.accessors, "bufferViews": g.views, "buffers": [{"byteLength": len(g.data)}]}
	text = json.dumps(document, separators=(",", ":")).encode()
	text += b" " * (-len(text) % 4)
	with open(path, "wb") as f:
		f.write(struct.pack("<4sIIII", b"glTF", 2, 28 + len(text) + len(g.data), len(text), 0x4E4F534A) + text)
		f.write(struct.pack("<II", len(g.data), 0x004E4942) + g.data)


if __name__ == "__main__":
	if len(sys.argv) != 3 or sys.argv[1] not in ("player", "guard"):
		sys.exit(__doc__)
	write(sys.argv[2], sys.argv[1] == "guard")
