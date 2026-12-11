"""Build a simple autonomous open-wheel race car in Blender.

Blender axes: +X forward, +Y left, +Z up; origin on the ground under the middle
of the wheelbase. glTF export (+Y up) turns this into three.js x forward, y up,
z right, the same frame as src/render/carMesh.ts.

Hierarchy:
  RaceCar (empty)
    Body (mesh, all static parts)
    WheelPivot_FL/FR/RL/RR (empty at the hub; front ones steer about Z)
      Wheel_XX (mesh; spins about its local Y, the axle)
"""
import bpy, bmesh, math
from mathutils import Vector, Matrix

COL = "RaceCar"
PREVIEW = "CarPreview"

WHEELBASE = 3.10
XF, XR = WHEELBASE / 2, -WHEELBASE / 2
R_WHEEL = 0.33
W_FRONT, W_REAR = 0.30, 0.38
Y_FRONT, Y_REAR = 0.80, 0.76  # hub centre, half track


# ---------------------------------------------------------------- materials
def srgb(h):
    h = h.lstrip("#")
    c = [int(h[i:i + 2], 16) / 255 for i in (0, 2, 4)]
    return [x / 12.92 if x <= 0.04045 else ((x + 0.055) / 1.055) ** 2.4 for x in c] + [1.0]


MATS = {
    #  name        colour     rough metal emission
    "Paint":     ("#E8541C", 0.35, 0.0, 0),
    "Carbon":    ("#1E1F22", 0.45, 0.0, 0),
    "Sensor":    ("#0E0F11", 0.30, 0.0, 0),
    "Glass":     ("#141C26", 0.05, 0.0, 0),
    "LightRed":  ("#FF2A1A", 0.40, 0.0, 4),
    "Tyre":      ("#19191A", 0.85, 0.0, 0),
    "Rim":       ("#2B2D31", 0.35, 0.6, 0),
}


def material(name):
    col, rough, metal, emit = MATS[name]
    m = bpy.data.materials.get("RC_" + name) or bpy.data.materials.new("RC_" + name)
    m.use_nodes = True
    b = m.node_tree.nodes.get("Principled BSDF")
    b.inputs["Base Color"].default_value = srgb(col)
    b.inputs["Roughness"].default_value = rough
    b.inputs["Metallic"].default_value = metal
    if emit:
        b.inputs["Emission Color"].default_value = srgb(col)
        b.inputs["Emission Strength"].default_value = emit
    else:
        b.inputs["Emission Strength"].default_value = 0
    m.diffuse_color = srgb(col)
    m.use_backface_culling = True
    return m


# ---------------------------------------------------------------- builder
class Part:
    """One mesh object built in a bmesh, with a material per face."""

    def __init__(self, name):
        self.name = name
        self.bm = bmesh.new()
        self.mats = []

    def mi(self, mat):
        if mat not in self.mats:
            self.mats.append(mat)
        return self.mats.index(mat)

    def loft(self, rings, mat, cap_start=None, cap_end=None, cap_mat=None,
             closed=False, seg_mats=None):
        """Join rings (lists of Vectors, same length) with quads.
        cap_*: None, 'fan' (centre vertex) or 'ngon'."""
        bm = self.bm
        vs = [[bm.verts.new(p) for p in r] for r in rings]
        faces = []
        n = len(rings[0])
        segs = len(rings) if closed else len(rings) - 1
        for i in range(segs):
            a, b = vs[i], vs[(i + 1) % len(rings)]
            m = self.mi(seg_mats[i] if seg_mats else mat)
            for k in range(n):
                f = bm.faces.new((a[k], a[(k + 1) % n], b[(k + 1) % n], b[k]))
                f.material_index = m
                faces.append(f)
        cm = self.mi(cap_mat or mat)
        for cap, ring in ((cap_start, vs[0]), (cap_end, vs[-1])):
            if cap == "ngon":
                f = bm.faces.new(ring)
                f.material_index = cm
                faces.append(f)
            elif cap == "fan":
                c = sum((v.co for v in ring), Vector()) / n
                cv = bm.verts.new(c)
                for k in range(n):
                    f = bm.faces.new((ring[k], ring[(k + 1) % n], cv))
                    f.material_index = cm
                    faces.append(f)
        bmesh.ops.recalc_face_normals(bm, faces=faces)
        return faces

    def build(self, parent=None, location=(0, 0, 0), sharp_deg=40):
        me = bpy.data.meshes.new("RC_" + self.name)
        self.bm.normal_update()
        self.bm.to_mesh(me)
        self.bm.free()
        for m in self.mats:
            me.materials.append(material(m))
        me.shade_smooth()
        me.set_sharp_from_angle(angle=math.radians(sharp_deg))
        ob = bpy.data.objects.new(self.name, me)
        collection().objects.link(ob)
        ob.location = location
        ob.parent = parent
        return ob


def collection():
    col = bpy.data.collections.get(COL)
    if not col:
        col = bpy.data.collections.new(COL)
        bpy.context.scene.collection.children.link(col)
    return col


def empty(name, location, parent=None, size=0.15):
    e = bpy.data.objects.new(name, None)
    e.empty_display_type = "PLAIN_AXES"
    e.empty_display_size = size
    e.location = location
    e.parent = parent
    collection().objects.link(e)
    return e


def clear():
    col = bpy.data.collections.get(COL)
    if col:
        for o in list(col.objects):
            bpy.data.objects.remove(o, do_unlink=True)
    for me in list(bpy.data.meshes):
        if me.name.startswith("RC_") and me.users == 0:
            bpy.data.meshes.remove(me)


# ---------------------------------------------------------------- sections
def catmull(stations, per_seg):
    """Smoothly resample a list of equal-length tuples (Catmull-Rom)."""
    out = []
    n = len(stations)
    for i in range(n - 1):
        p0 = stations[max(i - 1, 0)]
        p1, p2 = stations[i], stations[i + 1]
        p3 = stations[min(i + 2, n - 1)]
        for s in range(per_seg):
            t = s / per_seg
            t2, t3 = t * t, t * t * t
            out.append(tuple(
                0.5 * (2 * b + (-a + c) * t + (2 * a - 5 * b + 4 * c - d) * t2
                       + (-a + 3 * b - 3 * c + d) * t3)
                for a, b, c, d in zip(p0, p1, p2, p3)))
    out.append(tuple(stations[-1]))
    return out


def spow(v, e):
    return math.copysign(abs(v) ** e, v)


def superellipse_ring(x, yc, hw, zb, zm, zt, nt, nb, N=40):
    """Cross-section in the YZ plane at x: widest at height zm, top at zt,
    bottom at zb; nt/nb shape the upper/lower halves (2 ellipse, big = box)."""
    pts = []
    for k in range(N):
        t = 2 * math.pi * k / N
        c, s = math.cos(t), math.sin(t)
        if s >= 0:
            e = 2 / nt
            pts.append(Vector((x, yc + hw * spow(c, e), zm + (zt - zm) * spow(s, e))))
        else:
            e = 2 / nb
            pts.append(Vector((x, yc + hw * spow(c, e), zm + (zm - zb) * spow(s, e))))
    return pts


def x_loft_rings(stations, per_seg=4, N=40, yc=0.0, scale=1.0):
    """stations: (x, hw, zb, zm, zt, nt, nb) or with yc as 2nd field when yc is None."""
    rings = []
    for st in catmull(stations, per_seg):
        if yc is None:
            x, y, hw, zb, zm, zt, nt, nb = st
        else:
            (x, hw, zb, zm, zt, nt, nb), y = st, yc
        rings.append(superellipse_ring(x, y, hw * scale, zm - (zm - zb) * scale, zm,
                                       zm + (zt - zm) * scale, nt, nb, N))
    return rings


def airfoil(thick=0.10, camber=-0.05, n=10):
    """Closed airfoil outline in chord units (u back along chord, v up), upside
    down (camber < 0) so it makes downforce. TE -> upper -> LE -> lower -> TE."""
    def yt(u):
        return 5 * thick * (0.2969 * math.sqrt(u) - 0.126 * u - 0.3516 * u ** 2
                            + 0.2843 * u ** 3 - 0.1036 * u ** 4)

    def yc(u):
        p = 0.4
        return camber / p ** 2 * (2 * p * u - u * u) if u < p else \
            camber / (1 - p) ** 2 * ((1 - 2 * p) + 2 * p * u - u * u)

    us = [0.5 * (1 - math.cos(math.pi * i / n)) for i in range(n + 1)]  # 0..1
    upper = [(u, yc(u) + yt(u)) for u in reversed(us)]
    lower = [(u, yc(u) - yt(u)) for u in us[1:-1]]
    return upper + lower


AIRFOIL = airfoil()


def wing_ring(y, x_le, z_le, chord, angle_deg):
    a = math.radians(angle_deg)
    d = Vector((-math.cos(a), 0, math.sin(a)))  # along chord, backwards
    nrm = Vector((math.sin(a), 0, math.cos(a)))  # up, square to the chord
    le = Vector((x_le, y, z_le))
    return [le + d * (u * chord) + nrm * (v * chord) for u, v in AIRFOIL]


def wing(part, spans, mat):
    """spans: list of (y, x_le, z_le, chord, angle) along the span."""
    part.loft([wing_ring(*s) for s in spans], mat, cap_start="ngon", cap_end="ngon")


def plate(part, outline_xz, y0, y1, mat):
    """Flat plate: outline in XZ extruded from y0 to y1."""
    rings = [[Vector((x, y, z)) for x, z in outline_xz] for y in (y0, y1)]
    part.loft(rings, mat, cap_start="ngon", cap_end="ngon")


def tube(part, p0, p1, r, mat, segs=8, caps=True):
    p0, p1 = Vector(p0), Vector(p1)
    ax = (p1 - p0).normalized()
    u = ax.orthogonal().normalized()
    v = ax.cross(u)
    rings = []
    for p in (p0, p1):
        rings.append([p + (u * math.cos(2 * math.pi * k / segs)
                           + v * math.sin(2 * math.pi * k / segs)) * r for k in range(segs)])
    part.loft(rings, mat, cap_start="ngon" if caps else None, cap_end="ngon" if caps else None)


def revolve(profile_ry, segs):
    """Rings around the Y axis (the axle) from (radius, y) profile points."""
    rings = []
    for r, y in profile_ry:
        rings.append([Vector((r * math.cos(2 * math.pi * k / segs), y,
                              r * math.sin(2 * math.pi * k / segs))) for k in range(segs)])
    return rings


# ---------------------------------------------------------------- body
FUSELAGE = [
    # x,     hw,    zb,    zm,   zt,   nt,  nb
    (2.50, 0.020, 0.115, 0.15, 0.185, 2.0, 2.0),
    (2.47, 0.055, 0.100, 0.15, 0.225, 2.2, 3.0),
    (2.40, 0.080, 0.095, 0.15, 0.250, 2.4, 3.0),
    (2.20, 0.105, 0.105, 0.17, 0.310, 2.5, 3.5),
    (1.90, 0.135, 0.140, 0.22, 0.400, 2.5, 4.0),
    (1.60, 0.165, 0.165, 0.26, 0.480, 2.6, 4.0),
    (1.30, 0.205, 0.120, 0.25, 0.555, 2.8, 5.0),
    (1.05, 0.245, 0.060, 0.24, 0.610, 3.0, 6.0),
    (0.80, 0.285, 0.050, 0.25, 0.650, 3.2, 6.0),
    (0.45, 0.320, 0.050, 0.27, 0.700, 3.4, 6.0),
    (0.05, 0.330, 0.050, 0.28, 0.740, 3.4, 6.0),
    (-0.35, 0.320, 0.050, 0.28, 0.760, 3.2, 6.0),
    (-0.80, 0.270, 0.060, 0.27, 0.700, 3.0, 6.0),
    (-1.30, 0.200, 0.080, 0.24, 0.580, 2.8, 5.0),
    (-1.75, 0.140, 0.110, 0.22, 0.450, 2.6, 4.0),
    (-2.05, 0.110, 0.140, 0.22, 0.370, 2.6, 4.0),
    (-2.18, 0.090, 0.160, 0.22, 0.330, 2.6, 4.0),
]

AIRBOX = [
    (0.12, 0.130, 0.62, 0.80, 0.950, 3.0, 4.0),
    (-0.10, 0.150, 0.60, 0.80, 1.000, 3.0, 4.0),
    (-0.45, 0.150, 0.58, 0.78, 0.970, 2.8, 4.0),
    (-0.90, 0.120, 0.55, 0.70, 0.850, 2.6, 4.0),
    (-1.35, 0.080, 0.50, 0.58, 0.660, 2.4, 4.0),
    (-1.80, 0.035, 0.44, 0.47, 0.500, 2.2, 3.0),
]

SIDEPOD = [
    # x,    yc,    hw,    zb,   zm,   zt,  nt,  nb
    (0.45, 0.43, 0.190, 0.14, 0.36, 0.56, 4.0, 5.0),
    (0.30, 0.43, 0.210, 0.08, 0.34, 0.59, 4.0, 6.0),
    (-0.10, 0.42, 0.210, 0.06, 0.32, 0.58, 4.0, 6.0),
    (-0.60, 0.38, 0.190, 0.06, 0.27, 0.50, 3.5, 6.0),
    (-1.05, 0.31, 0.140, 0.06, 0.20, 0.36, 3.0, 5.0),
    (-1.45, 0.22, 0.070, 0.06, 0.13, 0.22, 2.5, 4.0),
]

FLOOR = [
    # x,   hw,   zb,    zm,    zt,   nt, nb
    (1.10, 0.26, 0.035, 0.045, 0.055, 10, 10),
    (0.85, 0.55, 0.035, 0.045, 0.055, 10, 10),
    (0.60, 0.62, 0.035, 0.045, 0.055, 10, 10),
    (-1.15, 0.62, 0.035, 0.045, 0.055, 10, 10),
    (-1.30, 0.52, 0.040, 0.050, 0.060, 10, 10),
    (-1.55, 0.50, 0.080, 0.090, 0.100, 10, 10),
    (-1.95, 0.48, 0.200, 0.210, 0.220, 10, 10),
]


def inlet(part, stations, yc, depth=0.10, lip=0.82):
    """Rings for an air inlet at the front station: outer lip, a short duct
    going in, and a dark back wall. Returns rings and per-segment materials."""
    st = stations[0]
    if yc is None:
        x, y, hw, zb, zm, zt, nt, nb = st
    else:
        (x, hw, zb, zm, zt, nt, nb), y = st, yc
    inner = lambda dx: superellipse_ring(x - dx, y, hw * lip, zm - (zm - zb) * lip, zm,
                                         zm + (zt - zm) * lip, nt, nb)
    return [inner(depth), inner(0.0)]


def body_part():
    p = Part("Body")

    # fuselage: nose, tub, engine cover; flat back cap
    p.loft(x_loft_rings(FUSELAGE), "Paint", cap_start="fan", cap_end="ngon")

    # airbox with a dark intake
    rings = x_loft_rings(AIRBOX)
    p.loft(inlet(p, AIRBOX, 0.0, depth=0.06, lip=0.6) + rings, "Paint", cap_start="ngon", cap_end="fan",
           cap_mat="Carbon", seg_mats=["Carbon", "Paint"] + ["Paint"] * (len(rings) - 1))

    # sidepods with inlets
    for s in (1, -1):
        st = [(x, s * yc, hw, zb, zm, zt, nt, nb) for x, yc, hw, zb, zm, zt, nt, nb in SIDEPOD]
        rings = x_loft_rings(st, yc=None)
        p.loft(inlet(p, st, None) + rings, "Paint", cap_start="ngon", cap_end="fan",
               cap_mat="Carbon", seg_mats=["Carbon", "Paint"] + ["Paint"] * (len(rings) - 1))

    # floor and diffuser
    p.loft(x_loft_rings(FLOOR, N=24), "Carbon", cap_start="ngon", cap_end="ngon")

    # front wing: main plane across the car, a twisted flap each side, endplates
    main = [(0.00, 2.52, 0.075, 0.30, 3), (0.25, 2.52, 0.075, 0.33, 4),
            (0.60, 2.52, 0.080, 0.38, 6), (0.94, 2.50, 0.085, 0.40, 6)]
    wing(p, [(-y, *r) for y, *r in reversed(main[1:])] + main, "Paint")
    for s in (1, -1):
        flap = [(0.22, 2.30, 0.125, 0.14, 14), (0.60, 2.33, 0.135, 0.19, 22),
                (0.94, 2.33, 0.140, 0.20, 24)]
        wing(p, [(s * y, *r) for y, *r in flap][::s], "Paint")
        ep = [(2.56, 0.04), (2.56, 0.19), (2.46, 0.29), (2.06, 0.29), (1.99, 0.21), (1.99, 0.04)]
        plate(p, ep, s * 0.94, s * 0.955, "Paint")

    # rear wing: main plane, flap, endplates, one central pylon
    wing(p, [(-0.53, -2.30, 0.83, 0.30, 12), (0.53, -2.30, 0.83, 0.30, 12)], "Paint")
    wing(p, [(-0.53, -2.55, 0.92, 0.18, 35), (0.53, -2.55, 0.92, 0.18, 35)], "Paint")
    for s in (1, -1):
        ep = [(-2.24, 0.66), (-2.26, 0.88), (-2.32, 0.98), (-2.42, 1.04), (-2.55, 1.06),
              (-2.76, 1.06), (-2.76, 0.74), (-2.60, 0.62), (-2.36, 0.60)]
        plate(p, ep, s * 0.53, s * 0.545, "Paint")
    plate(p, [(-1.98, 0.30), (-2.12, 0.30), (-2.48, 0.86), (-2.32, 0.84), (-2.00, 0.40)],
          -0.01, 0.01, "Carbon")

    # rear rain light
    p.loft(x_loft_rings([(-2.17, 0.045, 0.24, 0.26, 0.28, 6, 6),
                         (-2.20, 0.045, 0.24, 0.26, 0.28, 6, 6)], per_seg=1, N=16),
           "LightRed", cap_start="ngon", cap_end="ngon")

    # suspension (static): wishbones, pushrods, track rods / driveshafts
    r = 0.014
    for s in (1, -1):
        f = lambda x, y, z: (x, s * y, z)
        # front
        for a, b in [((1.55, 0.63, 0.48), (1.80, 0.13, 0.40)), ((1.55, 0.63, 0.48), (1.30, 0.16, 0.47)),
                     ((1.55, 0.64, 0.18), (1.85, 0.10, 0.20)), ((1.55, 0.64, 0.18), (1.25, 0.17, 0.16)),
                     ((1.52, 0.60, 0.20), (1.45, 0.12, 0.50)), ((1.65, 0.62, 0.30), (1.68, 0.12, 0.30))]:
            tube(p, f(*a), f(*b), r, "Carbon")
        tube(p, f(1.55, 0.645, 0.17), f(1.55, 0.635, 0.49), 0.025, "Carbon")  # upright
        # rear
        for a, b in [((-1.55, 0.55, 0.47), (-1.25, 0.15, 0.50)), ((-1.55, 0.55, 0.47), (-1.85, 0.08, 0.40)),
                     ((-1.55, 0.56, 0.17), (-1.20, 0.16, 0.12)), ((-1.55, 0.56, 0.17), (-1.90, 0.09, 0.16)),
                     ((-1.50, 0.54, 0.19), (-1.65, 0.12, 0.45))]:
            tube(p, f(*a), f(*b), r, "Carbon")
        tube(p, f(-1.55, 0.12, 0.33), f(-1.55, 0.57, 0.33), 0.025, "Carbon")  # driveshaft
        tube(p, f(-1.55, 0.565, 0.16), f(-1.55, 0.555, 0.48), 0.025, "Carbon")  # upright

    sensors(p)
    return p


def sensors(p):
    # camera head on top of the airbox: a capsule on a short stalk, lens at the front
    xc, zc, rad, half = -0.14, 1.11, 0.085, 0.10
    st = []
    for i in range(7):  # rounded back half: x = centre - half - rad*cos
        a = math.pi / 2 * (1 - i / 6)
        rr = max(rad * math.cos(a), 0.006)
        st.append((xc - half - rad * math.sin(a), rr, zc - rr, zc, zc + rr, 2, 2))
    for i in range(1, 4):  # front, cut flat at 55 degrees for the lens
        a = math.radians(55) * i / 3
        rr = rad * math.cos(a)
        st.append((xc + half + rad * math.sin(a), rr, zc - rr, zc, zc + rr, 2, 2))
    rings = x_loft_rings(st, per_seg=1, N=24)
    lens = superellipse_ring(st[-1][0] + 0.003, 0, rad * 0.4, zc - rad * 0.4, zc, zc + rad * 0.4, 2, 2, 24)
    p.loft(rings + [lens], "Sensor", cap_start="fan", cap_end="fan", cap_mat="Glass",
           seg_mats=["Sensor"] * (len(rings) - 1) + ["Glass"])
    tube(p, (xc, 0, 0.96), (xc, 0, 1.06), 0.03, "Sensor", segs=12)
    for s in (1, -1):  # status lights on the back of the head
        p.loft(x_loft_rings([(xc - 0.13, 0.018, 1.135, 1.15, 1.165, 2, 2),
                             (xc - 0.10, 0.018, 1.135, 1.15, 1.165, 2, 2)],
                            per_seg=1, N=12, yc=s * 0.045),
               "LightRed", cap_start="ngon", cap_end="ngon")

    # lidar block on top of the cockpit cover, dark window at the front
    lid = [(0.71, 0.13, 0.64, 0.71, 0.78, 6, 6), (0.68, 0.14, 0.63, 0.71, 0.79, 6, 6),
           (0.52, 0.14, 0.63, 0.71, 0.79, 6, 6), (0.49, 0.13, 0.64, 0.71, 0.78, 6, 6)]
    p.loft(x_loft_rings(lid, per_seg=1, N=24), "Sensor", cap_start="ngon", cap_end="ngon",
           cap_mat="Glass")

    # antennas beside the airbox and on the head
    for s in (1, -1):
        tube(p, (0.02, s * 0.22, 0.68), (0.02, s * 0.22, 0.90), 0.006, "Sensor", segs=6)
        tube(p, (0.02, s * 0.22, 0.90), (0.02, s * 0.22, 0.91), 0.010, "Sensor", segs=6)
    tube(p, (xc - 0.06, 0, 1.18), (xc - 0.06, 0, 1.30), 0.005, "Sensor", segs=6)


# ---------------------------------------------------------------- wheels
def wheel_part(name, width, side):
    """side +1: outer face towards +Y (left wheels); -1 for the right."""
    p = Part(name)
    hw, R, rb, rs = width / 2, R_WHEEL, 0.172, 0.035
    prof = [(rb, -hw * 0.86), (0.235, -hw * 0.985), (R - rs - 0.03, -hw)]
    for i in range(5):  # shoulder
        a = -math.pi / 2 + (math.pi / 2) * i / 4
        prof.append((R - rs + rs * math.cos(a), -hw + rs + rs * math.sin(a)))
    prof.append((R, 0.0))
    prof += [(r, -y) for r, y in reversed(prof[:-1])]
    prof = [(r, side * y) for r, y in prof]
    p.loft(revolve(prof, 48), "Tyre", closed=True)

    rim = [(0.166, -hw * 0.80), (0.166, hw * 0.80), (0.176, hw * 0.86), (0.170, hw * 0.90),
           (0.150, hw * 0.84), (0.105, hw * 0.58), (0.072, hw * 0.52), (0.056, hw * 0.62),
           (0.036, hw * 0.66)]
    rim = [(r, side * y) for r, y in rim]
    p.loft(revolve(rim, 32), "Rim", cap_end="fan")
    return p


# ---------------------------------------------------------------- scene
def build():
    clear()
    root = empty("RaceCar", (0, 0, 0), size=0.5)
    body_part().build(parent=root)
    for tag, x, y, w, side in [("FL", XF, Y_FRONT, W_FRONT, 1), ("FR", XF, -Y_FRONT, W_FRONT, -1),
                               ("RL", XR, Y_REAR, W_REAR, 1), ("RR", XR, -Y_REAR, W_REAR, -1)]:
        pivot = empty("WheelPivot_" + tag, (x, y, R_WHEEL), parent=root)
        wheel_part("Wheel_" + tag, w, side).build(parent=pivot, sharp_deg=50)


def preview_setup():
    sc = bpy.context.scene
    cube = bpy.data.objects.get("Cube")
    if cube:
        cube.hide_set(True)
        cube.hide_render = True
    col = bpy.data.collections.get(PREVIEW)
    if not col:
        col = bpy.data.collections.new(PREVIEW)
        sc.collection.children.link(col)
    if "PreviewGround" not in bpy.data.objects:
        me = bpy.data.meshes.new("PreviewGround")
        bm = bmesh.new()
        bmesh.ops.create_grid(bm, x_segments=1, y_segments=1, size=12)
        bm.to_mesh(me)
        bm.free()
        g = bpy.data.objects.new("PreviewGround", me)
        m = bpy.data.materials.new("PreviewAsphalt")
        m.use_nodes = True
        m.node_tree.nodes["Principled BSDF"].inputs["Base Color"].default_value = srgb("#6E7073")
        m.node_tree.nodes["Principled BSDF"].inputs["Roughness"].default_value = 0.9
        me.materials.append(m)
        col.objects.link(g)
    if "PreviewSun" not in bpy.data.objects:
        l = bpy.data.lights.new("PreviewSun", "SUN")
        l.energy = 4.0
        l.angle = math.radians(3)
        o = bpy.data.objects.new("PreviewSun", l)
        o.rotation_euler = (math.radians(40), math.radians(10), math.radians(-35))
        col.objects.link(o)
    if "PreviewCam" not in bpy.data.objects:
        c = bpy.data.cameras.new("PreviewCam")
        c.lens = 50
        o = bpy.data.objects.new("PreviewCam", c)
        col.objects.link(o)
    old = bpy.data.objects.get("Light")
    if old:
        old.hide_render = True
    w = sc.world or bpy.data.worlds.new("World")
    sc.world = w
    w.use_nodes = True
    bg = w.node_tree.nodes.get("Background")
    bg.inputs["Color"].default_value = srgb("#C9D6E3")
    bg.inputs["Strength"].default_value = 0.8
    sc.camera = bpy.data.objects["PreviewCam"]
    sc.render.resolution_x, sc.render.resolution_y = 1200, 700
    sc.render.resolution_percentage = 100
    sc.view_settings.view_transform = "Standard"


def render_views(prefix, views):
    sc = bpy.context.scene
    cam = bpy.data.objects["PreviewCam"]
    out = []
    for name, pos, target, lens in views:
        cam.location = pos
        d = Vector(target) - Vector(pos)
        cam.rotation_euler = d.to_track_quat("-Z", "Y").to_euler()
        cam.data.lens = lens
        sc.render.filepath = f"{prefix}_{name}.png"
        bpy.ops.render.render(write_still=True)
        out.append(sc.render.filepath)
    return out


VIEWS = [
    ("front34", (5.2, 3.6, 1.7), (0.2, 0, 0.45), 40),
    ("side", (0, 8.5, 0.7), (0, 0, 0.5), 40),
    ("rear34", (-5.0, -3.8, 2.0), (-0.3, 0, 0.5), 40),
    ("top", (0, -0.4, 9.5), (0, 0, 0), 38),
]
