"""Original clothed adult meshes. Dimensions are in metres before stature scaling."""

from math import cos, exp, pi, sin

from mathutils import Vector

from .geometry import mix
from .rig import DIGITS, SIDES, finger, joints

# Per-character sRGB swatches, with reusable names for trim and stitching.
COLORS = {
    "skin": ("#905b40", "#e1ac8c", "#bb805c", "#b67c59"),
    "shade": ("#64382d", "#b57360", "#8f5845", "#835143"),
    "lip": ("#8d5548", "#b8675f", "#9e594d", "#914941"),
    "brow": ("#271b18", "#533a2c", "#392820", "#281e1a"),
    "hair": ("#231d1b", "#674632", "#342821", "#2e231f"),
    "cloth": ("#b5552f", "#337274", "#b8a789", "#86424c"),
    "rib": ("#873920", "#23595c", "#958267", "#642c3b"),
    "thread": ("#cb784a", "#65958e", "#e1cdad", "#b0676e"),
    "pants": ("#364353", "#424349", "#42566b", "#373e44"),
    "pocket": ("#303c49", "#393a3d", "#394d62", "#2b343d"),
    "seam": ("#596374", "#535355", "#67778a", "#505a60"),
    "shoe": ("#373536", "#d5d1bb", "#604230", "#545760"),
    "toe": ("#25282b", "#a4a18c", "#432e23", "#383940"),
    "sole": ("#aba394", "#e2e0d7", "#373432", "#b7b2a8"),
    "lace": ("#74736c", "#f6efdd", "#a37f50", "#928b80"),
}


def swatches(g, variant):
    for key, colors in COLORS.items():
        cloth = key in ("cloth", "rib", "pants", "pocket", "thread", "seam")
        rough = {"skin": 0.68, "hair": 0.70, "brow": 0.75, "shade": 0.68, "lip": 0.57}.get(
            key, 0.79 if cloth else 0.52
        )
        g.material(key, colors[variant], rough, cloth=cloth)
    g.material("zip", "#2c3031", 0.58)
    g.material("metal", "#9d9a8e", 0.26, metallic=0.74)
    g.material("undershirt", "#e6dfd0", 0.76, cloth=True)
    g.material("strap", "#45453b", 0.73, cloth=True)
    g.material("pack", "#6e6a54", 0.8, cloth=True)


def circle(n):
    return [2 * pi * i / n for i in range(n)]


def smooth_path(path, steps=3):
    result = []
    for i in range(len(path) - 1):
        a, b, c, d = [path[max(0, min(len(path) - 1, j))] for j in (i - 1, i, i + 1, i + 2)]
        for j in range(steps):
            t = j / steps
            result.append(
                tuple(
                    y + 0.5 * t * ((z - x) + t * ((2 * x - 5 * y + 4 * z - w) + t * (3 * y - 3 * z - x + w)))
                    for x, y, z, w in zip(a, b, c, d)
                )
            )
    return result + [tuple(path[-1])]


def stripe(g, rows, j, radius, mat, weights):
    g.pipe([r[j] for r in rows], radius, mat, weights, segments=5)


def shoe(g, s, side, variant):
    # Foot section rings follow the outline from heel to toe. Positive X is lateral on .L.
    name = "foot" + side
    first = len(g.verts)
    ankle = 0.13 * s
    boot = variant == 2

    def point(x, y, z):
        return (ankle + x - 0.047 * s * y, y, z)

    outline = [
        (0.064, 0.016, 0.0, 0.074),
        (0.056, 0.030, 0.0, 0.094),
        (0.036, 0.039, 0.0, 0.112),
        (-0.012, 0.042, 0.002, 0.126),
        (-0.050, 0.045, 0.005, 0.123),
        (-0.075, 0.048, 0.006, 0.107),
        (-0.111, 0.052, 0.003, 0.080),
        (-0.143, 0.053, 0.0, 0.067),
        (-0.172, 0.048, -0.003, 0.063),
        (-0.192, 0.035, -0.007, 0.058),
        (-0.202, 0.018, -0.008, 0.048),
        (-0.204, 0.003, -0.008, 0.042),
    ]
    path = smooth_path(outline, 2)

    def border(y, w, offset, h, scale, z, d):
        lift = 0.011 * (max(0.0, -y - 0.143) / 0.062) ** 2
        return point(offset * s + d * scale * w, y, z + lift)

    for z, mat in [((0.000, 0.004, 0.009), "toe"), ((0.008, 0.011, 0.021, 0.025), "sole")]:
        rows = []
        for k, h in enumerate(z):
            scale = 0.965 if k == 0 or k == len(z) - 1 else 1.014
            rows.append([border(*p, scale, h, d) for d in (-1, 1) for p in (path if d < 0 else path[::-1])])
        g.loft(rows, mat, name)
    upper = []
    for y, w, offset, h in path:
        hh = h + 0.034 * exp(-(((y - 0.014) / 0.059) ** 2)) if boot else h
        row = []
        for t in circle(28):
            # Superellipse sections with gently flattened sole.
            xt = (1 if cos(t) > 0 else -1) * abs(cos(t)) ** 0.80
            zt = (1 if sin(t) > 0 else -1) * abs(sin(t)) ** 0.74
            row.append(
                point(
                    offset * s + xt * w * (0.99 - 0.12 * max(0, zt)),
                    y,
                    0.020 + (hh - 0.020) * (0.5 + 0.5 * zt) + 0.006 * (max(0, -y - 0.14) / 0.063) ** 2,
                )
            )
        upper.append(row)
    g.loft(upper, "shoe", name)
    for j in (2, 12):
        stripe(g, upper[2:-3], j, 0.0017, "toe", name)
    # Raised toe cap and the stitched boundary where the vamp meets the quarters.
    tip = [[(x, y - 0.0008, z + 0.0016) for x, y, z in row] for row in upper[-9:]]
    g.loft(tip, "toe", name, caps=False)
    g.pipe(tip[0][:15], 0.001, "lace", name)
    for j in range(4):
        y = -0.049 - 0.016 * j

        def surface(yy, x):
            h = min(path, key=lambda v: abs(yy - v[0]))[3]
            hh = h + 0.034 * exp(-(((yy - 0.014) / 0.059) ** 2)) if boot else h
            return point(x, yy, hh + 0.0035 - abs(x) * 0.36)

        for d in (-1, 1):
            x = 0.021 * d
            q = [surface(y - 0.016 * t, x * (1 - 2 * t)) for t in (0, 0.25, 0.5, 0.75, 1)]
            g.pipe(q, 0.0018, "lace", name)
            g.ball(q[0], (0.0035, 0.0035, 0.0022), "metal", name, 8, 5)

    for i in range(first, len(g.verts)):
        g.weights[i] = mix(name, "toe" + side, (-g.verts[i][1] - 0.116) / 0.046)


def trouser(g, s, side, variant, phase):
    # Sections are listed from hem to waist, with extra folds around hips, knee and ankle.
    path = [
        (0.105, 0.057, 0.055, 0),
        (0.115, 0.058, 0.056, 0),
        (0.13, 0.060, 0.060, 0),
        (0.145, 0.064, 0.061, 0.004),
        (0.159, 0.060, 0.053, -0.001),
        (0.176, 0.065, 0.059, 0.003),
        (0.199, 0.059, 0.056, 0),
        (0.256, 0.061, 0.061, 0.004),
        (0.342, 0.068, 0.074, 0.010),
        (0.402, 0.067, 0.070, 0.005),
        (0.446, 0.064, 0.062, -0.004),
        (0.463, 0.071, 0.070, -0.004),
        (0.475, 0.066, 0.067, -0.005),
        (0.49, 0.069, 0.072, -0.007),
        (0.530, 0.074, 0.077, -0.005),
        (0.555, 0.071, 0.074, 0.000),
        (0.65, 0.080, 0.087, 0),
        (0.74, 0.088, 0.100, 0),
        (0.815, 0.095, 0.109, 0.004),
        (0.900, 0.101, 0.116, 0.004),
        (0.963, 0.096, 0.107, 0),
    ]
    thigh, shin = "thigh" + side, "shin" + side

    def weight(z):
        if z > 0.805:
            return mix(thigh, "pelvis", (z - 0.805) / 0.17)
        return mix(shin, thigh, (z - 0.415) / 0.174)

    def section(z, w, d, y):
        x = s * (0.13 - 0.038 * (z - 0.084) / 0.842)
        width = (0.96, 0.99, 1.02, 0.93)[variant]
        if variant in (1, 3) and z < 0.185:
            width *= 0.76 + 0.24 * (z - 0.105) / 0.080
        x *= min(1.0, 1.0 - max(z - 0.755, 0) * 0.60)
        row = []
        for a in circle(32):
            soft = 0.004 * (exp(-(((z - 0.155) / 0.06) ** 2)) + exp(-(((z - 0.48) / 0.065) ** 2)))
            wave = 0.0018 * cos(7 * a + 13 * z + phase) + soft * sin(3 * a + 71 * z + phase)
            row.append(
                (
                    x + (w * width + wave) * cos(a),
                    y + (d + wave) * sin(a),
                    z + soft * 1.8 * sin(a + phase) + 0.002 * cos(3 * a + phase),
                )
            )
        return row

    path = smooth_path(path, 3)
    rows = [section(*p) for p in path]
    ws = [weight(p[0]) for p in path]
    g.loft(rows, "pants", ws)
    stripe(g, rows, 0 if s > 0 else 16, 0.00135, "seam", ws)
    edge = [[(x * 1.002, y * 1.029, z) for x, y, z in r] for r in rows[:5]]
    g.loft(edge, "pocket", "shin" + side, caps=False)
    # Work trousers feature a flap pocket following the lateral thigh surface.
    if variant in (0, 2):
        part = [(r, w) for r, w, p in zip(rows, ws, path) if 0.602 < p[0] < 0.82]
        patch = [
            [
                (r[j % 32][0] + s * 0.005, r[j % 32][1], r[j % 32][2])
                for j in range((0 if s > 0 else 16) - 4, (0 if s > 0 else 16) + 5)
            ]
            for r, w in part
        ]
        pw = [w for r, w in part]
        g.loft(patch, "pocket", pw, caps=False, closed=False)
        g.pipe(patch[0], 0.0015, "seam", pw[0])
        for j in (0, -1):
            stripe(g, patch, j, 0.0017, "seam", pw)
        g.pipe(patch[-2], 0.0023, "seam", pw[-2])
        g.ball(patch[-2][4], (0.003, 0.006, 0.006), "zip", pw[-2], 10, 5)
    shoe(g, s, side, variant)


def hand(g, s, side):
    h = "hand" + side
    _, _, wrist, palm = joints(s)
    path = (
        (0.013, 0.027, 0.032),
        (-0.017, 0.026, 0.033),
        (-0.050, 0.021, 0.043),
        (-0.074, 0.019, 0.044),
        (-0.094, 0.017, 0.041),
        (-0.101, 0.008, 0.036),
    )
    rows = []
    ws = []
    for z, x, y in smooth_path(path):
        center = wrist + (palm - wrist) * (-z / 0.096)
        rows.append(
            [
                (center.x + x * cos(a), center.y + y * sin(a), center.z + 0.26 * s * x * cos(a))
                for a in circle(24)
            ]
        )
        ws.append(mix("forearm" + side, h, (-z + 0.015) / 0.045))
    g.loft(rows, "skin", ws, reverse=True)
    for j, name in enumerate(DIGITS):
        k, m, t = finger(s, j)
        r = (0.0106, 0.0108, 0.0098, 0.0089)[j]
        w1, w2 = name + side, name + "_tip" + side
        pts = [
            k + Vector((0, 0, 0.012)),
            k,
            k.lerp(m, 0.56),
            m,
            m.lerp(t, 0.37),
            m.lerp(t, 0.8),
            t,
            t + Vector((0.0, 0.0, -0.004)),
        ]
        g.pipe(
            pts,
            [r * i for i in (1.0, 1.0, 0.90, 0.94, 0.82, 0.77, 0.63, 0.22)],
            "skin",
            [h, w1, w1, mix(w1, w2, 0.5), w2, w2, w2, w2],
            12,
        )
        g.ball(t + Vector((s * 0.005, 0, 0.006)), (0.002, 0.005, 0.006), "lip", w2, 8, 5)
    thumb = wrist + Vector((0, -0.025, -0.024))
    end = palm + Vector((-0.023 * s, -0.073, 0.022))
    p = thumb.lerp(end, 0.52) + Vector((-0.008 * s, 0, 0))
    g.pipe(
        [thumb, p, p.lerp(end, 0.67), end, end + Vector((0, -0.006, -0.005))],
        [0.021, 0.015, 0.012, 0.010, 0.004],
        "skin",
        [h] + ["thumb" + side] * 4,
        14,
    )


def sleeve(g, s, side, variant, phase):
    a, b, c, _ = joints(s)
    upper, lower = "upper_arm" + side, "forearm" + side

    def weight(t):
        if t < 0.3:
            return mix("chest", upper, (t + 0.17) / 0.46)
        return mix(upper, lower, (t - 0.71) / 0.57)

    def section(t, r, scale=1.0):
        along = (b - a if t < 1 else c - b).normalized()
        origin = a.lerp(b, t) if t < 1 else b.lerp(c, t - 1)
        u = Vector((-along.z, 0, along.x)).normalized()
        v = u.cross(along)
        points = []
        for angle in circle(28):
            wrinkle = 0.0017 * cos(4 * angle + phase + t * 12) + 0.0011 * cos(7 * angle - 6 * t)
            wave = 0.0055 * sin(angle + t * 4 + phase)
            points.append(
                origin
                + u * ((scale * r + wrinkle) * cos(angle))
                + v * ((1.06 * scale * r + wrinkle) * sin(angle))
                + along * wave
            )
        return points

    path = [
        (-0.145, 0.025),
        (-0.106, 0.048),
        (-0.025, 0.066),
        (0.084, 0.074),
        (0.25, 0.071),
        (0.53, 0.063),
        (0.64, 0.064),
        (0.76, 0.060),
        (0.81, 0.062),
        (0.87, 0.058),
        (0.94, 0.060),
        (1.0, 0.060),
        (1.06, 0.055),
        (1.14, 0.062),
        (1.29, 0.057),
        (1.51, 0.050),
        (1.68, 0.047),
        (1.75, 0.048),
        (1.81, 0.043),
        (1.87, 0.048),
        (1.905, 0.041),
    ]
    if variant == 2:
        path = [p for p in path if p[0] < 0.88]
        raw = smooth_path(
            [(0.76, 0.052), (0.96, 0.046), (1.1, 0.048), (1.28, 0.048), (1.65, 0.036), (2.04, 0.029)]
        )
        g.loft([section(t, r) for t, r in raw], "skin", [weight(t) for t, r in raw], reverse=True)
    scale = (0.97, 0.92, 0.96, 0.90)[variant]
    smooth = smooth_path(path)
    rows = [section(t, r, scale) for t, r in smooth]
    ws = [weight(t) for t, r in smooth]
    g.loft(rows, "cloth", ws, reverse=True)
    stripe(g, rows, 2 if s > 0 else 12, 0.00115, "rib", ws)
    if variant == 0:
        j = 0 if s > 0 else 14
        band = [[r[(k + j) % 28] + Vector((s * 0.002, 0, 0)) for k in range(-3, 4)] for r in rows[10:18]]
        g.loft(band, "rib", ws[10:18], reverse=True, caps=False, closed=False)
        g.pipe(band[-1], 0.00135, "thread", ws[17])
    if variant == 2:
        cuff = [(0.76, 0.064), (0.78, 0.070), (0.825, 0.068), (0.86, 0.073), (0.95, 0.068), (0.97, 0.065)]
    else:
        cuff = [(1.88, 0.040), (1.89, 0.042), (1.96, 0.040), (2.014, 0.037), (2.02, 0.035)]
    bands = [section(t, r, scale) for t, r in cuff]
    g.loft(bands, "rib", [weight(t) for t, r in cuff], reverse=True)
    g.pipe(bands[-2] + [bands[-2][0]], 0.0011, "thread", weight(cuff[-2][0]))
    hand(g, s, side)


def core_weight(z):
    if z < 1.14:
        return mix("pelvis", "spine", (z - 0.966) / 0.135)
    return mix("spine", "chest", (z - 1.145) / 0.176)


def torso(g, variant, phase):
    female = variant in (1, 3)
    hood = variant in (0, 1)

    def section(z, w, d, y):
        waist = exp(-(((z - 1.103) / 0.127) ** 2))
        chest = exp(-(((z - 1.315) / 0.081) ** 2))
        cloth = exp(-(((z - 1.038) / 0.14) ** 2))
        out = []
        for t in circle(64):
            wave = 0.0028 * cos(11 * t + phase + 4 * z) + 0.001 * sin(21 * t + phase + z * 7)
            fold = 0.004 * cloth * sin(55 * z + 4 * t + phase)
            x = (w * (0.956 if female else 1.0) - waist * (0.012 if female else 0) + wave + fold) * cos(t)
            bust = (0.025 if female else 0.006) * chest * max(0, -sin(t)) ** 4
            yy = y + (d + wave + fold) * sin(t) - bust
            zz = z + (0.003 + 0.009 * cloth) * sin(3 * t + phase + 8 * z) * min(1, (1.50 - z) * 12)
            out.append((x, yy, zz))
        return out

    # The hip yoke bridges the leg panels. The neck stays attached during head rotation.
    base = [
        (0.824, 0.130, 0.082),
        (0.867, 0.170, 0.108),
        (0.921, 0.184, 0.119),
        (0.991, 0.167, 0.106),
        (1.008, 0.151, 0.09),
    ]
    g.loft([[(w * cos(t), 0.011 + d * sin(t), z) for t in circle(40)] for z, w, d in base], "pants", "pelvis")
    profile = [
        (1.400, 0.096, 0.074, 0.004),
        (1.46, 0.080, 0.065, 0.005),
        (1.51, 0.052 if female else 0.059, 0.054, 0.008),
        (1.55, 0.048 if female else 0.054, 0.059, 0.012),
        (1.597, 0.059, 0.066, 0.014),
    ]
    g.loft(
        [[(w * cos(t), y + d * sin(t), z) for t in circle(36)] for z, w, d, y in profile],
        "skin",
        ["chest", mix("chest", "neck", 0.6), "neck", mix("neck", "head", 0.45), "head"],
    )
    path = [
        (0.917, 0.192, 0.134, 0),
        (0.931, 0.195, 0.137, 0),
        (0.973, 0.199, 0.140, 0.001),
        (0.997, 0.206, 0.138, 0.002),
        (1.022, 0.197, 0.131, 0),
        (1.055, 0.199, 0.133, 0),
        (1.125, 0.185, 0.123, 0.002),
        (1.181, 0.185, 0.120, 0.003),
        (1.240, 0.194, 0.121, 0.004),
        (1.33, 0.215, 0.125, 0.006),
        (1.385, 0.226, 0.119, 0.007),
        (1.424, 0.222, 0.108, 0.007),
        (1.448, 0.193, 0.091, 0.006),
        (1.469, 0.129, 0.076, 0.004),
        (1.477, 0.077, 0.064, 0.004),
    ]
    path = smooth_path(path, 4)
    rows = [section(*p) for p in path]
    ws = [core_weight(p[0]) for p in path]
    g.loft(rows, "cloth", ws)
    hem = [[(x * 1.012, y * 1.016, z) for x, y, z in row] for row in rows[:7]]
    g.loft(hem, "rib" if variant != 2 else "cloth", ws[:7], caps=False)
    g.pipe(hem[1] + hem[1][:1], 0.00125, "thread", ws[1])
    for k in (0, 32):
        stripe(g, rows, k, 0.0014, "rib", ws)

    # Tapered pocket panels lie on the same changing torso cross-section.
    def panel(i0, i1, j0, j1, material, offset=0.004, tilt=0):
        idx = [i for i, p in enumerate(path) if i0 <= p[0] <= i1]
        patch, weights = [], []
        for i in idx:
            pts = []
            for k in range(j0, j1 + 1):
                x, y, z = rows[i][k]
                pts.append((x * 1.016, y - offset, z + tilt * (k - j0) / (j1 - j0)))
            patch.append(pts)
            weights.append(ws[i])
        g.loft(patch, material, weights, caps=False, closed=False)
        for j in (0, -1):
            stripe(g, patch, j, 0.0013, "rib", weights)
        for j in (0, -1):
            g.pipe(patch[j], 0.0011, "thread", weights[j])
        return patch

    if variant in (0, 2):
        stripe(g, rows, 48, 0.006, "zip" if variant == 0 else "rib", ws)
        if variant == 0:
            zipline = [(x, y - 0.005, z) for x, y, z in [r[48] for r in rows]]
            g.pipe(zipline, 0.0016, "metal", ws)
            x, y, z = zipline[-7]
            g.ball((x, y - 0.007, z), (0.006, 0.005, 0.009), "metal", "chest")
            g.pipe([(x, y - 0.008, z), (x + 0.01, y - 0.018, z - 0.039)], 0.003, "zip", "chest")
            for j in (41, 55):
                line = [r[j] for r in rows[5:25]]
                g.pipe(line, 0.0043, "rib", ws[5:25])
                g.ball(line[-1], (0.005, 0.005, 0.011), "zip", ws[24])
            # Shell jacket breast pocket.
            outline = [r[52] for r in rows[33:43]]
            g.pipe(outline, 0.0042, "rib", ws[33:43])
            g.ball(outline[-1], (0.005, 0.005, 0.008), "zip", ws[42])
            for j in (47, 49):
                stripe(g, rows, j, 0.0013, "thread", ws)
        else:
            for r, w in zip(rows[3::7], ws[3::7]):
                x, y, z = r[48]
                g.ball((x, y - 0.007, z), (0.006, 0.0025, 0.006), "zip", w, 12, 6)
            for start in (38, 50):
                pocket = panel(1.216, 1.355, start, start + 7, "cloth")
                g.pipe(pocket[-2], 0.003, "rib", "chest")
                g.ball(pocket[-2][3], (0.006, 0.004, 0.006), "zip", "chest", 12, 6)
    if variant == 1:
        patch = panel(0.963, 1.120, 40, 56, "cloth")
        for j in (0, -1):
            stripe(g, patch, j, 0.0045, "rib", [core_weight(r[j][2]) for r in patch])
    if hood:
        # The hood is folded on the upper back, with a rolled front opening.
        g.ball((0, 0.099, 1.405), (0.159, 0.087, 0.108), "cloth", "chest", 36, 18)
        for size, offset, m in ((1.0, 0.0, "cloth"), (0.88, 0.018, "rib")):
            pts = [
                (
                    0.117 * size * cos(t),
                    0.106 * size * sin(t) + 0.015,
                    1.467 + 0.044 * sin(t) + 0.008 * sin(3 * t + 1.0) + offset,
                )
                for t in circle(56)
            ]
            g.pipe(
                pts + pts[:1],
                [(0.025 + 0.003 * cos(5 * t)) * size for t in circle(56) + [0.0]],
                m,
                "chest",
                12,
            )
        if variant == 1:
            for s in (1, -1):
                chain = [
                    (0.042 * s, -0.098, 1.449),
                    (0.045 * s, -0.126, 1.406),
                    (0.036 * s, -0.145, 1.353),
                    (0.037 * s, -0.152, 1.315 + s * 0.016),
                ]
                g.pipe(chain, 0.0028, "undershirt", "chest")
                g.ball(chain[-1], (0.0035, 0.004, 0.008), "zip", "chest")
    else:
        mat = "rib"
        neckrows = [
            [(w * cos(t), 0.005 + d * sin(t), z + 0.013 * sin(t)) for t in circle(40)]
            for z, w, d in ((1.466, 0.116, 0.081), (1.477, 0.091, 0.076), (1.488, 0.069, 0.063))
        ]
        g.loft(neckrows, mat, "chest", caps=False)
        if variant == 2:
            for s in (1, -1):
                rows = [
                    [(0.027 * s, -0.112, 1.420), (0.065 * s, -0.138, 1.385), (0.109 * s, -0.097, 1.438)],
                    [(0.043 * s, -0.062, 1.483), (0.078 * s, -0.044, 1.506), (0.111 * s, -0.030, 1.470)],
                ]
                g.loft(rows, "cloth", "chest", caps=False, closed=False, reverse=s < 0)
                g.pipe(rows[0], 0.0017, "thread", "chest")


def add_body(g, variant, phase):
    swatches(g, variant)
    torso(g, variant, phase)
    for s, side in SIDES:
        trouser(g, s, side, variant, phase + s)
        sleeve(g, s, side, variant, phase + s)
