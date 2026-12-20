"""Procedural adult head geometry. Coordinates are millimetres from the chin plane."""

from bisect import bisect_right
from math import cos, exp, pi, sin, sqrt
from random import Random

# Cross sections of the mandible, maxilla and cranial vault.
# Height, half-width, front projection, occipital extent
_SECTIONS = (
    (0, 5, 75, -64),
    (3, 20, 85, -48),
    (8, 30, 90, -27),
    (16, 42, 93, -7),
    (27, 52, 92, 11),
    (40, 58, 92, 31),
    (56, 61, 92, 65),
    (73, 65, 90, 87),
    (94, 71, 89, 99),
    (115, 72, 87, 104),
    (131, 72, 91, 104),
    (151, 74, 89, 100),
    (171, 75, 84, 92),
    (187, 70, 74, 81),
    (202, 58, 55, 70),
    (216, 43, 37, 55),
    (226, 23, 16, 34),
    (230, 0, -9, 9),
)
_HEIGHTS = [s[0] for s in _SECTIONS]


def _section(z):
    """Smooth, interpolating loft over nonuniform profile samples."""
    i = max(0, min(len(_SECTIONS) - 2, bisect_right(_HEIGHTS, z) - 1))
    a, b = _SECTIONS[i : i + 2]
    prev, nex = _SECTIONS[max(i - 1, 0)], _SECTIONS[min(i + 2, len(_SECTIONS) - 1)]
    dz = b[0] - a[0]
    t = max(0, min(1, (z - a[0]) / dz))
    return tuple(
        a[k]
        + (b[k] - a[k]) * t * t * (3 - 2 * t)
        + dz
        * t
        * (1 - t)
        * ((1 - t) * (b[k] - prev[k]) / (b[0] - prev[0]) - t * (nex[k] - a[k]) / (nex[0] - a[0]))
        for k in range(1, 4)
    )


def _nose(x, z, strong):
    tip = 1.02 if strong else 0.96
    w = 10 if strong else 8.5
    return (
        15 * exp(-((x / w) ** 2) - ((z - 98) / 31) ** 2)
        + 20 * tip * exp(-((x / 11) ** 2) - ((z - 79) / 12) ** 2)
        + 13 * exp(-(((x - 12) / 6) ** 2) - ((z - 74) / 6) ** 2)
        + 7 * exp(-((x / 4) ** 2) - ((z - 69) / 6) ** 2)
    )


def _brow(u):
    return 133 + 4.2 * sin(3.3 * u**1.5) - 4 * u * u


def add_head(g, variant):
    """Generate a rigidly weighted head with opaque hair and visible ear folds."""
    rnd = Random(4801 + variant)
    male = variant in (0, 2)
    w = (1.035, 0.953, 1.02, 0.97)[variant]
    eye = (32, 30.5, 31, 30.8)[variant]
    lips = (27, 22, 25, 24)[variant]
    g.material("iris", ("#46362b", "#52554c", "#594839", "#493329")[variant], 0.41)
    g.material("eye_white", "#c8bdb0", 0.46)
    g.material("pupil", "#211a19", 0.41)
    g.material("crease", ("#371e1a", "#743e38", "#482c24", "#5d3123")[variant], 0.65)
    g.material("hair_light", ("#362d28", "#694333", "#53473d", "#42312b")[variant], 0.69)

    # Avoid large corneal highlights washing out dark pupils in overcast lighting.
    for mat, level in (("pupil", 0.04), ("iris", 0.1), ("eye_white", 0.17)):
        bsdf = g.materials[mat].node_tree.nodes.get("Principled BSDF")
        bsdf.inputs["Specular IOR Level"].default_value = level

    def point(x, y, z):
        return (x * 0.001, y * 0.001, 1.52 + z * 0.001)

    def strip(grid, mat, flip=False, chin=False):
        cols = len(grid[0])
        fs = []
        # Weld wrap seams and use triangles at the two scalp poles.
        verts = {}
        ids = [verts.setdefault(tuple(round(c, 8) for c in v), len(verts)) for r in grid for v in r]
        if chin:
            fs.append(tuple(reversed(ids[: cols - 1])))
        for row in range(len(grid) - 1):
            for col in range(cols - 1):
                a = row * cols + col
                f = tuple(dict.fromkeys((ids[a], ids[a + 1], ids[a + cols + 1], ids[a + cols])))
                if len(f) >= 3:
                    fs.append(f[::-1] if flip else f)
        g.add(list(verts), fs, mat, "head")

    def line(pts, radius, mat="hair"):
        r = [v * 0.001 for v in radius] if isinstance(radius, list) else radius * 0.001
        g.pipe(pts, r, mat, "head", segments=5)

    def disc(x, z, h, d, mat, offset=1.0):
        grid = []
        for j in (-1, 0, 1):
            row = []
            for i in range(-5, 6):
                u = i / 5
                xx, zz = x + h * u, z + d * j * sqrt(1.001 - u * u)
                row.append(point(xx, surface(xx, zz) - offset, zz))
            grid.append(row)
        strip(grid, mat)

    def section(z):
        width, front, back = _section(z)
        if not male and z < 85:
            width *= (1 - 0.14 * (1 - z / 85)) if variant == 1 else (0.985 + 0.015 * z / 85)
            front -= 2 * max(0, (40 - z) / 40)
        width *= 1 + (0.045, 0.01, -0.04, 0.08)[variant] * exp(-(((z - 65) / 36) ** 2))
        return width * w, front, back

    def projection(x, z, c, front, back):
        # Flatten the front of the skull relative to an ellipse.
        mid = (back - front) * 0.5
        radius = (back + front) * 0.5
        if c <= 0:
            return mid - radius * c
        y = mid - radius * (c + 0.57 * c * (1 - c) * exp(-(((z - 93) / 90) ** 4)))
        if z < 5 or z > 172:
            return y
        x = abs(x + (1.07, -0.6, -1.35, 0.4)[variant] * sin(z / 29))
        bridge = (1.18, 0.92, 0.98, 1.045)[variant]
        d = (
            (4, 5, 4.75, 5.5)[variant]
            * exp(-(((x - 41) / 24) ** 2) - ((z - 93) / 21) ** 2)  # malar prominence
            - (6.5 if male else 5) * exp(-(((x - eye) / 22) ** 2) - ((z - 117) / 13) ** 2)  # orbit
            + 5.8 * exp(-(((x - eye) / 13) ** 2) - ((z - 116) / 8) ** 2)  # eyeball
            + 1.25 * exp(-(((x - eye) / 15) ** 2) - ((z - 108) / 2.1) ** 2)
            - 0.7 * exp(-(((x - eye) / 15) ** 2) - ((z - 106) / 1.9) ** 2)
            + (0.8, 2.4, 0.6, 3.6)[variant] * exp(-(((x - 41) / 17) ** 2) - ((z - 73) / 27) ** 2)
            + (4.1 if male else 3.2) * exp(-(((x - 24) / 26) ** 2) - ((z - 132) / 8) ** 2)
            + _nose(x / bridge, z + (0, -2, 2, 0)[variant], male or variant == 3)
            + 4.5 * exp(-((x / 23) ** 2) - ((z - 49) / 17) ** 2)
            - 1.2 * exp(-((x / 3) ** 2) - ((z - 59) / 8) ** 2)
            - (1.6 if male else 0.96)
            * exp(-(((x - (18 + (69 - z) * 0.28)) / 3.6) ** 2) - ((z - 57) / 14) ** 2)
            - 2 * exp(-((x / 21) ** 2) - ((z - 31) / 5) ** 2)
            + 1.9 * exp(-((x / 16) ** 2) - ((z - 17) / 9) ** 2)
        )
        return y - d * min(1, c * 2)

    def surface(x, z):
        r, f, b = section(z)
        return projection(x, z, sqrt(max(0, 1 - (x / max(0.001, r)) ** 2)), f, b)

    def shell(a, z):
        r, f, b = section(z)
        x = r * sin(a)
        return (x, projection(x, z, cos(a), f, b), z)

    # Densest sampling on the central features.
    angles = [i * pi / 32 for i in range(-32, -8)] + [i * pi / 144 for i in range(-36, 36)]
    angles += [i * pi / 32 for i in range(8, 33)]
    heights = [0, 1, 3, 6, 10, 15, 21, 27, 31] + list(range(34, 141, 2))
    heights += [146, 153, 161, 169, 177, 185, 193, 201, 209, 216, 221, 225, 228, 230]
    strip([[point(*shell(a, z)) for a in angles] for z in heights], "skin", chin=True)

    # Closed lips with a subtle cupid's bow and neutral tension.
    mouth = []
    for j in (-1, -0.5, -0.08, 0.5, 1):
        row = []
        for i in range(-14, 15):
            u = i / 14
            x = u * lips
            edge = 1.002 - u * u
            h = 5.1 + 1.1 * exp(-(((abs(u) - 0.25) / 0.2) ** 2)) - 1.8 * abs(u) if j > 0 else 6.0
            h *= (1.29, 1.01, 0.90, 1.2)[variant]
            z = 46.5 - 0.88 * u * u + 0.68 * u + 0.8 * cos(u * 9) * edge + j * h * edge
            row.append(point(x, surface(x, z) - 0.42 - edge * (2 + 3 * sin(pi * abs(j)) - 1.8 * abs(j)), z))
        mouth.append(row)
    strip(mouth, "lip")
    line(mouth[2], 0.56, "crease")

    for s in (-1, 1):
        disc((11, 9, 10, 10)[variant] * s, (70, 72, 68, 70)[variant], 3.6, 1.3, "crease", 0.67)

        # Eyelids clip the iris and pupil at the same boundaries as the sclera.
        def eyelid(u, v, s=s):
            x = s * (eye + 14.2 * u)
            z = (
                116
                + (1.0, 1.2, 0.7, 1.65)[variant] * u
                + (1.001 - u * u) ** 0.8 * (0.89 + 0.26 * s + v * (4.38, 4.82, 4.36, 4.84)[variant])
            )
            return x, z

        def gaze(u, v, offset):
            x, z = eyelid(u, v)
            return point(x, surface(x, z) - offset, z)

        us = [i / 10 for i in range(-10, 11)]
        strip([[gaze(u, j / 4, 1.25) for u in us] for j in range(-4, 5)], "eye_white", s < 0)
        for size, mat, off in ((5.95, "iris", 1.6), (3.15, "pupil", 1.9)):
            grid = []
            for j in range(-5, 6):
                row = []
                for i in range(-9, 10):
                    u = size * i / 127.8
                    k = size * sqrt(max(0, 1 - (i / 9) ** 2)) * 0.999
                    x, lo = eyelid(u, -1)
                    _, hi = eyelid(u, 1)
                    z = min(hi, 116 + k) * (0.5 + 0.1 * j) + max(lo, 116 - k) * (0.5 - 0.1 * j)
                    row.append(point(x, surface(x, z) - off, z))
                grid.append(row)
            strip(grid, mat, s < 0)
        # Tiny catch light on each cornea, anchored to the same side of both irises.
        disc(s * eye - 1.65, 117.82, 0.69, 0.64, "eye_white", 2.08)
        for v in (-1, 1):
            line([gaze(u, v, 1.45) for u in us], 0.77 if v > 0 else 0.54, "brow" if v > 0 else "shade")
            # Skin rolls bridge the eyelid to the orbital rim.
            grid = [
                [gaze(u, v * (1 + inc), d) for u in us]
                for inc, d in ((0.04, 1.17), (0.41, 1.22), (0.65, 0.64), (0.89, 0.09))
            ]
            strip(grid, "skin", s * v < 0)
        line([gaze(u, 1.95, 0.29) for u in us[2:-2]], 0.4, "shade")
        grid = []
        for j in (-1, 0, 1):
            row = []
            for i in range(18):
                u = i / 17
                x = s * (12 + 42 * u)
                z = _brow(u) + 0.72 * s + (0.0, 1.35, -1.4, 1.9)[variant]
                z += j * (3.5 if male else 2.3) * (1.04 - u * u) * (0.17 + 0.83 * min(u / 0.13, 1.0))
                row.append(point(x, surface(x, z) - 0.78, z))
            grid.append(row)
        strip(grid, "brow", s < 0)
        for i in range(20):
            u = i / 23
            x = s * (12 + 42 * u)
            z = _brow(u) + 0.72 * s + (0.0, 1.35, -1.4, 1.9)[variant] - rnd.uniform(1, 3) * (1 - u)
            line(
                [point(x, surface(x, z) - 0.97, z), point(x + 4 * s, surface(x + 4 * s, z + 3) - 1, z + 3)],
                0.27,
                "brow",
            )

        # Auricle, concha and tragus.
        ear = w * 73
        g.ball(point(s * ear, -1, 104), (0.012, 0.015, 0.029), "skin", "head")
        g.ball(point(s * (ear + 8), -6, 105), (0.004, 0.009, 0.016), "shade", "head")
        line(
            [point(s * (ear + 9), -3 + 10 * cos(i * 0.18), 105 + 23 * sin(i * 0.18)) for i in range(-7, 23)],
            2.3,
            "skin",
        )
        line(
            [point(s * (ear + 11), y, z) for y, z in ((-5, 91), (-1, 97), (1, 106), (0, 113), (-4, 119))],
            1.8,
            "skin",
        )
        g.ball(point(s * (ear + 5), -13, 101), (0.005, 0.004, 0.007), "skin", "head")

    # Opaque hair follows a separate scalp. The hairline falls behind each ear.
    def scalp(a, t, lift=0):
        f = cos(a)
        nape = 76 if variant in (0, 2) else 55
        lower = nape + 49 * (1 + f)
        if f > 0.25:
            lower = max(lower, 152 + 21 * f - 28 * exp(-(((f - 0.36) / 0.21) ** 2)))
        lower += (9, 4, 16, 8)[variant] * max(f, 0)
        lower += (2.1 * sin(5 * a) + 1.6 * sin(11 * a)) * (1 if variant != 2 else 1.4)
        if variant == 2:
            lower += 12 * exp(-(((abs(a) - 0.61) / 0.31) ** 2))
        if variant == 3:
            lower -= 12 * sin(2 * a + 0.5)
        z = lower + (230 - lower) * sin(t * pi / 2)
        x, y, _ = shell(a, z)
        q = 0.94 + (0.11 * sin(21 * a + 4 * t) + 0.08 * sin(39 * a - 6 * t)) * (1 - t)
        q *= (4.0, 10, 4.1, 14)[variant]
        if variant == 0:
            # The short crop has a millimetre-scale surface grain and tapered sides.
            q += (
                sin(53 * a + 7 * sin(16 * t)) + cos(98 * t - 5 * sin(29 * a)) + sin(118 * a + 3 * sin(23 * t))
            ) * 0.87 * min(1, (1 - t) * 10) + 2 * t
        if variant == 2:
            q += 9 * max(f, 0) * sin(pi * t)
        depth = (q + lift) * min(1, 0.23 + t * 8)
        return point(
            x + sin(a) * depth * cos(t * pi / 2),
            y - cos(a) * depth * cos(t * pi / 2),
            z + depth * sin(t * pi / 2),
        )

    n, m = (94, 55) if variant == 0 else (55, 16)
    strip([[scalp(k * pi / n, j / m) for k in range(-n, n + 1)] for j in range(m + 1)], "hair")
    for i in range((0, 99, 85, 75)[variant]):
        a = rnd.uniform(-pi, pi)
        t = rnd.uniform(-0.015, 0.02)
        end = rnd.uniform(0.61, 0.95)
        points = []
        for j in range(9):
            u = j / 8
            drift = (0.08, 0.52, 0.67, 0.41)[variant] * sin(a + 0.6) * u
            if variant == 3:
                drift += 0.06 * sin(6 * u * pi + a)
            points.append(scalp(a + drift, t + (end - t) * u, 0.48 - 2 * (2 * u - 1) ** 8))
        line(points, rnd.uniform(0.5, 1.68), "hair_light" if i % 6 == 0 else "hair")

    if variant == 3:
        for s in (-1, 1):
            for i in range(14):
                phase = rnd.uniform(-1, 1)
                points = []
                length = rnd.uniform(92, 140) - s * 10
                for j in range(13):
                    t = j / 12
                    x = (67 + 6 * phase + 9 * t + (4 + 2 * t) * sin(11 * t + phase + s)) * s
                    y = -24 + 10 * phase - 8 * cos(11 * t + phase + s)
                    z = 171 - length * t + 8 * phase
                    points.append(point(x, y, z))
                radius = rnd.uniform(2.4, 3.6)
                line(
                    points,
                    [0.55 + radius * (1 - (j / 12) ** 5) for j in range(13)],
                    "hair_light" if i % 6 == 0 else "hair",
                )

    if variant in (1, 3):
        z = 185 if variant == 1 else 145
        g.ball(point(0, 94, z), (0.055, 0.054, 0.055), "hair", "head")
        for k in range(34):
            a = k * pi / 17
            line(
                [
                    point(
                        52 * sin(a + 0.6 * t) * cos(t), 94 + 52 * sin(t), z + 52 * cos(a + 0.6 * t) * cos(t)
                    )
                    for t in (-1.25, -1, -0.67, -0.33, 0, 0.33, 0.67, 1, 1.25)
                ],
                rnd.uniform(2.0, 5.3),
                "hair" if k % 6 else "hair_light",
            )
        for s in (-1, 1):
            line(
                [
                    point(s * x, y, h)
                    for x, y, h in ((64, -41, 152), (68, -33, 140), (69, -29, 127), (68, -25, 117))
                ],
                2.8,
                "hair",
            )

    if variant == 2:
        # Beard follows the mandibular silhouette. Leave the lips uncovered.
        grid = []
        for j in range(15):
            row = []
            for i in range(-40, 41):
                a = i * 0.037
                t = abs(a)
                low = 1 + 10 * t * t
                high = 33 + 33 * t**2.7 + 8 * exp(-((t / 0.19) ** 2)) + 12 * exp(-(((t - 0.61) / 0.22) ** 2))
                high += 0.8 * sin(i * 2.3)
                z = low + (high - low) * j / 14
                x, y, _ = shell(a, z)
                d = 0.56 + 10 * (1 - j / 14) + rnd.uniform(0, 2)
                row.append(point(x + sin(a) * d, y - cos(a) * d, z - d * 0.55))
            grid.append(row)
        strip(grid, "hair")
        for i in range(84):
            a = rnd.randrange(1, 79)
            j = rnd.randrange(4, 15)
            line(
                [grid[k][a] for k in range(j, j - 5, -1)],
                [0.16, 0.59, 0.68, 0.48, 0.1],
                "hair" if i % 4 else "hair_light",
            )
        for s in (-1, 1):
            grid = []
            for j in range(5):
                row = []
                for i in range(19):
                    u = i / 18
                    x = s * (0.05 + 29 * u)
                    z = 51 + 10 * j / 4 - 14 * u**3 + 1.1 * sin(i * 2 + j * 0.2)
                    row.append(point(x, surface(x, z) - 2.5 - 2 * sin(j * pi / 4), z))
                grid.append(row)
            strip(grid, "hair", s < 0)
