"""Generate a chess endgame scene for the CSE 461 ray tracer.

Each piece type (pawn, rook, bishop, king) is a surface of revolution: a 2D profile
curve (r, y) swept around the y axis, with analytic normals taken from the profile.
Corners sharper than SHARP_DEG get split normals so rims stay crisp. Every piece type
is written once as a <mesh>; further pieces of the same type are <instance>s of it
(translated, other colour), so the scene also exercises instancing.
The 8x8 board is the checkerboard texture.png on a slightly mirrored floor.

Usage: python tools/gen_chess_scene.py [out.xml] [--seg N]
"""
import math
import sys

SEG = 256          # segments around each piece
SHARP_DEG = 40.0   # profile corners sharper than this get split normals
SQ = 0.5           # board square size; the board spans [-2, 2] in x and z
S = 0.6            # piece scale, so a king's foot (radius 0.36 S) fits inside its square


def arc(cx, cy, rx, ry, a0, a1, n):
    """Points (cx + rx sin a, cy - ry cos a) for a in [a0, a1] (a = 0 is the bottom of the ellipse)."""
    return [(cx + rx * math.sin(a0 + (a1 - a0) * k / n), cy - ry * math.cos(a0 + (a1 - a0) * k / n))
            for k in range(n + 1)]


def base(r):
    """Common foot: flat bottom, rounded plinth, cove up to the stem."""
    return ([(0.0, 0.0), (r, 0.0), (r, 0.05)] + arc(r - 0.04, 0.05, 0.04, 0.04, math.pi / 2, math.pi, 6)[1:]
            + [(r - 0.08, 0.10), (r - 0.06, 0.12)] + arc(r - 0.10, 0.16, 0.04, 0.04, math.pi / 2, math.pi, 6)[1:])


def collar(y, r_in, r_out):
    return [(r_in, y), (r_out, y + 0.01), (r_out, y + 0.05), (r_in, y + 0.07)]


def dome(cy, r, r_from):
    """Sphere of radius r centred at height cy, from the lower point where its radius is r_from up to the top."""
    a0 = math.asin(r_from / r)
    return arc(0.0, cy, r, r, a0, math.pi, 16)


def pawn():
    return base(0.30) + [(0.10, 0.48)] + collar(0.48, 0.10, 0.19) + dome(0.70, 0.15, 0.10)


def rook():
    return (base(0.34) + [(0.20, 0.70), (0.27, 0.76), (0.27, 0.92), (0.19, 0.92), (0.19, 0.84), (0.0, 0.84)])


def bishop():
    # teardrop mitre r = 0.17 sin(pi t), cut off below (neck) and just under the tip, where the ball sits
    mitre = [(0.17 * math.sin(math.pi * t), 0.82 + 0.38 * t) for t in [0.2 + 0.75 * k / 16 for k in range(17)]]
    return (base(0.32) + [(0.11, 0.70)] + collar(0.70, 0.11, 0.20) + [(0.08, 0.80)] + mitre
            + dome(1.25, 0.05, 0.03))


def king():
    return (base(0.36) + [(0.14, 0.90)] + collar(0.90, 0.14, 0.24) + [(0.13, 1.00), (0.25, 1.22),
            (0.25, 1.27), (0.12, 1.30), (0.0, 1.30)])


def lathe(profile, seg, offset):
    """Sweep profile around y. Returns (verts, uvs, normals, faces), faces 0-based local."""
    profile = [p for k, p in enumerate(profile) if k == 0 or p != profile[k - 1]]  # drop zero-length segments
    seg_n = []
    for (r0, y0), (r1, y1) in zip(profile, profile[1:]):
        l = math.hypot(r1 - r0, y1 - y0)
        seg_n.append(((y1 - y0) / l, -(r1 - r0) / l))  # outward normal of a profile going upward
    cos_sharp = math.cos(math.radians(SHARP_DEG))

    def point_normal(i, k):  # normal at profile point i as used by segment k
        other = k - 1 if i == k else k + 1
        if 0 <= other < len(seg_n):
            a, b = seg_n[k], seg_n[other]
            if a[0] * b[0] + a[1] * b[1] > cos_sharp:  # smooth corner: share the averaged normal
                l = math.hypot(a[0] + b[0], a[1] + b[1])
                return ((a[0] + b[0]) / l, (a[1] + b[1]) / l)
        return seg_n[k]

    V, UV, N, F = [], [], [], []
    total = len(seg_n)
    for k in range(total):
        (r0, y0), (r1, y1) = profile[k], profile[k + 1]
        if r0 == 0 and r1 == 0:
            continue
        rings = []
        for i, (r, y) in ((k, (r0, y0)), (k + 1, (r1, y1))):
            nr, ny = point_normal(i, k)
            start = len(V)
            for j in range(seg + 1):
                phi = 2 * math.pi * j / seg
                c, s = math.cos(phi), math.sin(phi)
                V.append((offset[0] + r * c, offset[1] + y, offset[2] + r * s))
                N.append((nr * c, ny, nr * s))
                UV.append((j / seg, i / total))
            rings.append(start)
        a, b = rings
        for j in range(seg):
            # outward = T x P_phi, so (a_j, b_j, b_j+1) and (a_j, b_j+1, a_j+1) are CCW from outside
            if r1 > 0: F.append((a + j, b + j, b + j + 1))
            if r0 > 0: F.append((a + j, b + j + 1, a + j + 1))
    return V, UV, N, F


def box(c, half):
    """Axis-aligned box with flat per-face normals."""
    V, UV, N, F = [], [], [], []
    for axis in range(3):
        for sgn in (1, -1):
            u, v = [(axis + 1) % 3, (axis + 2) % 3]
            n = [0.0, 0.0, 0.0]; n[axis] = sgn
            start = len(V)
            for du, dv in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
                p = [0.0, 0.0, 0.0]
                p[axis] = c[axis] + sgn * half[axis]
                p[u] = c[u] + du * half[u]
                p[v] = c[v] + dv * half[v]
                V.append(tuple(p)); N.append(tuple(n)); UV.append(((du + 1) / 2, (dv + 1) / 2))
            # (u x v) = +axis, so the ring order is CCW for sgn = +1 and must be reversed for -1
            q = [start, start + 1, start + 2, start + 3]
            if sgn < 0: q.reverse()
            F += [(q[0], q[1], q[2]), (q[0], q[2], q[3])]
    return V, UV, N, F


def check_outward(V, N, F):
    """Self-check: geometric normal of every non-degenerate face agrees with its stored normal."""
    bad = 0
    for f in F:
        v0, v1, v2 = (V[k] for k in f)
        e1 = [v1[i] - v0[i] for i in range(3)]; e2 = [v2[i] - v0[i] for i in range(3)]
        g = (e1[1] * e2[2] - e1[2] * e2[1], e1[2] * e2[0] - e1[0] * e2[2], e1[0] * e2[1] - e1[1] * e2[0])
        n = [sum(N[k][i] for k in f) for i in range(3)]
        if sum(g[i] * n[i] for i in range(3)) <= 0 and sum(x * x for x in g) > 1e-18:
            bad += 1
    assert bad == 0, f"{bad} faces wound inward"


def square(file, rank):
    """Centre of board square, files a-h along +x, ranks 1-8 along -z (white at the camera side)."""
    return (-2 + SQ * (file + 0.5), 0.0, 2 - SQ * (rank - 0.5))


def main():
    args = sys.argv[1:]
    seg = int(args[args.index("--seg") + 1]) if "--seg" in args else SEG
    out = next((a for a in args if a.endswith(".xml")), "scenes/chess.xml")

    WHITE, BLACK, GOLD, BOARD = 1, 2, 3, 4
    # (piece, base square, material) -- the first entry of each type is the base mesh
    pieces = {
        "king":   [(square(4, 1), WHITE), (square(6, 6), BLACK)],
        "rook":   [(square(0, 1), WHITE), (square(3, 7), BLACK)],
        "bishop": [(square(2, 4), BLACK), (square(5, 3), WHITE)],
        "pawn":   [(square(5, 2), WHITE), (square(6, 2), WHITE), (square(7, 3), WHITE),
                   (square(1, 5), BLACK), (square(5, 6), BLACK), (square(6, 5), BLACK)],
    }
    profiles = {"king": king, "rook": rook, "bishop": bishop, "pawn": pawn}

    V, UV, N, meshes = [], [], [], []

    def add(part, mat, name):
        v, uv, n, f = part
        check_outward(v, n, f)
        b = len(V)
        V.extend(v); UV.extend(uv); N.extend(n)
        meshes.append((name, mat, [tuple(i + b for i in t) for t in f]))

    for name, placed in pieces.items():
        pos, mat = placed[0]
        add(lathe([(r * S, y * S) for r, y in profiles[name]()], seg, pos), mat, name)
    # king's cross, on top of the base king (instances below copy it with the same translation)
    kx, _, kz = pieces["king"][0][0]
    add(box((kx, 1.40 * S, kz), (0.025 * S, 0.10 * S, 0.025 * S)), GOLD, "king cross v")
    add(box((kx, 1.42 * S, kz), (0.07 * S, 0.025 * S, 0.025 * S)), GOLD, "king cross h")

    fb = len(V)  # board: texture.png is an 8x8 checkerboard, so UVs span [0, 1] once
    V += [(-2, 0, 2), (2, 0, 2), (2, 0, -2), (-2, 0, -2)]
    UV += [(0, 0), (1, 0), (1, 1), (0, 1)]
    N += [(0, 1, 0)] * 4
    meshes.append(("board", BOARD, [(fb, fb + 1, fb + 2), (fb, fb + 2, fb + 3)]))

    instances, trans = [], []
    mesh_id = {m[0]: k for k, m in enumerate(meshes, 1)}
    for name, placed in pieces.items():
        p0 = placed[0][0]
        for pos, mat in placed[1:]:
            trans.append(tuple(pos[i] - p0[i] for i in range(3)))
            t = len(trans)
            instances.append((mesh_id[name], mat, t))
            if name == "king":
                for part in ("king cross v", "king cross h"):
                    instances.append((mesh_id[part], GOLD, t))

    mats = [  # ambient, diffuse, specular, exponent, mirror, texturefactor
        ("0.25 0.24 0.22", "0.88 0.84 0.74", "0.6 0.6 0.6", 64, "0.06 0.06 0.06", 0.0),     # ivory
        ("0.08 0.08 0.1", "0.07 0.07 0.09", "0.9 0.9 0.9", 160, "0.3 0.3 0.32", 0.0),      # lacquered ebony
        ("0.2 0.16 0.05", "0.75 0.55 0.15", "1 0.9 0.6", 200, "0.45 0.38 0.2", 0.0),       # gold
        ("0.15 0.15 0.15", "0.7 0.7 0.7", "0.4 0.4 0.4", 32, "0.22 0.22 0.22", 0.85),       # board
    ]

    w = ["<scene>\n<maxraytracedepth>4</maxraytracedepth>\n<background>30 24 38</background>\n",
         "<camera><position>2.9 2.4 4.0</position><gaze>-2.9 -2.5 -4.0</gaze><up>0 1 0</up>"
         "<nearplane>-0.5 0.5 -0.28125 0.28125</nearplane><neardistance>1</neardistance>"
         "<imageresolution>1280 720</imageresolution></camera>\n",
         "<lights><ambientlight>35 35 40</ambientlight>"
         "<pointlight id=\"1\"><position>3 4 2.5</position><intensity>2600 2400 2200</intensity></pointlight>"
         "<pointlight id=\"2\"><position>-3 2.5 -1</position><intensity>700 800 1100</intensity></pointlight>"
         # directional light: the vertices only define d = normalize((0,0,-1)x(1,2,0)) = (0.894,-0.447,0)
         "<triangularlight id=\"3\"><vertex1>-4 5 0</vertex1><vertex2>-4 5 1</vertex2><vertex3>-5 3 0</vertex3>"
         "<intensity>90 90 100</intensity></triangularlight></lights>\n<materials>\n"]
    for k, (am, di, sp, ex, mi, tf) in enumerate(mats, 1):
        w.append(f"<material id=\"{k}\"><ambient>{am}</ambient><diffuse>{di}</diffuse><specular>{sp}</specular>"
                 f"<phongexponent>{ex}</phongexponent><mirrorreflectance>{mi}</mirrorreflectance>"
                 f"<texturefactor>{tf}</texturefactor></material>\n")
    w.append("</materials>\n<transformations>\n")
    w += [f"<translation id=\"{k}\">{t[0]:g} {t[1]:g} {t[2]:g}</translation>\n" for k, t in enumerate(trans, 1)]
    w.append("</transformations>\n")
    w.append("<vertexdata>\n" + "\n".join(f"{p[0]:.5f} {p[1]:.5f} {p[2]:.5f}" for p in V) + "\n</vertexdata>\n")
    w.append("<texturedata>\n" + "\n".join(f"{u[0]:.5f} {u[1]:.5f}" for u in UV) + "\n</texturedata>\n")
    w.append("<normaldata>\n" + "\n".join(f"{n[0]:.5f} {n[1]:.5f} {n[2]:.5f}" for n in N) + "\n</normaldata>\n")
    w.append("<textureimage>texture.png</textureimage>\n<objects>\n")
    for mid, (name, mat, faces) in enumerate(meshes, 1):
        body = "\n".join(" ".join(f"{i + 1}/{i + 1}/{i + 1}" for i in f) for f in faces)
        w.append(f"<!-- {name} --><mesh id=\"{mid}\"><materialid>{mat}</materialid><faces>\n{body}\n</faces></mesh>\n")
    for k, (base_id, mat, t) in enumerate(instances, len(meshes) + 1):
        w.append(f"<instance id=\"{k}\"><basemeshid>{base_id}</basemeshid><materialid>{mat}</materialid>"
                 f"<transformations>t{t}</transformations></instance>\n")
    w.append("</objects>\n</scene>\n")

    with open(out, "w", encoding="ascii") as fp:
        fp.writelines(w)
    tri = sum(len(m[2]) for m in meshes)
    print(f"wrote {out}: {len(meshes)} meshes ({tri:,} triangles), {len(instances)} instances")


if __name__ == "__main__":
    main()
