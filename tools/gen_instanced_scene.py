"""Generate a ~20M-triangle instanced seashell scene for the CSE 461 ray tracer.

One base mesh (a ribbed spiral turret shell, ~1M triangles) is written once; the
<mesh> itself plus 19 transformed <instance>s reference it, so the renderer
traces 20M triangles while the XML stays ~100 MB and only one BVH is built.

Shell surface: a circle of radius rho(u) swept along a logarithmic helico-spiral.
Every length grows by the same factor g(u) = exp(b (u - U)), so the shell is
self-similar; the apex points up and the aperture rests near the floor.

Usage: python tools/gen_instanced_scene.py [out.xml] [--seg-u N] [--seg-v M]
"""
import math
import sys

SEG_U = 1000  # segments along the spiral
SEG_V = 500   # segments around the tube  -> 2 * SEG_U * SEG_V = 1,000,000 triangles
TURNS = 4.5
U_MAX = TURNS * 2 * math.pi
GROWTH = math.log(40.0) / U_MAX  # aperture is 40x larger than the apex
GRID_X = [-4.4, -2.2, 0.0, 2.2, 4.4]
GRID_Z = [0.0, -2.6, -5.2, -7.8]


def sub(a, b): return (a[0] - b[0], a[1] - b[1], a[2] - b[2])
def dot(a, b): return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
def cross(a, b): return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])
def norm(a):
    l = math.sqrt(dot(a, a))
    return (a[0] / l, a[1] / l, a[2] / l)


def center(u):
    """Spiral axis point: radius 0.38 g, descending from the apex (y = 0.34) as g grows.
    The aperture (g = 1) bottoms out at y = 0.34 - 0.75 - 0.34 = -0.75, the floor height."""
    g = math.exp(GROWTH * (u - U_MAX))
    return (0.38 * g * math.cos(u), 0.34 - 0.75 * g, 0.38 * g * math.sin(u)), g


def shell(u, v):
    c, g = center(u)
    rho = 0.34 * g * (1 + 0.05 * math.sin(30 * u) + 0.025 * math.sin(14 * v))  # growth ribs + spiral cords
    radial = (math.cos(u), 0.0, math.sin(u))
    return tuple(c[k] + rho * (math.cos(v) * radial[k] + (k == 1) * math.sin(v)) for k in range(3)), c


def build_shell(seg_u, seg_v):
    """Returns (verts, uvs, normals, faces); seam vertices are duplicated so UVs don't smear."""
    verts, uvs, normals = [], [], []
    h = 1e-5
    for i in range(seg_u + 1):
        u = U_MAX * i / seg_u
        for j in range(seg_v + 1):
            v = 2 * math.pi * j / seg_v
            p, c = shell(u, v)
            pu = sub(shell(u + h, v)[0], shell(u - h, v)[0])
            pv = sub(shell(u, v + h)[0], shell(u, v - h)[0])
            n = norm(cross(pu, pv))
            if dot(n, sub(p, c)) < 0:  # make the analytic normal point out of the tube
                n = (-n[0], -n[1], -n[2])
            verts.append(p)
            normals.append(n)
            uvs.append((i / seg_u, j / seg_v))
    # pick the winding whose geometric normal agrees with the outward normal (checked below)
    a, b = 0, seg_v + 1
    flip = dot(cross(sub(verts[b], verts[a]), sub(verts[b + 1], verts[a])), normals[a]) < 0
    faces = []
    row = seg_v + 1
    for i in range(seg_u):
        for j in range(seg_v):
            a, b = i * row + j, (i + 1) * row + j
            for f in ((a, b, b + 1), (a, b + 1, a + 1)):
                faces.append((f[0], f[2], f[1]) if flip else f)
    return verts, uvs, normals, faces


def check_outward(verts, normals, faces):
    """Self-check: geometric normal of sampled faces agrees with the stored outward normal."""
    for f in faces[len(faces) // 20::max(1, len(faces) // 50)]:  # skip tiny apex triangles
        v0, v1, v2 = (verts[k] for k in f)
        g = cross(sub(v1, v0), sub(v2, v0))
        assert dot(g, normals[f[0]]) > 0, "face winding is not CCW-outward"


def main():
    args = sys.argv[1:]
    seg_u, seg_v = SEG_U, SEG_V
    if "--seg-u" in args: seg_u = int(args[args.index("--seg-u") + 1])
    if "--seg-v" in args: seg_v = int(args[args.index("--seg-v") + 1])
    out = next((a for a in args if a.endswith(".xml")), "scenes/instanced_20m.xml")

    verts, uvs, normals, faces = build_shell(seg_u, seg_v)
    assert len(faces) == 2 * seg_u * seg_v
    check_outward(verts, normals, faces)

    # Floor quad appended after the shell data (vertex/uv/normal arrays are global and 1-indexed)
    fb = len(verts)
    verts += [(-8, -0.75, 3), (8, -0.75, 3), (8, -0.75, -11), (-8, -0.75, -11)]
    uvs += [(0, 0), (4, 0), (4, 4), (0, 4)]  # tiled 4x via texture wrap
    normals += [(0, 1, 0)] * 4
    floor_faces = [(fb, fb + 1, fb + 2), (fb, fb + 2, fb + 3)]

    # 20 slots: slot (x=0, z=0) is the base mesh itself (identity); the other 19 are instances
    slots = [(x, z) for z in GRID_Z for x in GRID_X if (x, z) != (0.0, 0.0)]
    assert len(slots) == 19

    w = []
    w.append("<scene>\n<maxraytracedepth>3</maxraytracedepth>\n<background>235 200 160</background>\n")
    w.append("<camera><position>0 3.2 4.5</position><gaze>0 -3.2 -8.5</gaze><up>0 1 0</up>"
             "<nearplane>-0.8 0.8 -0.45 0.45</nearplane><neardistance>1</neardistance>"
             "<imageresolution>1280 720</imageresolution></camera>\n")
    # Low evening sun from the left: d = normalize((v1-v2)x(v1-v3)) = normalize((0,0,-1)x(3,4,0)) = (0.8,-0.6,0).
    # Directional light: the vertices only define d; every surface point is lit unless occluded.
    w.append("<lights><ambientlight>45 40 35</ambientlight>"
             "<pointlight id=\"1\"><position>-2 5 3</position><intensity>2200 2000 1800</intensity></pointlight>"
             "<triangularlight id=\"2\"><vertex1>-5 6 0</vertex1><vertex2>-5 6 1</vertex2><vertex3>-8 2 0</vertex3>"
             "<intensity>260 200 150</intensity></triangularlight></lights>\n")
    mats = [  # ambient, diffuse, specular, exponent, mirror, texturefactor
        ("0.25 0.22 0.2", "0.92 0.82 0.68", "0.7 0.7 0.7", 48, "0.05 0.05 0.05", 0.0),   # cream
        ("0.25 0.2 0.2", "0.95 0.55 0.45", "0.8 0.8 0.8", 96, "0.12 0.1 0.1", 0.0),      # coral
        ("0.2 0.2 0.22", "0.75 0.78 0.85", "1 1 1", 256, "0.4 0.42 0.45", 0.0),         # mother-of-pearl
        ("0.22 0.18 0.15", "0.62 0.38 0.2", "0.5 0.5 0.5", 32, "0 0 0", 0.35),           # banded brown
        ("0.2 0.18 0.15", "0.86 0.74 0.55", "0.2 0.2 0.2", 8, "0.15 0.15 0.15", 0.25),   # wet sand floor
    ]
    w.append("<materials>\n")
    for k, (am, di, sp, ex, mi, tf) in enumerate(mats, 1):
        w.append(f"<material id=\"{k}\"><ambient>{am}</ambient><diffuse>{di}</diffuse><specular>{sp}</specular>"
                 f"<phongexponent>{ex}</phongexponent><mirrorreflectance>{mi}</mirrorreflectance>"
                 f"<texturefactor>{tf}</texturefactor></material>\n")
    w.append("</materials>\n<transformations>\n")
    for k, (x, z) in enumerate(slots, 1):
        s = 0.8 + 0.25 * (1 + math.sin(2.3 * k))  # shells of different sizes, some squashed
        sy = s * (1.0 + 0.2 * math.cos(k))
        # mostly upright, leaning a little toward a varying direction
        # lift by 0.75 (sy - 1) so the scaled aperture still rests on the floor at y = -0.75
        w.append(f"<translation id=\"{k}\">{x} {0.75 * (sy - 1):.3f} {z}</translation>"
                 f"<rotation id=\"{k}\">{(53 * k) % 360} {0.25 * math.cos(3 * k):.3f} 1 {0.25 * math.sin(3 * k):.3f}</rotation>"
                 f"<scaling id=\"{k}\">{s:.3f} {sy:.3f} {s:.3f}</scaling>\n")
    w.append("</transformations>\n")

    w.append("<vertexdata>\n" + "\n".join(f"{v[0]:.5f} {v[1]:.5f} {v[2]:.5f}" for v in verts) + "\n</vertexdata>\n")
    w.append("<texturedata>\n" + "\n".join(f"{u[0]:.5f} {u[1]:.5f}" for u in uvs) + "\n</texturedata>\n")
    w.append("<normaldata>\n" + "\n".join(f"{n[0]:.5f} {n[1]:.5f} {n[2]:.5f}" for n in normals) + "\n</normaldata>\n")
    w.append("<textureimage>texture.png</textureimage>\n<objects>\n")

    def face_str(fs):  # vertex, uv and normal arrays are aligned, so all three indices are equal (1-based)
        return "\n".join(" ".join(f"{i + 1}/{i + 1}/{i + 1}" for i in f) for f in fs)

    w.append("<mesh id=\"1\"><materialid>1</materialid><faces>\n" + face_str(faces) + "\n</faces></mesh>\n")
    w.append("<mesh id=\"2\"><materialid>5</materialid><faces>\n" + face_str(floor_faces) + "\n</faces></mesh>\n")
    for k in range(1, len(slots) + 1):
        w.append(f"<instance id=\"{k + 2}\"><basemeshid>1</basemeshid><materialid>{1 + k % 4}</materialid>"
                 f"<transformations>t{k} r{k} s{k}</transformations></instance>\n")
    w.append("</objects>\n</scene>\n")

    with open(out, "w", encoding="ascii") as fp:
        fp.writelines(w)
    total = len(faces) * (1 + len(slots)) + len(floor_faces)
    print(f"wrote {out}: base mesh {len(faces):,} tris x {1 + len(slots)} = {total:,} rendered triangles")


if __name__ == "__main__":
    main()
