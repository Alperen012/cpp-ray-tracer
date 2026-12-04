"""Generate the three controlled benchmark scenes for the CSE 461 ray tracer.

All three share camera, lights, materials, resolution and depth; only the tessellation
of the base mesh changes. The base mesh is a "twisted star gem": a sphere whose radius
carries 5 lobes that twist around the y axis with height:

    rho(theta, phi) = R (1 + 0.25 sin(phi) cos(5 (theta + 1.2 cos(phi))))

The sin(phi) factor fades the lobes out at the poles so each pole is a single point.
The <mesh> plus 2 transformed <instance>s of it are rendered, so instanced = 3 x unique.

Usage: python tools/gen_bench_scenes.py   (writes scenes/bench_1k.xml, bench_10k.xml, benchmark_scene.xml)
"""
import math

CENTER = (0.0, 0.35, 0.0)
R = 1.05
# (file, segments around, rings pole-to-pole): triangles = 2 * nu * (nv - 1) -> 400 / 3,600 / 12,800
SCENES = [("scenes/bench_1k.xml", 20, 11), ("scenes/bench_10k.xml", 60, 31),
          ("scenes/benchmark_scene.xml", 160, 41)]


def sub(a, b): return (a[0] - b[0], a[1] - b[1], a[2] - b[2])
def dot(a, b): return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
def cross(a, b): return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def gem(theta, phi):
    rho = R * (1 + 0.25 * math.sin(phi) * math.cos(5 * (theta + 1.2 * math.cos(phi))))
    return (CENTER[0] + rho * math.sin(phi) * math.cos(theta),
            CENTER[1] + 0.8 * rho * math.cos(phi),
            CENTER[2] + rho * math.sin(phi) * math.sin(theta))


def build(nu, nv):
    V, UV, N = [], [], []
    h = 1e-5
    for j in range(nv + 1):
        phi = math.pi * j / nv
        for i in range(nu + 1):
            theta = 2 * math.pi * i / nu
            p = gem(theta, phi)
            n = cross(sub(gem(theta, phi + h), gem(theta, phi - h)), sub(gem(theta + h, phi), gem(theta - h, phi)))
            l = math.sqrt(dot(n, n))
            if l < 1e-12:  # pole: d/dtheta vanishes, the normal is straight up or down
                n, l = (0.0, math.copysign(1.0, math.cos(phi)), 0.0), 1.0
            n = tuple(c / l for c in n)
            if dot(n, sub(p, CENTER)) < 0:
                n = tuple(-c for c in n)
            V.append(p); N.append(n); UV.append((i / nu, 1 - j / nv))
    F = []
    row = nu + 1
    for j in range(nv):
        for i in range(nu):
            a, b = j * row + i, (j + 1) * row + i
            if j != 0:
                F.append(orient(V, N, (a, b, a + 1)))
            if j != nv - 1:  # pole rows collapse to one point: skip their zero-area triangle
                F.append(orient(V, N, (a + 1, b, b + 1)))
    assert len(F) == 2 * nu * (nv - 1)
    return V, UV, N, F


def orient(V, N, f):
    """Make the face CCW as seen from outside: geometric normal must agree with the stored one."""
    g = cross(sub(V[f[1]], V[f[0]]), sub(V[f[2]], V[f[0]]))
    n = tuple(sum(N[k][c] for k in f) for c in range(3))
    return f if dot(g, n) > 0 else (f[0], f[2], f[1])


HEADER = """<scene>
    <maxraytracedepth>4</maxraytracedepth>
    <background>18 22 32</background>

    <camera>
        <position>0 2.6 6.2</position>
        <gaze>0 -0.32 -1</gaze>
        <up>0 1 0</up>
        <nearplane>-1.2 1.2 -0.9 0.9</nearplane>
        <neardistance>1.5</neardistance>
        <imageresolution>800 600</imageresolution>
    </camera>

    <lights>
        <ambientlight>30 30 35</ambientlight>
        <pointlight id="1">
            <position>-3.0 4.5 3.5</position>
            <intensity>2200 2100 1950</intensity>
        </pointlight>
        <pointlight id="2">
            <position>3.5 3.8 2.5</position>
            <intensity>1600 1800 2200</intensity>
        </pointlight>
        <triangularlight id="3">
            <vertex1>-67 50 -67</vertex1>
            <vertex2>133 50 -67</vertex2>
            <vertex3>-67 50 133</vertex3>
            <intensity>250 250 270</intensity>
        </triangularlight>
    </lights>

    <materials>
        <material id="1">
            <ambient>0.2 0.15 0.08</ambient>
            <diffuse>0.85 0.55 0.2</diffuse>
            <specular>0.95 0.9 0.8</specular>
            <phongexponent>96</phongexponent>
            <mirrorreflectance>0.25 0.22 0.18</mirrorreflectance>
            <texturefactor>0.0</texturefactor>
        </material>
        <material id="2">
            <ambient>0.15 0.15 0.15</ambient>
            <diffuse>0.7 0.7 0.75</diffuse>
            <specular>0.4 0.4 0.4</specular>
            <phongexponent>48</phongexponent>
            <mirrorreflectance>0.35 0.35 0.38</mirrorreflectance>
            <texturefactor>0.45</texturefactor>
        </material>
        <material id="3">
            <ambient>0.1 0.15 0.25</ambient>
            <diffuse>0.2 0.5 0.9</diffuse>
            <specular>0.9 0.95 1.0</specular>
            <phongexponent>128</phongexponent>
            <mirrorreflectance>0.45 0.45 0.5</mirrorreflectance>
            <texturefactor>0.0</texturefactor>
        </material>
        <material id="4">
            <ambient>0.2 0.1 0.1</ambient>
            <diffuse>0.85 0.2 0.3</diffuse>
            <specular>0.8 0.8 0.8</specular>
            <phongexponent>64</phongexponent>
            <mirrorreflectance>0.2 0.2 0.2</mirrorreflectance>
            <texturefactor>0.3</texturefactor>
        </material>
    </materials>

    <transformations>
        <translation id="1">-2.1 0.2 -1.2</translation>
        <rotation id="1">55.0 1.0 1.0 0.0</rotation>
        <scaling id="1">0.65 0.65 0.65</scaling>
        <translation id="2">2.1 0.2 -1.2</translation>
        <rotation id="2">-45.0 0.0 1.0 1.0</rotation>
        <scaling id="2">0.65 0.65 0.65</scaling>
    </transformations>
"""

OBJECTS = """    <textureimage>texture.png</textureimage>

    <objects>
        <mesh id="1">
            <materialid>1</materialid>
            <faces>
{gem}
            </faces>
        </mesh>

        <mesh id="2">
            <materialid>2</materialid>
            <faces>
{floor}
            </faces>
        </mesh>

        <instance id="3">
            <basemeshid>1</basemeshid>
            <materialid>3</materialid>
            <transformations>t1 r1 s1</transformations>
        </instance>

        <instance id="4">
            <basemeshid>1</basemeshid>
            <materialid>4</materialid>
            <transformations>t2 r2 s2</transformations>
        </instance>
    </objects>
</scene>
"""


def main():
    for out, nu, nv in SCENES:
        V, UV, N, F = build(nu, nv)
        fb = len(V)  # floor quad, its UVs cover the checker texture once
        V += [(-6, -1, 5), (6, -1, 5), (6, -1, -7), (-6, -1, -7)]
        UV += [(0, 0), (1, 0), (1, 1), (0, 1)]
        N += [(0, 1, 0)] * 4
        floor = [(fb, fb + 1, fb + 2), (fb, fb + 2, fb + 3)]

        def face_str(fs):  # vertex, uv and normal arrays are aligned, so all three indices are equal (1-based)
            return "\n".join("                " + " ".join(f"{i + 1}/{i + 1}/{i + 1}" for i in f) for f in fs)

        w = [HEADER, "\n    <vertexdata>\n"]
        w.append("\n".join(f"        {p[0]:.5f} {p[1]:.5f} {p[2]:.5f}" for p in V))
        w.append("\n    </vertexdata>\n\n    <texturedata>\n")
        w.append("\n".join(f"        {u[0]:.5f} {u[1]:.5f}" for u in UV))
        w.append("\n    </texturedata>\n\n    <normaldata>\n")
        w.append("\n".join(f"        {n[0]:.5f} {n[1]:.5f} {n[2]:.5f}" for n in N))
        w.append("\n    </normaldata>\n\n")
        w.append(OBJECTS.format(gem=face_str(F), floor=face_str(floor)))
        with open(out, "w", encoding="ascii") as fp:
            fp.writelines(w)
        print(f"wrote {out}: {len(F) + 2:,} unique / {3 * len(F) + 2:,} instanced triangles")


if __name__ == "__main__":
    main()
